// The voice button of the station, on an M5Stack StickS3: hold the front button (A), speak, let go.
//
// While the button is down, the stick records the microphone (16 kHz, mono, 16 bit) into its PSRAM. When the
// button comes up, it sends the recording as one WAV file to the inbox of the station:
//   POST http://<Mac>:8781/api/speech   Content-Type: audio/wav   Authorization: Bearer <inbox token>
// The station turns the speech into text with Parakeet and gives the text to the OpenClaw agent as
// "Voice: <text>" (robomap/station/voice.py). The screen shows the text and whether the agent got it.
//
// Then the screen shows the outcome of the command: the station tools that the agent called for it, and whether the
// station accepted or refused each one (robomap/station/feedback.py). The answer of /api/speech gives the number of
// the command; the stick asks for its outcome in each post to /api/stick (below), until the outcome is final:
//   green "Accepted" or "Done", red "Refused" or "Failed" with the reason, orange "Stopped", grey "Answered" with the
//   answer of the agent when it called no robot tool, red "No answer" when the agent gave no answer.
//
// IMU mode: the station can let the stick steer the gimbal of a Polybot (robomap/station/stick_imu.py). The stick
// posts the direction of its front end (the top of the screen) to the inbox, 10 times per second while IMU mode is
// on and once per second while it is off:
//   POST http://<Mac>:8781/api/stick   {"yaw_deg": ..., "pitch_deg": ..., "zero": true|false, "command": <number>}
// The answer says whether IMU mode is on, and gives the outcome of the voice command "command" (only while the
// stick waits for it). Hold the stick flat, with the screen up and the front end toward the
// head's forward: the head looks forward. Turn and tilt the stick, and the head follows. The side button (B) makes
// the present turn the centre of the pan.
//
// The link to the Mac is WiFi or Bluetooth (the setting "link"). Over WiFi, the stick posts to the inbox as above.
// Over Bluetooth Low Energy, the stick needs no WiFi: it advertises the service BLE_SERVICE, and the bridge of the
// station on the Mac (robomap/voice/stick_bridge.py) connects and posts to the inbox for the stick. The stick sends
// each request as notifications of the characteristic BLE_REQUEST:
//   kind (1 byte: 'A' speech, 'I' stick post), number (1 byte), body length (4 bytes, little-endian), body
// The body of a speech request is IMA ADPCM (4 bits per sample, 16 kHz, low nibble first, predictor and step index
// start at 0): a quarter of the WAV bytes. The body of a stick post is its JSON. The bridge writes each answer to
// the characteristic BLE_ANSWER:
//   kind, number, HTTP status of the station (2 bytes, little-endian), body length (4 bytes), body
//
// The settings live in the flash of the stick (NVS), not in this file. Set them over USB with
// robomap/devices/stick_setup.py, or type these lines in a serial monitor:
//   set ssid <WiFi name>        set password <WiFi password>
//   set station http://<Mac address>:8781        set token <the [inbox] token of station.toml>
//   set link wifi|ble           the link to the Mac; the stick uses it after the next restart
//   show                        the settings (without the password and the token), the state of the link, address,
//                               IMU (yaw, pitch, and up: the up direction in IMU axes)
//   talk <seconds>              record for that time, as if a person held the button, then send
//   restart
// Each command answers one line that starts with "ok" or "error".
//
// Build and flash (docs/runbook.md, "The voice stick"):
//   arduino-cli compile --upload -p /dev/cu.usbmodem101 \
//     --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc,PSRAM=opi,FlashSize=8M,PartitionScheme=default_8MB \
//     robomap/devices/stick_voice
// Needs the esp32 core of Espressif and the library M5Unified (with M5GFX).

#include <BLEDevice.h>
#include <HTTPClient.h>
#include <M5Unified.h>
#include <Preferences.h>
#include <WiFi.h>

namespace {

constexpr uint32_t RATE = 16000;                   // samples per second; Parakeet works at 16 kHz
constexpr size_t BLOCK = RATE / 20;                // samples per microphone request: 50 ms
constexpr uint32_t MAX_SECONDS = 30;
constexpr size_t MAX_SAMPLES = RATE * MAX_SECONDS;  // 960 000 bytes of PSRAM
constexpr uint32_t MIN_MS = 400;                   // a shorter press is a mistake, not a command
constexpr size_t HEADER = 44;                      // bytes of the WAV header in front of the samples
constexpr uint32_t ANSWER_TIMEOUT_MS = 60000;      // Parakeet takes 0.1 s, the Gateway up to 20 s
constexpr uint32_t DIM_AFTER_MS = 30000;
constexpr uint8_t BRIGHT = 128, DIM = 16;
constexpr uint32_t IMU_ON_MS = 100;                // a stick post per this time while IMU mode is on
constexpr uint32_t IMU_OFF_MS = 1000;              // and while it is off: the station turns IMU mode on
constexpr uint16_t IMU_TIMEOUT_MS = 1000;          // a stick post waits this long for the answer (in its own task)
constexpr uint32_t IMU_LOST_MS = 3000;             // without an answer for this long, the stick shows IMU mode off
constexpr float GRAVITY_TAU_S = 0.5f;              // the accelerometer corrects the up direction with this time
// As robomap/devices/maixcam_snapshot.py: a stick that turns and shakes less than this stands still, and its
// gyroscope reading moves the gyroscope bias with the time BIAS_TAU_S.
constexpr float STILL_TURN_DPS = 1.5f;
constexpr float STILL_SHAKE_G = 0.03f;
constexpr float BIAS_TAU_S = 5.0f;
constexpr char BLE_SERVICE[] = "7e1f0001-5c1b-4b6e-9f0a-8d2c6b5a4e10";
constexpr char BLE_REQUEST[] = "7e1f0002-5c1b-4b6e-9f0a-8d2c6b5a4e10";   // the stick notifies: requests
constexpr char BLE_ANSWER[] = "7e1f0003-5c1b-4b6e-9f0a-8d2c6b5a4e10";    // the bridge writes: answers
constexpr int BLE_NO_MAC = -1, BLE_NOT_SENT = -2, BLE_NO_ANSWER = -3;    // in place of the HTTP status
constexpr uint32_t BLE_STALL_MS = 3000;            // a notification that cannot go out for this long: the link broke
constexpr size_t BLE_ANSWER_MAX = 4096;            // a longer answer is a bridge out of step

enum class State { Idle, Recording, Sending, Answer };

struct Settings {
  String ssid, password, station, token, link;     // link: "ble", or WiFi
};

struct Answer {
  uint16_t color;
  String title;     // one or two words in large letters
  String text;      // what the station heard, or the reason of an error, or the outcome of the command
  String heard;     // what the station heard, when the agent got it
  uint32_t awaits = 0;   // the number of the voice command whose outcome the stick waits for; 0: none
};

// The orientation of the stick, from its IMU (BMI270). IMU axes: the M5Unified axes of the StickS3.
constexpr float FRONT[3] = {0, 1, 0};   // the front end of the stick (the top of the screen), in IMU axes
struct Orientation {
  bool ready = false;
  float up[3] = {0, 0, 1};     // unit vector up
  float bias[3] = {0, 0, 0};   // the gyroscope reading of a stick that stands still, deg/s
  float yawDeg = 0;            // the turn about the vertical since the start, counter-clockwise seen from above
  float pitchDeg = 0;          // the elevation of the front end: 0 when the stick lies flat, 90 when it points up
  uint32_t lastUs = 0;
};

Preferences store;
Settings settings;
M5Canvas screen(&M5.Display);

uint8_t* wav = nullptr;       // HEADER bytes, then MAX_SAMPLES samples
int16_t* samples = nullptr;
size_t queued = 0;            // samples given to the microphone so far
uint32_t startedMs = 0;
uint32_t talkMs = 0;          // the length of a "talk" command over USB that waits to start; 0: none
uint32_t talkUntilMs = 0;     // the end of the running "talk" recording; 0: none
uint32_t lastActivityMs = 0;
State state = State::Idle;
Answer answer;
bool dimmed = false;
String line;                  // the serial command that is coming in
Orientation orientation;      // the loop writes it; the post task reads yaw and pitch (32-bit reads are atomic)

// IMU mode. The loop and the post task (imuTask) share these; imuLock guards them, and the settings.
SemaphoreHandle_t imuLock = nullptr;
bool imuOn = false;           // the last answer of the station said: IMU mode is on
bool imuChanged = false;      // imuOn changed: the loop wakes the screen
uint32_t zeroAsked = 1;       // counts the requests for a new centre: the start, and each press of B
uint32_t zeroSent = 0;        // the last request that the station answered
String imuRobot;              // the robot that the stick steers
int imuPan = 0, imuTilt = 0;  // the aim of the last answer, -1000 to 1000
// The outcome of the voice command `awaited` (robomap/station/feedback.py). The post task asks for it and writes it;
// the loop shows it. imuLock guards these too.
uint32_t awaited = 0;         // 0: the stick waits for no outcome
String outcome, outcomeText;  // for example "refused" and "wave arm: refused: arm is busy ..."
bool outcomeChanged = false;  // the post task got a new outcome: the loop shows it

// The Bluetooth link. The loop sends the speech, the post task sends the stick posts, and the Bluetooth task takes
// the answers. bleSendLock makes one request go out whole; bleLock guards `pending`.
struct Pending {
  uint8_t number = 0;           // the number of the last request of this kind
  bool waits = false;           // the sender waits for the answer with this number
  int status = 0;
  String reply;
  SemaphoreHandle_t done = nullptr;
};
bool overBluetooth = false;   // the setting "link" at the start of the stick
SemaphoreHandle_t bleLock = nullptr, bleSendLock = nullptr;
Pending pending[2];           // 0: speech ('A'), 1: stick posts ('I')
BLEServer* bleServer = nullptr;
BLECharacteristic* bleRequest = nullptr;
volatile bool bleReady = false;       // the bridge is connected and takes the requests
volatile uint16_t bleConnection = 0;
BLECharacteristicCallbacks::Status notified;   // the result of the last notification, and
uint32_t notifyCode = 0;                       // its NimBLE error
std::string bleIncoming;      // the bytes of the answer that is coming in

void say(const String& text) { Serial.println("[stick] " + text); }

// ---- settings ---------------------------------------------------------------------------------------------

void loadSettings() {
  store.begin("voice", true);
  Settings loaded{store.getString("ssid", ""), store.getString("password", ""), store.getString("station", ""),
                  store.getString("token", ""), store.getString("link", "wifi")};
  store.end();
  xSemaphoreTake(imuLock, portMAX_DELAY);    // the post task reads the station and the token
  settings = loaded;
  xSemaphoreGive(imuLock);
}

bool saveSetting(const String& key, const String& value) {
  if (key != "ssid" && key != "password" && key != "station" && key != "token" && key != "link") return false;
  if (key == "link" && value != "wifi" && value != "ble") return false;
  store.begin("voice", false);
  store.putString(key.c_str(), value);
  store.end();
  loadSettings();
  return true;
}

bool configured() {
  return overBluetooth || (settings.ssid.length() && settings.station.length() && settings.token.length());
}

// ---- the WAV file and the answer of the station -----------------------------------------------------------

void put32(uint8_t* at, uint32_t value) { memcpy(at, &value, 4); }   // the ESP32 is little-endian, like WAV
void put16(uint8_t* at, uint16_t value) { memcpy(at, &value, 2); }

void writeHeader(uint32_t dataBytes) {
  memcpy(wav, "RIFF", 4);
  put32(wav + 4, 36 + dataBytes);
  memcpy(wav + 8, "WAVEfmt ", 8);
  put32(wav + 16, 16);           // size of the fmt chunk
  put16(wav + 20, 1);            // PCM
  put16(wav + 22, 1);            // mono
  put32(wav + 24, RATE);
  put32(wav + 28, RATE * 2);     // bytes per second
  put16(wav + 32, 2);            // bytes per sample
  put16(wav + 34, 16);           // bits per sample
  memcpy(wav + 36, "data", 4);
  put32(wav + 40, dataBytes);
}

void appendUtf8(String& out, uint32_t code) {
  if (code < 0x80) {
    out += char(code);
  } else if (code < 0x800) {
    out += char(0xC0 | (code >> 6));
    out += char(0x80 | (code & 0x3F));
  } else {
    out += char(0xE0 | (code >> 12));
    out += char(0x80 | ((code >> 6) & 0x3F));
    out += char(0x80 | (code & 0x3F));
  }
}

// The value of one key of the flat JSON object that the station answers. A string comes back decoded; true,
// false and numbers come back as their text. A missing key gives "".
String jsonField(const String& json, const char* key) {
  String pattern = String("\"") + key + "\":";
  int at = json.indexOf(pattern);
  if (at < 0) return "";
  at += pattern.length();
  int length = json.length();
  while (at < length && json[at] == ' ') at++;
  if (at >= length) return "";
  if (json[at] != '"') {
    int end = at;
    while (end < length && json[end] != ',' && json[end] != '}') end++;
    return json.substring(at, end);
  }
  String out;
  for (int i = at + 1; i < length && json[i] != '"'; i++) {
    if (json[i] != '\\' || i + 1 >= length) {
      out += json[i];
      continue;
    }
    char escaped = json[++i];
    if (escaped == 'u' && i + 4 < length) {
      uint32_t code = strtoul(json.substring(i + 1, i + 5).c_str(), nullptr, 16);
      appendUtf8(out, code >= 0xD800 && code < 0xE000 ? '?' : code);   // no emoji: the font has none
      i += 4;
    } else {
      out += escaped == 'n' ? '\n' : escaped == 't' ? ' ' : escaped;  // \" \\ \/ stay as the character
    }
  }
  return out;
}

Answer understand(int status, const String& body) {
  if (status < 0 && overBluetooth) {
    return {TFT_RED, "No station",
            status == BLE_NO_MAC     ? "The Bluetooth bridge of the station is not connected. Is the station running?"
            : status == BLE_NOT_SENT ? "The Bluetooth link broke during the send."
                                     : "The station did not answer over Bluetooth."};
  }
  if (status < 0) {
    return {TFT_RED, "No station", "Cannot reach " + settings.station + ": " + HTTPClient::errorToString(status)};
  }
  String text = jsonField(body, "text");
  String error = jsonField(body, "error");
  bool stopped = jsonField(body, "stopped") == "true";
  if (status == 401) return {TFT_RED, "Wrong token", "Set the [inbox] token of station.toml on the stick."};
  if (status == 404) return {TFT_RED, "Voice off", error.length() ? error : "The station takes no speech."};
  if (status != 200 && !text.length()) {
    return {TFT_RED, "Error " + String(status), error.length() ? error : body.substring(0, 200)};
  }
  if (!text.length()) return {TFT_DARKGREY, "Silence", "The station heard no words."};
  if (status != 200) return {TFT_ORANGE, stopped ? "STOPPED" : "Not sent", text + "\n\nThe agent did not get it: " + error};
  Answer sent{stopped ? TFT_ORANGE : TFT_DARKGREEN, stopped ? "STOPPED" : "Sent", text, text};
  if (!stopped) sent.awaits = jsonField(body, "command").toInt();   // a stop shows STOPPED, not the stop tool call
  return sent;
}

// The answer that shows the outcome of a voice command (robomap/station/feedback.py), above the text it heard.
Answer outcomeAnswer(const String& state, const String& text, const Answer& sent) {
  struct Look {
    const char* state;
    uint16_t color;
    const char* title;
  };
  static const Look looks[] = {{"waiting", TFT_DARKGREEN, "Sent"},  {"accepted", TFT_DARKGREEN, "Accepted"},
                               {"done", TFT_DARKGREEN, "Done"},     {"refused", TFT_RED, "Refused"},
                               {"failed", TFT_RED, "Failed"},       {"stopped", TFT_ORANGE, "Stopped"},
                               {"answered", TFT_DARKGREY, "Answered"}, {"unanswered", TFT_RED, "No answer"}};
  Answer shown{TFT_DARKGREY, state, text + "\n\n\"" + sent.heard + "\"", sent.heard, sent.awaits};
  for (const Look& look : looks) {
    if (state == look.state) {
      shown.color = look.color;
      shown.title = look.title;
    }
  }
  return shown;
}

// ---- the Bluetooth link -----------------------------------------------------------------------------------

constexpr int8_t ADPCM_INDEX[8] = {-1, -1, -1, -1, 2, 4, 6, 8};
constexpr int16_t ADPCM_STEP[89] = {
    7,     8,     9,     10,    11,    12,    13,    14,    16,    17,    19,    21,    23,    25,    28,
    31,    34,    37,    41,    45,    50,    55,    60,    66,    73,    80,    88,    97,    107,   118,
    130,   143,   157,   173,   190,   209,   230,   253,   279,   307,   337,   371,   408,   449,   494,
    544,   598,   658,   724,   796,   876,   963,   1060,  1166,  1282,  1411,  1552,  1707,  1878,  2066,
    2272,  2499,  2749,  3024,  3327,  3660,  4026,  4428,  4871,  5358,  5894,  6484,  7132,  7845,  8630,
    9493,  10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767};

// Packs the first `count` samples as IMA ADPCM into the start of `wav`, and returns the byte count. The packed
// bytes overwrite the WAV header and samples that are packed already: byte i / 2 lies before sample i.
size_t encodeAdpcm(size_t count) {
  int predictor = 0, index = 0;
  for (size_t i = 0; i < count; i++) {
    int step = ADPCM_STEP[index];
    int difference = samples[i] - predictor;
    uint8_t code = 0;
    if (difference < 0) {
      code = 8;
      difference = -difference;
    }
    int change = step >> 3;
    if (difference >= step) {
      code |= 4;
      difference -= step;
      change += step;
    }
    if (difference >= step >> 1) {
      code |= 2;
      difference -= step >> 1;
      change += step >> 1;
    }
    if (difference >= step >> 2) {
      code |= 1;
      change += step >> 2;
    }
    predictor = constrain(predictor + (code & 8 ? -change : change), -32768, 32767);
    index = constrain(index + ADPCM_INDEX[code & 7], 0, 88);
    if (i & 1) {
      wav[i / 2] |= code << 4;
    } else {
      wav[i / 2] = code;
    }
  }
  return (count + 1) / 2;
}

class LinkEvents : public BLEServerCallbacks {
  void onConnect(BLEServer* server, ble_gap_conn_desc* connection) override {
    bleConnection = connection->conn_handle;
    // 15 ms between two connection events: the shortest time that macOS accepts. The link is lost after 4 s.
    server->updateConnParams(connection->conn_handle, 12, 12, 0, 400);
    ble_gap_set_data_len(connection->conn_handle, 251, 2120);      // the longest packets of Bluetooth 4.2
  }
  void onDisconnect(BLEServer*, ble_gap_conn_desc*) override { bleReady = false; }
};

// The state of the Bluetooth link for "show": the time between two connection events, the signal, the radio mode
// (1: 1 Mbit/s, 2: 2 Mbit/s) and the packet size.
String bluetoothState() {
  ble_gap_conn_desc connection;
  if (!bleReady || ble_gap_conn_find(bleConnection, &connection) != 0) return "not connected";
  int8_t rssi = 0;
  uint8_t sends = 0, receives = 0;
  ble_gap_conn_rssi(bleConnection, &rssi);
  ble_gap_read_le_phy(bleConnection, &sends, &receives);
  return "connected ble_interval_ms=" + String(connection.conn_itvl * 1.25f, 2) + " ble_rssi=" + String(rssi) +
         " ble_phy=" + String(sends) + " ble_mtu=" + String(bleServer->getPeerMTU(bleConnection));
}

class RequestEvents : public BLECharacteristicCallbacks {
  void onSubscribe(BLECharacteristic*, ble_gap_conn_desc* connection, uint16_t subscribed) override {
    bleConnection = connection->conn_handle;
    bleIncoming.clear();
    bleReady = subscribed & 1;
  }
  void onStatus(BLECharacteristic*, Status status, uint32_t code) override {   // in the task that notified
    notified = status;
    notifyCode = code;
  }
};

class AnswerEvents : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* characteristic) override {
    bleIncoming.append((const char*)characteristic->getData(), characteristic->getLength());
    while (bleIncoming.size() >= 8) {
      const uint8_t* head = (const uint8_t*)bleIncoming.data();
      int16_t status;
      uint32_t length;
      memcpy(&status, head + 2, 2);
      memcpy(&length, head + 4, 4);
      if (length > BLE_ANSWER_MAX) {
        bleIncoming.clear();
        return;
      }
      if (bleIncoming.size() < 8 + length) return;
      Pending& slot = pending[head[0] == 'A' ? 0 : 1];
      xSemaphoreTake(bleLock, portMAX_DELAY);
      if (slot.waits && slot.number == head[1]) {
        slot.status = status;
        slot.reply = String(bleIncoming.data() + 8, length);
        slot.waits = false;
        xSemaphoreGive(slot.done);
      }
      xSemaphoreGive(bleLock);
      bleIncoming.erase(0, 8 + length);
    }
  }
};

void startBluetooth() {
  bleLock = xSemaphoreCreateMutex();
  bleSendLock = xSemaphoreCreateMutex();
  for (Pending& slot : pending) slot.done = xSemaphoreCreateBinary();
  BLEDevice::init("voice-stick");
  BLEDevice::setMTU(517);
  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(new LinkEvents());
  bleServer->advertiseOnDisconnect(true);
  BLEService* service = bleServer->createService(BLE_SERVICE);
  bleRequest = service->createCharacteristic(BLE_REQUEST, BLECharacteristic::PROPERTY_NOTIFY);
  bleRequest->setCallbacks(new RequestEvents());
  BLECharacteristic* answers = service->createCharacteristic(BLE_ANSWER, BLECharacteristic::PROPERTY_WRITE);
  answers->setCallbacks(new AnswerEvents());
  service->start();
  BLEAdvertising* advertising = BLEDevice::getAdvertising();
  advertising->addServiceUUID(BLE_SERVICE);
  advertising->setScanResponse(true);       // the name goes into the scan response: the UUID fills the advertisement
  BLEDevice::startAdvertising();
}

// One notification. The Bluetooth stack has few buffers: when they are full, wait until the radio sent some.
bool bleNotify(const uint8_t* data, size_t length) {
  bleRequest->setValue(data, length);
  uint32_t started = millis();
  while (bleReady) {
    bleRequest->notify();
    if (notified == BLECharacteristicCallbacks::SUCCESS_NOTIFY) return true;
    if (notified != BLECharacteristicCallbacks::ERROR_GATT || notifyCode == BLE_HS_ENOTCONN) return false;
    if (millis() - started > BLE_STALL_MS) {
      bleServer->disconnect(bleConnection);   // the bridge starts again at the start of a request
      return false;
    }
    delay(2);
  }
  return false;
}

// One request to the station through the bridge, and its answer. Returns the HTTP status of the station, or
// BLE_NO_MAC, BLE_NOT_SENT or BLE_NO_ANSWER. `sentMs` gets the time that the request took to go out.
int blePost(char kind, const uint8_t* body, size_t length, String& reply, uint32_t timeoutMs, uint32_t* sentMs = nullptr) {
  if (!bleReady) return BLE_NO_MAC;
  Pending& slot = pending[kind == 'A' ? 0 : 1];
  xSemaphoreTake(bleLock, portMAX_DELAY);
  uint8_t number = ++slot.number;
  slot.waits = true;
  xSemaphoreGive(bleLock);
  xSemaphoreTake(slot.done, 0);             // an answer that came after the end of its wait

  xSemaphoreTake(bleSendLock, portMAX_DELAY);
  uint32_t started = millis();
  uint8_t chunk[512] = {(uint8_t)kind, number};
  put32(chunk + 2, length);
  uint16_t mtu = bleServer->getPeerMTU(bleConnection);
  size_t room = min((size_t)max(mtu, (uint16_t)23) - 3, sizeof chunk), used = 6, at = 0;
  bool sent = true;
  do {                                      // the header goes out with the first bytes of the body
    size_t take = min(room - used, length - at);
    memcpy(chunk + used, body + at, take);
    at += take;
    sent = bleNotify(chunk, used + take);
    used = 0;
  } while (sent && at < length);
  if (sentMs) *sentMs = millis() - started;
  xSemaphoreGive(bleSendLock);

  bool answered = sent && xSemaphoreTake(slot.done, pdMS_TO_TICKS(timeoutMs)) == pdTRUE;
  xSemaphoreTake(bleLock, portMAX_DELAY);
  slot.waits = false;
  int status = answered ? slot.status : sent ? BLE_NO_ANSWER : BLE_NOT_SENT;
  if (answered) reply = slot.reply;
  xSemaphoreGive(bleLock);
  return status;
}

Answer sendBluetooth(size_t count) {
  uint32_t started = millis(), sentMs = 0;
  size_t bytes = encodeAdpcm(count);
  String body;
  int status = blePost('A', wav, bytes, body, ANSWER_TIMEOUT_MS, &sentMs);
  say("sent " + String(count * 1000 / RATE) + " ms of audio over Bluetooth (" + String(bytes) + " bytes in " +
      String(sentMs) + " ms); the station answered " + String(status) + " after " + String(millis() - started) +
      " ms: " + body);
  return understand(status, body);
}

Answer send(size_t count) {
  if (overBluetooth) return sendBluetooth(count);
  if (WiFi.status() != WL_CONNECTED) return {TFT_RED, "No WiFi", "The stick is not on " + settings.ssid + "."};
  writeHeader(count * 2);
  HTTPClient http;
  http.begin(settings.station + "/api/speech");
  http.setTimeout(ANSWER_TIMEOUT_MS);
  http.addHeader("Content-Type", "audio/wav");
  http.addHeader("Authorization", "Bearer " + settings.token);
  uint32_t started = millis();
  int status = http.POST(wav, HEADER + count * 2);
  String body = status > 0 ? http.getString() : "";
  http.end();
  say("sent " + String(count * 1000 / RATE) + " ms of audio; the station answered " + String(status) + " after " +
      String(millis() - started) + " ms: " + body);
  return understand(status, body);
}

// ---- screen -----------------------------------------------------------------------------------------------

// Writes `text` from (x, y) down, broken at spaces to fit `width`. Returns the y below the last line.
int wrap(const String& text, int x, int y, int width) {
  int lineHeight = screen.fontHeight() + 2;
  String row;
  int start = 0;
  while (start <= (int)text.length() && y < screen.height()) {
    int space = text.indexOf(' ', start);
    int newline = text.indexOf('\n', start);
    int end = space < 0 ? text.length() : space;
    if (newline >= 0 && newline < end) end = newline;
    String word = text.substring(start, end);
    String candidate = row.length() ? row + " " + word : word;
    if (row.length() && screen.textWidth(candidate) > width) {
      screen.drawString(row, x, y);
      y += lineHeight;
      row = word;
    } else {
      row = candidate;
    }
    if (end == newline) {
      screen.drawString(row, x, y);
      y += lineHeight;
      row = "";
    }
    start = end + 1;
  }
  if (row.length()) {
    screen.drawString(row, x, y);
    y += lineHeight;
  }
  return y;
}

void statusBar() {
  screen.setFont(&fonts::Font0);
  screen.setTextColor(TFT_LIGHTGREY);
  screen.setTextDatum(top_left);
  String wifi = overBluetooth                      ? (bleReady ? "Bluetooth" : "Bluetooth...")
                : !settings.ssid.length()         ? "no WiFi set"
                : WiFi.status() == WL_CONNECTED   ? WiFi.localIP().toString()
                : WiFi.status() == WL_NO_SSID_AVAIL ? "no " + settings.ssid
                                                    : "WiFi...";
  screen.drawString(wifi, 2, 2);
  int battery = M5.Power.getBatteryLevel();
  if (battery >= 0) {
    screen.setTextDatum(top_right);
    screen.drawString(String(battery) + "%", screen.width() - 2, 2);
  }
  screen.drawFastHLine(0, 12, screen.width(), TFT_DARKGREY);
  if (imuOn) {
    screen.setTextColor(TFT_ORANGE);
    screen.setTextDatum(top_center);
    screen.drawString("IMU", screen.width() / 2, 2);
    screen.setTextDatum(top_left);
  }
}

void title(const String& text, uint16_t background) {
  screen.fillRect(0, 14, screen.width(), 34, background);
  screen.setFont(&fonts::FreeSansBold12pt7b);
  screen.setTextColor(TFT_WHITE);
  screen.setTextDatum(middle_center);
  screen.drawString(text, screen.width() / 2, 31);
  screen.setTextDatum(top_left);
}

void draw() {
  screen.fillScreen(TFT_BLACK);
  statusBar();
  int width = screen.width() - 8;
  if (state == State::Recording) {
    title("Listening", TFT_RED);
    size_t done = queued - BLOCK * M5.Mic.isRecording();    // samples the microphone has written
    int peak = 0;
    for (size_t i = done >= BLOCK ? done - BLOCK : 0; i < done; i++) peak = max(peak, abs((int)samples[i]));
    int bar = map(min(peak, 16384), 0, 16384, 0, width);
    screen.drawRect(4, 60, width, 14, TFT_DARKGREY);
    screen.fillRect(4, 60, bar, 14, peak > 30000 ? TFT_ORANGE : TFT_GREEN);
    screen.setFont(&fonts::FreeSansBold12pt7b);
    screen.setTextColor(TFT_WHITE);
    screen.setTextDatum(top_center);
    screen.drawString(String((millis() - startedMs) / 1000.0, 1) + " s", screen.width() / 2, 90);
    screen.setFont(&fonts::Font0);
    screen.drawString("let go to send", screen.width() / 2, 125);
  } else if (state == State::Sending) {
    title("Sending", TFT_NAVY);
    screen.setFont(&fonts::efontJA_14);
    screen.setTextColor(TFT_LIGHTGREY);
    wrap("The station turns the speech into text.", 4, 60, width);
  } else if (state == State::Answer) {
    title(answer.title, answer.color);
    screen.setFont(&fonts::efontJA_16);
    screen.setTextColor(TFT_WHITE);
    wrap(answer.text, 4, 56, width);
  } else if (!configured()) {
    title("Set me up", TFT_DARKGREY);
    screen.setFont(&fonts::efontJA_14);
    screen.setTextColor(TFT_LIGHTGREY);
    wrap("Connect USB and run robomap/devices/stick_setup.py on the Mac.", 4, 60, width);
  } else if (imuOn) {
    xSemaphoreTake(imuLock, portMAX_DELAY);
    String robot = imuRobot;
    String aim = "pan " + String(imuPan) + "  tilt " + String(imuTilt);
    xSemaphoreGive(imuLock);
    title("IMU mode", TFT_PURPLE);
    screen.setFont(&fonts::efontJA_14);
    screen.setTextColor(TFT_LIGHTGREY);
    int y = wrap("Turn and tilt the stick to aim " + robot + ". B: centre here. Hold A to speak.", 4, 56, width);
    screen.setTextColor(TFT_WHITE);
    wrap(aim, 4, y + 4, width);
  } else {
    title("Hold A", TFT_DARKGREY);
    screen.setFont(&fonts::efontJA_14);
    screen.setTextColor(TFT_LIGHTGREY);
    wrap("Hold the front button and speak. Let go to send the command to the agent.", 4, 60, width);
  }
  screen.pushSprite(0, 0);
}

void wake() {
  lastActivityMs = millis();
  if (dimmed) {
    M5.Display.setBrightness(BRIGHT);
    dimmed = false;
  }
}

// ---- recording --------------------------------------------------------------------------------------------

void startRecording() {
  queued = 0;
  startedMs = millis();
  state = State::Recording;
  xSemaphoreTake(imuLock, portMAX_DELAY);
  awaited = 0;                          // the outcome of the last command does not matter any more
  xSemaphoreGive(imuLock);
  say("recording");
}

void keepRecording() {
  while (queued + BLOCK <= MAX_SAMPLES && M5.Mic.isRecording() < 2) {   // two requests wait; never block here
    M5.Mic.record(samples + queued, BLOCK, RATE);
    queued += BLOCK;
  }
}

void finishRecording() {
  while (M5.Mic.isRecording()) delay(1);     // the last two requests fill up
  uint32_t heldMs = millis() - startedMs;
  if (heldMs < MIN_MS) {
    say("too short: " + String(heldMs) + " ms");
    state = State::Idle;
    return;
  }
  int peak = 0;
  size_t clipped = 0;
  double energy = 0;
  for (size_t i = 0; i < queued; i++) {
    int level = abs((int)samples[i]);
    peak = max(peak, level);
    clipped += level >= 32000;
    energy += (double)level * level;
  }
  say("recorded " + String(queued * 1000 / RATE) + " ms, peak " + String(peak) + ", rms " +
      String((int)sqrt(energy / max(queued, (size_t)1))) + ", clipped " + String(clipped) + " samples");
  state = State::Sending;
  draw();
  answer = send(queued);
  xSemaphoreTake(imuLock, portMAX_DELAY);
  awaited = answer.awaits;              // the post task asks for the outcome of this command, if any
  outcome = outcomeText = "";
  outcomeChanged = false;
  xSemaphoreGive(imuLock);
  state = State::Answer;
}

// ---- IMU mode ---------------------------------------------------------------------------------------------

// One IMU read: the gyroscope turns the up direction, the accelerometer pulls it toward the measured up, and the
// turn about up adds to the yaw.
void updateOrientation() {
  if (!M5.Imu.update()) return;
  auto data = M5.Imu.getImuData();
  uint32_t now = micros();
  float accel[3] = {data.accel.x, data.accel.y, data.accel.z};   // g; the accelerometer reads up
  float size = sqrtf(accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]);
  Orientation& o = orientation;
  if (!o.ready) {
    if (size < 0.5f) return;
    for (int i = 0; i < 3; i++) o.up[i] = accel[i] / size;
    o.ready = true;
    o.lastUs = now;
    return;
  }
  float dt = (now - o.lastUs) / 1e6f;
  o.lastUs = now;
  if (dt <= 0 || dt > 0.1f) return;    // the loop waited (a recording went out): that turn is lost; B centres again
  float raw[3] = {data.gyro.x, data.gyro.y, data.gyro.z};        // deg/s
  float gyro[3], w[3];
  for (int i = 0; i < 3; i++) {
    gyro[i] = raw[i] - o.bias[i];
    w[i] = gyro[i] * DEG_TO_RAD;
  }
  float* u = o.up;
  float turned[3] = {u[0] + (u[1] * w[2] - u[2] * w[1]) * dt,     // a fixed direction turns against the stick:
                     u[1] + (u[2] * w[0] - u[0] * w[2]) * dt,     // d(up)/dt = up x w
                     u[2] + (u[0] * w[1] - u[1] * w[0]) * dt};
  float share = size > 0.5f && size < 1.5f ? dt / GRAVITY_TAU_S : 0;   // a hard shake is no measure of up
  for (int i = 0; i < 3; i++) u[i] = turned[i] + share * (accel[i] / size - turned[i]);
  float length = sqrtf(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]);
  for (int i = 0; i < 3; i++) u[i] /= length;
  o.yawDeg += (gyro[0] * u[0] + gyro[1] * u[1] + gyro[2] * u[2]) * dt;   // right-hand rule about up
  float rise = FRONT[0] * u[0] + FRONT[1] * u[1] + FRONT[2] * u[2];   // the sine of the elevation of the front
  o.pitchDeg = atan2f(rise, sqrtf(fmaxf(0.0f, 1 - rise * rise))) * RAD_TO_DEG;
  float turn = sqrtf(gyro[0] * gyro[0] + gyro[1] * gyro[1] + gyro[2] * gyro[2]);
  if (fabsf(size - 1) < STILL_SHAKE_G && turn < STILL_TURN_DPS) {
    for (int i = 0; i < 3; i++) o.bias[i] += dt / BIAS_TAU_S * (raw[i] - o.bias[i]);
  }
}

// The post task: it posts the orientation to the station 10 times per second while IMU mode is on, and once per
// second while it is off. It runs beside the loop, so a slow link never stops the IMU reads and the buttons. The
// answer of the station turns IMU mode on or off. A post without an answer leaves IMU mode as it is, up to
// IMU_LOST_MS. While the stick waits for the outcome of a voice command, each post asks for it too.
void imuTask(void*) {
  WiFiClient client;
  HTTPClient http;
  http.setReuse(true);         // one connection for all posts
  uint32_t answeredMs = 0;
  for (;;) {
    uint32_t started = millis();
    xSemaphoreTake(imuLock, portMAX_DELAY);
    String station = settings.station, token = settings.token;
    uint32_t zero = zeroAsked;
    bool zeroing = zeroAsked != zeroSent;
    uint32_t asked = awaited;
    xSemaphoreGive(imuLock);
    bool reachable = overBluetooth || (station.length() && token.length() && WiFi.status() == WL_CONNECTED);
    if (orientation.ready && reachable) {
      char body[128];
      int length = snprintf(body, sizeof body, "{\"yaw_deg\":%.2f,\"pitch_deg\":%.2f,\"zero\":%s", orientation.yawDeg,
                            orientation.pitchDeg, zeroing ? "true" : "false");
      if (asked) length += snprintf(body + length, sizeof body - length, ",\"command\":%u", (unsigned)asked);
      snprintf(body + length, sizeof body - length, "}");
      String reply;
      int status;
      if (overBluetooth) {
        status = blePost('I', (uint8_t*)body, strlen(body), reply, IMU_TIMEOUT_MS);
      } else {
        http.begin(client, station + "/api/stick");
        http.setConnectTimeout(IMU_TIMEOUT_MS);
        http.setTimeout(IMU_TIMEOUT_MS);
        http.addHeader("Content-Type", "application/json");
        http.addHeader("Authorization", "Bearer " + token);
        status = http.POST((uint8_t*)body, strlen(body));
        if (status == 200) reply = http.getString();
        http.end();
        // Without Nagle, the body of the next post goes out with its header, not after the ACK of the Mac.
        if (client.connected()) client.setNoDelay(true);
      }
      if (status == 200) answeredMs = millis();
      xSemaphoreTake(imuLock, portMAX_DELAY);
      bool was = imuOn;
      String heardOutcome;
      if (status == 200) {
        zeroSent = zero;
        imuOn = jsonField(reply, "imu_mode") == "true";
        if (imuOn) {
          imuRobot = jsonField(reply, "robot");
          imuPan = jsonField(reply, "pan").toInt();
          imuTilt = jsonField(reply, "tilt").toInt();
        }
        if (asked && asked == awaited) {      // a new recording or B may have changed `awaited` since the post
          if ((uint32_t)jsonField(reply, "command").toInt() != asked) {
            awaited = 0;                      // a newer voice command or a station restart replaced it
          } else {
            String got = jsonField(reply, "outcome"), text = jsonField(reply, "outcome_text");
            if (got != outcome || text != outcomeText) {
              outcome = got;
              outcomeText = text;
              outcomeChanged = true;
              heardOutcome = got;
            }
            if (jsonField(reply, "outcome_final") == "true") awaited = 0;
          }
        }
      } else if (status > 0 || millis() - answeredMs > IMU_LOST_MS) {
        imuOn = false;           // the station refused the post (for example a wrong token), or it is gone
      }
      bool on = imuOn;
      String robot = imuRobot;
      if (on != was) imuChanged = true;
      xSemaphoreGive(imuLock);
      if (heardOutcome.length()) say("command " + String(asked) + ": " + heardOutcome);
      if (on != was) {
        // In modem sleep, the radio wakes only at the beacons of the access point: each answer comes up to 300 ms
        // late. IMU mode needs the answers at once; outside IMU mode, sleep saves the battery.
        if (!overBluetooth) WiFi.setSleep(!on);
        say(on ? "IMU mode on: the stick aims " + robot : "IMU mode off (the station answered " + String(status) + ")");
      }
    }
    uint32_t period = imuOn ? IMU_ON_MS : IMU_OFF_MS, spent = millis() - started;
    vTaskDelay(pdMS_TO_TICKS(spent < period ? period - spent : 1));
  }
}

// ---- serial commands --------------------------------------------------------------------------------------

void command(String text) {
  text.trim();
  if (!text.length()) return;
  int space = text.indexOf(' ');
  String verb = space < 0 ? text : text.substring(0, space);
  String rest = space < 0 ? "" : text.substring(space + 1);
  if (verb == "set") {
    int split = rest.indexOf(' ');
    String key = split < 0 ? rest : rest.substring(0, split);
    String value = split < 0 ? "" : rest.substring(split + 1);
    if (key == "station") {
      while (value.endsWith("/")) value.remove(value.length() - 1);
    }
    if (!saveSetting(key, value)) {
      Serial.println("error unknown setting " + rest + "; known: ssid password station token, link wifi|ble");
      return;
    }
    Serial.println("ok " + key);
    if (!overBluetooth && (key == "ssid" || key == "password")) {
      WiFi.disconnect();
      if (settings.ssid.length()) WiFi.begin(settings.ssid.c_str(), settings.password.c_str());
    }
  } else if (verb == "show") {
    Serial.println("ok ssid=" + settings.ssid + " password=" + (settings.password.length() ? "set" : "empty") +
                   " station=" + settings.station + " token=" + (settings.token.length() ? "set" : "empty") +
                   " link=" + settings.link + " bluetooth=" + bluetoothState() +
                   " wifi=" + (WiFi.status() == WL_CONNECTED ? "connected" : "not connected") +
                   " address=" + WiFi.localIP().toString() + " rssi=" + String(WiFi.RSSI()) +
                   " psram=" + String(ESP.getPsramSize()) +
                   " imu=" + (!orientation.ready ? "none" : imuOn ? "on" : "off") +
                   " yaw=" + String(orientation.yawDeg, 1) + " pitch=" + String(orientation.pitchDeg, 1) +
                   " up=" + String(orientation.up[0], 2) + "," + String(orientation.up[1], 2) + "," +
                   String(orientation.up[2], 2));
  } else if (verb == "talk") {
    float seconds = rest.toFloat();
    if (seconds <= 0 || seconds > MAX_SECONDS || state == State::Recording || !configured() || !wav) {
      Serial.println("error talk needs seconds from 0 to " + String(MAX_SECONDS) + ", the settings, and PSRAM");
      return;
    }
    Serial.println("ok talk");
    talkMs = (uint32_t)(seconds * 1000);
  } else if (verb == "restart") {
    Serial.println("ok restart");
    Serial.flush();
    ESP.restart();
  } else {
    Serial.println("error unknown command " + verb + "; known: set show talk restart");
  }
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      command(line);
      line = "";
    } else if (line.length() < 512) {
      line += c;
    }
  }
}

}  // namespace

void setup() {
  Serial.setTxTimeoutMs(0);           // without a computer on the USB cable, a log line must not wait
  Serial.begin(115200);
  auto config = M5.config();
  config.internal_spk = false;        // the speaker and the microphone share the codec; the stick only listens
  M5.begin(config);
  M5.Display.setBrightness(BRIGHT);
  screen.setColorDepth(16);
  screen.createSprite(M5.Display.width(), M5.Display.height());

  wav = (uint8_t*)heap_caps_malloc(HEADER + MAX_SAMPLES * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  samples = (int16_t*)(wav + HEADER);
  auto mic = M5.Mic.config();
  mic.sample_rate = RATE;
  mic.magnification = 8;              // 16 (the default) clips a voice 10 cm from the stick; Parakeet needs no more
  M5.Mic.config(mic);
  M5.Mic.begin();                     // the codec needs about 1 s after power-up; keep it on from the start

  imuLock = xSemaphoreCreateMutex();
  loadSettings();
  overBluetooth = settings.link == "ble";
  if (overBluetooth) {       // one radio, one link: the WiFi stays off
    startBluetooth();
  } else {
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    if (settings.ssid.length()) WiFi.begin(settings.ssid.c_str(), settings.password.c_str());
  }
  if (M5.Imu.isEnabled()) {
    xTaskCreatePinnedToCore(imuTask, "imu", 8192, nullptr, 1, nullptr, 0);   // core 0, beside WiFi; the loop is on 1
  } else {
    say("no IMU: the stick cannot steer in IMU mode");
  }
  lastActivityMs = millis();
  say(wav ? "ready" : "no PSRAM: cannot record");
  draw();
}

void loop() {
  M5.update();
  readSerial();
  updateOrientation();
  bool talking = talkUntilMs && (int32_t)(millis() - talkUntilMs) < 0;
  bool held = M5.BtnA.isPressed() || talking;
  bool pressed = M5.BtnA.wasPressed() || talkMs;     // a new press: holding on after a send records nothing

  if (pressed) wake();
  if (M5.BtnB.wasPressed()) {             // the side button clears the last answer, and sets the IMU centre
    if (state == State::Answer) state = State::Idle;
    xSemaphoreTake(imuLock, portMAX_DELAY);
    awaited = 0;
    bool centred = imuOn;
    if (centred) zeroAsked++;
    xSemaphoreGive(imuLock);
    if (centred) say("IMU mode: this direction is the centre");
    wake();
  }
  xSemaphoreTake(imuLock, portMAX_DELAY);
  bool changed = imuChanged;
  imuChanged = false;
  bool outcomeNew = outcomeChanged && state == State::Answer;
  if (outcomeNew) answer = outcomeAnswer(outcome, outcomeText, answer);
  outcomeChanged = false;
  xSemaphoreGive(imuLock);
  if (changed || outcomeNew) wake();

  if (state != State::Recording && pressed && wav && configured()) {
    startRecording();
    if (talkMs) talkUntilMs = millis() + talkMs;
    held = true;
  }
  talkMs = 0;
  if (state == State::Recording) {
    keepRecording();
    if (!held || queued >= MAX_SAMPLES) {
      finishRecording();
      talkUntilMs = 0;
      wake();
    }
  }

  static uint32_t lastDrawMs = 0;
  uint32_t every = state == State::Recording ? 50 : 500;
  if (millis() - lastDrawMs >= every) {
    lastDrawMs = millis();
    draw();
  }
  if (!dimmed && state != State::Recording && millis() - lastActivityMs > DIM_AFTER_MS) {
    M5.Display.setBrightness(DIM);
    dimmed = true;
  }
  delay(5);
}
