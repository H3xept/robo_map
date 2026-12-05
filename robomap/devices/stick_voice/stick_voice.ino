// The voice button of the station, on an M5Stack StickS3: hold the front button (A), speak, let go.
//
// While the button is down, the stick records the microphone (16 kHz, mono, 16 bit) into its PSRAM. When the
// button comes up, it sends the recording as one WAV file to the inbox of the station:
//   POST http://<Mac>:8781/api/speech   Content-Type: audio/wav   Authorization: Bearer <inbox token>
// The station turns the speech into text with Parakeet and gives the text to the OpenClaw agent as
// "Voice: <text>" (robomap/station/voice.py). The screen shows the text and whether the agent got it.
//
// The settings live in the flash of the stick (NVS), not in this file. Set them over USB with
// robomap/devices/stick_setup.py, or type these lines in a serial monitor:
//   set ssid <WiFi name>        set password <WiFi password>
//   set station http://<Mac address>:8781        set token <the [inbox] token of station.toml>
//   show                        the settings (without the password and the token), WiFi state, address
//   talk <seconds>              record for that time, as if a person held the button, then send
//   set lamp <robot name>       persistent lamp target (default: lamp)
//   mode lamp / mode voice      volatile mode, only with A released; every boot starts in voice mode
// Lamp mode and station-selected Arm IMU use /api/imu. Hold A to clutch; B exits Arm IMU to voice.
//   restart
// Each command answers one line that starts with "ok" or "error".
//
// Build and flash (docs/runbook.md, "The voice stick"):
//   arduino-cli compile --upload -p /dev/cu.usbmodem101 \
//     --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc,PSRAM=opi,FlashSize=8M,PartitionScheme=default_8MB \
//     robomap/devices/stick_voice
// Needs the esp32 core of Espressif and the library M5Unified (with M5GFX).

#include <HTTPClient.h>
#include <M5Unified.h>
#include <Preferences.h>
#include <WiFi.h>
#include <utility>
#include "imu_control.h"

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
constexpr uint32_t IMU_INTERVAL_MS = 200;          // at most five fresh targets per second
constexpr uint32_t IMU_HTTP_MS = 200;
constexpr uint32_t STATUS_INTERVAL_MS = 1000;      // only while idle, never while recording or clutched

enum class State { Idle, Recording, Sending, Answer };
enum class Mode { Voice, Lamp, Arm };

struct Settings {
  String ssid, password, station, token, lamp;
};

struct Answer {
  uint16_t color;
  String title;   // one or two words in large letters
  String text;    // what the station heard, or the reason of an error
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
Mode mode = Mode::Voice;                          // deliberately never loaded from or saved to NVS
bool imuActive = false, imuArmed = false, imuExitRequested = false;
bool voiceArmed = false, pendingArm = false;
String imuSession, imuToken, imuProblem, imuRobotJson, imuTarget, pendingArmTarget;
float imuYawLimit = 10, imuPitchLimit = 5, pendingYawLimit = 30, pendingPitchLimit = 15;
uint32_t imuPostMs = 0, imuTokenMs = 0, statusPostMs = 0;
imu_control::Selection armSelection;
imu_control::Motion imuMotion;

void say(const String& text) { Serial.println("[stick] " + text); }

// ---- settings ---------------------------------------------------------------------------------------------

void loadSettings() {
  store.begin("voice", true);
  settings.ssid = store.getString("ssid", "");
  settings.password = store.getString("password", "");
  settings.station = store.getString("station", "");
  settings.token = store.getString("token", "");
  settings.lamp = store.getString("lamp", "lamp");
  store.end();
}

bool saveSetting(const String& key, const String& value) {
  if (key != "ssid" && key != "password" && key != "station" && key != "token" && key != "lamp") return false;
  if (key == "lamp" && !value.length()) return false;
  store.begin("voice", false);
  store.putString(key.c_str(), value);
  store.end();
  loadSettings();
  return true;
}

bool configured() { return settings.ssid.length() && settings.station.length() && settings.token.length(); }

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
      out += escaped == 'n' ? ' ' : escaped == 't' ? ' ' : escaped;  // \" \\ \/ stay as the character
    }
  }
  return out;
}

Answer understand(int status, const String& body) {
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
  return {stopped ? TFT_ORANGE : TFT_DARKGREEN, stopped ? "STOPPED" : "Sent", text};
}

Answer send(size_t count) {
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

// ---- common volatile IMU clutch and arm selection ----------------------------------------------------------

String jsonString(const String& value) {
  String out;
  out.reserve(value.length() + 2);
  out += '"';
  for (size_t i = 0; i < value.length(); ++i) {
    uint8_t c = value[i];
    if (c == '"' || c == '\\') {
      out += '\\';
      out += char(c);
    } else if (c < 0x20) {
      char escaped[7];
      snprintf(escaped, sizeof(escaped), "\\u%04x", (unsigned)c);
      out += escaped;
    } else {
      out += char(c);
    }
  }
  out += '"';
  return out;
}

// A synchronous exchange is the only outstanding request. Never retry, redirect, or print its secrets.
bool imuPost(char* message, size_t length, String& body, String& problem) {
  if (WiFi.status() != WL_CONNECTED) {
    problem = "No WiFi. Release A.";
    return false;
  }
  HTTPClient http;
  http.setConnectTimeout(IMU_HTTP_MS);
  http.setTimeout(IMU_HTTP_MS);
  http.setReuse(false);
  http.setFollowRedirects(HTTPC_DISABLE_FOLLOW_REDIRECTS);
  if (!http.begin(settings.station + "/api/imu")) {
    problem = "Invalid station. Release A.";
    return false;
  }
  http.addHeader("Content-Type", "application/json");
  http.addHeader("Authorization", "Bearer " + settings.token);
  uint32_t started = millis();
  int status = http.POST(reinterpret_cast<uint8_t*>(message), length);
  body = status > 0 ? http.getString() : "";
  http.end();
  M5.update();                                    // observe buttons again before any further command
  if ((mode == Mode::Arm || pendingArm) && (M5.BtnB.isPressed() || M5.BtnB.wasPressed())) {
    imuExitRequested = true;                      // retain B even across a following release exchange
  }
  if (status <= 0 || millis() - started > IMU_HTTP_MS) {
    problem = "Station timeout. Release A.";
    return false;
  }
  if (status != 200) {
    problem = jsonField(body, "error");
    if (!problem.length()) problem = "Station error " + String(status);
    return false;
  }
  return true;
}

void releaseImu(const String& problem = "") {
  imuActive = false;                              // clear first, even when release cannot reach the station
  imuArmed = false;
  imuToken = "";
  imuProblem = problem;
  if (imuSession.length()) {
    char message[512];
    const size_t length = imu_wire::release(message, sizeof(message), imuRobotJson.c_str(), imuSession.c_str());
    imuSession = "";                              // this release is sent at most once
    if (!length) {
      if (!problem.length()) imuProblem = "Release packet invalid; lease expires.";
      return;
    }
    String body, error;
    bool released = imuPost(message, length, body, error);
    if (!problem.length() && (!released || jsonField(body, "state") != "released")) {
      imuProblem = error.length() ? error : "Release not confirmed.";
    }
  }
}

void enterMode(Mode next) {
  if (mode == Mode::Voice && next != Mode::Voice) M5.Mic.end();
  if (mode != Mode::Voice && next == Mode::Voice) M5.Mic.begin();
  mode = next;
  imuArmed = false;
  voiceArmed = false;                             // a held A must never become a voice recording
  imuProblem = "";
  state = State::Idle;
}

void exitArm(bool disable) {
  if (mode != Mode::Arm && !pendingArm) return;
  String targetJson = pendingArm ? jsonString(pendingArmTarget) : imuRobotJson;
  pendingArm = false;
  releaseImu();                                  // release a current clutch before disabling its selection
  enterMode(Mode::Voice);
  imuExitRequested = false;
  if (disable) {
    char message[512];
    size_t length = imu_wire::disable(message, sizeof(message), targetJson.c_str());
    String body, problem;
    if (length) imuPost(message, length, body, problem);
  }
  // armSelection retains this generation even if the disable reply was lost.
}

void activatePendingArm() {
  if (!pendingArm || M5.BtnA.isPressed() || M5.BtnB.isPressed() ||
      state == State::Recording || talkMs || talkUntilMs) return;
  imuTarget = pendingArmTarget;
  imuRobotJson = jsonString(imuTarget);
  imuYawLimit = pendingYawLimit;
  imuPitchLimit = pendingPitchLimit;
  pendingArm = false;
  enterMode(Mode::Arm);
  imuArmed = true;                                // both buttons were observed released in the new mode
}

bool armLimit(const String& body, const char* key, float maximum, float& result) {
  String value = jsonField(body, key);
  value.trim();
  char* end = nullptr;
  result = strtof(value.c_str(), &end);
  return end != value.c_str() && *end == '\0' && isfinite(result) && result > 0 && result <= maximum;
}

void pollArmSelection() {
  if (!configured() || imuActive || state == State::Recording || state == State::Sending ||
      talkMs || talkUntilMs || M5.BtnA.isPressed() || M5.BtnB.isPressed() ||
      M5.BtnA.wasPressed() || M5.BtnB.wasPressed() || millis() - statusPostMs < STATUS_INTERVAL_MS) return;
  statusPostMs = millis();
  char message[32];
  size_t length = imu_wire::status(message, sizeof(message));
  String body, problem;
  if (!imuPost(message, length, body, problem)) {
    if (mode == Mode::Arm || pendingArm) exitArm(true);
    return;
  }
  String generation = jsonField(body, "generation");
  String enabled = jsonField(body, "enabled");
  enabled.trim();
  String target = jsonField(body, "robot");
  float yawLimit, pitchLimit;
  if (!imu_wire::secret(generation.c_str()) || (enabled != "true" && enabled != "false") ||
      (enabled == "true" && (!target.length() || target == "null" ||
       !armLimit(body, "yaw_limit_deg", 30, yawLimit) || !armLimit(body, "pitch_limit_deg", 15, pitchLimit)))) {
    if (mode == Mode::Arm || pendingArm) exitArm(true);
    return;
  }
  auto change = armSelection.observe(generation.c_str(), enabled == "true");
  if (change == imu_control::Selection::Change::Disable) {
    pendingArm = false;
    if (mode == Mode::Arm) exitArm(false);
  } else if (change == imu_control::Selection::Change::Enable) {
    char packet[512];
    String quoted = jsonString(target);
    if (!imu_wire::engage(packet, sizeof(packet), quoted.c_str())) return;
    pendingArmTarget = target;
    pendingYawLimit = yawLimit;
    pendingPitchLimit = pitchLimit;
    pendingArm = true;
    if (imuExitRequested || M5.BtnB.isPressed() || M5.BtnB.wasPressed()) exitArm(true);
    else activatePendingArm();                    // a press during status must first be released
  }
}

void engageImu() {
  imuArmed = false;                               // a failure always needs release, then a new press
  imuProblem = "";
  if (!configured()) {
    imuProblem = "Set WiFi, station and token.";
    return;
  }
  if (!M5.Imu.isEnabled()) {
    imuProblem = "No IMU. Release A.";
    return;
  }
  if (mode == Mode::Lamp) {
    imuTarget = settings.lamp;
    imuYawLimit = 10;
    imuPitchLimit = 5;
  }
  imuRobotJson = jsonString(imuTarget);
  char message[512];
  const size_t length = imu_wire::engage(message, sizeof(message), imuRobotJson.c_str());
  if (!length) {
    imuProblem = "Robot name too long. Release A.";
    return;
  }
  String body, problem;
  imuPostMs = imuTokenMs = millis();
  bool engaged = imuPost(message, length, body, problem);
  // Retain a returned session even on a late response, solely for a best-effort release.
  imuSession = jsonField(body, "session");
  imuToken = jsonField(body, "token");
  if (!engaged || jsonField(body, "state") != "held" ||
      !imu_wire::secret(imuSession.c_str()) || !imu_wire::secret(imuToken.c_str())) {
    releaseImu(problem.length() ? problem : "Invalid engage reply. Release A.");
    return;
  }
  imuActive = true;
  if (!M5.BtnA.isPressed() || M5.BtnA.wasReleased() ||
      M5.BtnB.isPressed() || M5.BtnB.wasPressed() || imuExitRequested) {
    releaseImu();
    return;
  }
  M5.Imu.update();                                // discard motion from before/during engage
  imuMotion.reset(micros());
}

void updateImu() {
  const imu_control::Buttons input = {
      M5.BtnA.isPressed(), M5.BtnA.wasPressed(), M5.BtnA.wasReleased(),
      M5.BtnB.isPressed(), M5.BtnB.wasPressed() || imuExitRequested};
  auto action = imu_control::buttons(input, mode == Mode::Arm, imuActive, imuArmed);
  if (action == imu_control::ClutchAction::Exit) {
    exitArm(true);
    return;
  }
  if (action == imu_control::ClutchAction::Release) {
    releaseImu();
    return;
  }
  if (action == imu_control::ClutchAction::Engage) {
    engageImu();                                  // engage itself never sends a target
    if (imuExitRequested) exitArm(true);
    return;
  }
  if (!imuActive) return;
  if (WiFi.status() != WL_CONNECTED || millis() - imuTokenMs >= 400) {
    releaseImu("Connection stale. Release A.");
    if (mode == Mode::Arm) exitArm(true);
    return;
  }

  auto updated = M5.Imu.update();
  uint32_t now = micros();
  if (!(updated & m5::IMU_Class::sensor_mask_gyro)) {
    if (imuMotion.stale(now)) releaseImu("IMU stale. Release A.");
    return;
  }
  const auto& data = M5.Imu.getImuData();
  now = micros();
  if (!imuMotion.update(now, data.usec, data.gyro.z, data.gyro.x, imuYawLimit, imuPitchLimit)) {
    releaseImu("Invalid IMU. Release A.");
    return;
  }
  if (millis() - imuPostMs < IMU_INTERVAL_MS) return;

  uint32_t ageMs = (micros() - data.usec) / 1000;
  if (ageMs > 100) {
    releaseImu("IMU stale. Release A.");
    return;
  }
  char message[512];
  const size_t length = imu_wire::sample(message, sizeof(message), imuRobotJson.c_str(),
      imuSession.c_str(), imuToken.c_str(), imuMotion.yaw, imuMotion.pitch, static_cast<unsigned long>(ageMs));
  if (!length) {
    releaseImu("IMU packet invalid. Release A.");
    return;
  }
  String previousToken = std::move(imuToken);
  imuToken = "";                                  // consume locally before sending; never replay this sample
  imuPostMs = imuTokenMs = millis();
  String body, problem;
  bool sampled = imuPost(message, length, body, problem);
  String nextToken = jsonField(body, "token");
  String accepted = jsonField(body, "accepted");
  if (!sampled || jsonField(body, "state") != "held" || jsonField(body, "session") != imuSession ||
      !imu_wire::secret(nextToken.c_str()) || nextToken == previousToken || (accepted != "true" && accepted != "false")) {
    releaseImu(problem.length() ? problem : "Invalid sample reply. Release A.");
    if (mode == Mode::Arm) exitArm(true);
    return;
  }
  imuToken = std::move(nextToken);
  if (!M5.BtnA.isPressed() || M5.BtnA.wasReleased() ||
      M5.BtnB.isPressed() || M5.BtnB.wasPressed() || imuExitRequested) {
    releaseImu();
    if (imuExitRequested) exitArm(true);
    return;
  }
  M5.Imu.update();                                // no catch-up integration of time spent waiting for HTTP
  imuMotion.discard(micros());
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
  String wifi = !settings.ssid.length()            ? "no WiFi set"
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
  if (pendingArm) {
    title("Arm selected", TFT_NAVY);
    screen.setFont(&fonts::efontJA_14);
    screen.setTextColor(TFT_WHITE);
    wrap(pendingArmTarget + "\nRelease both buttons.\nB cancels to voice.", 4, 56, width);
  } else if (mode != Mode::Voice) {
    title(mode == Mode::Arm ? "ARM IMU" : "LAMP", imuActive ? TFT_DARKGREEN : imuProblem.length() ? TFT_RED : TFT_NAVY);
    screen.setFont(&fonts::efontJA_14);
    screen.setTextColor(TFT_WHITE);
    String text = (mode == Mode::Arm ? imuTarget : settings.lamp) + "\n\n";
    if (imuProblem.length()) {
      text += imuProblem + "\n\nRelease A, then press again.";
    } else if (imuActive) {
      text += "HELD: let go to release.\nYaw " + String(imuMotion.yaw, 1) + " Pitch " + String(imuMotion.pitch, 1);
    } else {
      text += "Hold A to clutch.\nLet go to release.\nNo microphone.";
    }
    if (mode == Mode::Arm) text += "\nB disables; returns to voice.";
    wrap(text, 4, 56, width);
  } else if (state == State::Recording) {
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
  state = State::Answer;
}

// ---- serial commands --------------------------------------------------------------------------------------

void command(String text) {
  text.trim();
  if (!text.length()) return;
  int space = text.indexOf(' ');
  String verb = space < 0 ? text : text.substring(0, space);
  String rest = space < 0 ? "" : text.substring(space + 1);
  if (verb == "mode") {
    if (rest != "voice" && rest != "lamp") {
      Serial.println("error mode needs voice or lamp");
      return;
    }
    if (M5.BtnA.isPressed() || M5.BtnB.isPressed() || state == State::Recording ||
        M5.Mic.isRecording() || talkMs || talkUntilMs) {
      Serial.println("error release both buttons and finish recording before changing mode");
      return;
    }
    if (mode == Mode::Arm || pendingArm) exitArm(true);
    if (imuActive) releaseImu();
    enterMode(rest == "lamp" ? Mode::Lamp : Mode::Voice);
    imuArmed = true;
    wake();
    draw();
    Serial.println("ok mode=" + rest + " volatile; boot=voice");
    return;
  }
  if (verb == "set") {
    if (mode != Mode::Voice && (imuActive || M5.BtnA.isPressed() || M5.BtnB.isPressed())) {
      Serial.println("error release both buttons before changing settings");
      return;
    }
    if (mode == Mode::Arm || pendingArm) exitArm(true);
    int split = rest.indexOf(' ');
    String key = split < 0 ? rest : rest.substring(0, split);
    String value = split < 0 ? "" : rest.substring(split + 1);
    if (key == "station") {
      while (value.endsWith("/")) value.remove(value.length() - 1);
    }
    if (!saveSetting(key, value)) {
      Serial.println("error invalid setting; known: ssid password station token lamp (nonempty)");
      return;
    }
    Serial.println("ok " + key);
    if (key == "ssid" || key == "password") {
      WiFi.disconnect();
      if (settings.ssid.length()) WiFi.begin(settings.ssid.c_str(), settings.password.c_str());
    }
  } else if (verb == "show") {
    Serial.println("ok ssid=" + settings.ssid + " password=" + (settings.password.length() ? "set" : "empty") +
                   " station=" + settings.station + " token=" + (settings.token.length() ? "set" : "empty") +
                   " lamp=" + settings.lamp + " mode=" + (mode == Mode::Arm ? "arm" : mode == Mode::Lamp ? "lamp" : "voice") +
                   " target=" + (mode == Mode::Arm ? imuTarget : mode == Mode::Lamp ? settings.lamp : "none") +
                   " wifi=" + (WiFi.status() == WL_CONNECTED ? "connected" : "not connected") +
                   " address=" + WiFi.localIP().toString() + " rssi=" + String(WiFi.RSSI()) +
                   " psram=" + String(ESP.getPsramSize()));
  } else if (verb == "talk") {
    if (mode != Mode::Voice || pendingArm) {
      Serial.println("error talk is disabled in IMU mode");
      return;
    }
    float seconds = rest.toFloat();
    if (seconds <= 0 || seconds > MAX_SECONDS || state == State::Recording || !configured() || !wav) {
      Serial.println("error talk needs seconds from 0 to " + String(MAX_SECONDS) + ", the settings, and PSRAM");
      return;
    }
    Serial.println("ok talk");
    talkMs = (uint32_t)(seconds * 1000);
  } else if (verb == "restart") {
    if (mode == Mode::Arm || pendingArm) exitArm(true);
    else if (imuActive) releaseImu();
    Serial.println("ok restart");
    Serial.flush();
    ESP.restart();
  } else {
    Serial.println("error unknown command " + verb + "; known: set show talk mode restart");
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
  M5.Imu.loadOffsetFromNVS();                       // existing calibration only; never calibrate while clutched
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

  loadSettings();
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  if (settings.ssid.length()) WiFi.begin(settings.ssid.c_str(), settings.password.c_str());
  lastActivityMs = millis();
  say(wav ? "ready" : "no PSRAM: cannot record");
  draw();
}

void loop() {
  M5.update();
  readSerial();
  if (pendingArm && (M5.BtnB.isPressed() || M5.BtnB.wasPressed())) exitArm(true);
  activatePendingArm();
  pollArmSelection();
  if (mode != Mode::Voice) {
    if (M5.BtnA.wasPressed() || M5.BtnB.wasPressed() || imuActive) wake();
    updateImu();
  } else if (!pendingArm) {
    if (!M5.BtnA.isPressed() && !M5.BtnB.isPressed()) voiceArmed = true;
    bool talking = talkUntilMs && (int32_t)(millis() - talkUntilMs) < 0;
    bool held = M5.BtnA.isPressed() || talking;
    bool pressed = (M5.BtnA.wasPressed() && voiceArmed && !M5.BtnB.isPressed() && !M5.BtnB.wasPressed()) || talkMs;

    if (pressed) wake();
    if (M5.BtnB.wasPressed() && state == State::Answer) {   // the side button clears the last answer
      state = State::Idle;
      wake();
    }

    if (state != State::Recording && pressed && wav && configured()) {
      voiceArmed = false;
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
  }

  static uint32_t lastDrawMs = 0;
  uint32_t every = state == State::Recording ? 50 : 500;
  if (millis() - lastDrawMs >= every) {
    lastDrawMs = millis();
    draw();
  }
  if (!dimmed && !imuActive && !pendingArm && state != State::Recording && millis() - lastActivityMs > DIM_AFTER_MS) {
    M5.Display.setBrightness(DIM);
    dimmed = true;
  }
  delay(5);
}
