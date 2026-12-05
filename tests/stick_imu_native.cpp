#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include "imu_control.h"

namespace {
const char* const SESSION = "0123456789abcdef0123456789abcdef";
const char* const TOKEN = "abcdef0123456789abcdef0123456789";
const char* const OTHER = "11111111111111111111111111111111";
const char* const ROBOT = "\"arm \\\"A\\\"\"";

void wire() {
  char packet[512];
  assert(imu_wire::status(packet, sizeof(packet)));
  std::puts(packet);
  assert(imu_wire::engage(packet, sizeof(packet), ROBOT));
  std::puts(packet);
  assert(imu_wire::sample(packet, sizeof(packet), ROBOT, SESSION, TOKEN, 30.0f, -15.0f, 99));
  std::puts(packet);
  assert(imu_wire::release(packet, sizeof(packet), ROBOT, SESSION));
  std::puts(packet);
  assert(imu_wire::disable(packet, sizeof(packet), ROBOT));
  std::puts(packet);

  char small[8];
  assert(!imu_wire::status(small, sizeof(small)));
  assert(!imu_wire::engage(small, sizeof(small), ROBOT));
  assert(!imu_wire::release(small, sizeof(small), ROBOT, SESSION));
  assert(!imu_wire::disable(small, sizeof(small), ROBOT));
  assert(!imu_wire::sample(small, sizeof(small), ROBOT, SESSION, TOKEN, 0, 0, 0));
  assert(!imu_wire::sample(packet, sizeof(packet), ROBOT, "short", TOKEN, 0, 0, 0));
  assert(!imu_wire::sample(packet, sizeof(packet), ROBOT, SESSION, "ABCDEF0123456789abcdef0123456789", 0, 0, 0));
  assert(!imu_wire::sample(packet, sizeof(packet), ROBOT, SESSION, TOKEN,
                           std::numeric_limits<float>::quiet_NaN(), 0, 0));
  assert(!imu_wire::sample(packet, sizeof(packet), ROBOT, SESSION, TOKEN,
                           0, std::numeric_limits<float>::infinity(), 0));
  assert(!imu_wire::release(packet, sizeof(packet), ROBOT, ""));
  assert(!imu_wire::secret(nullptr));
}

void selection() {
  using Change = imu_control::Selection::Change;
  imu_control::Selection boot;
  assert(boot.observe("bad", true) == Change::None);  // invalid replies cannot establish the baseline
  assert(boot.observe(SESSION, true) == Change::None); // a pre-reboot selection never resumes
  assert(boot.observe(SESSION, true) == Change::None);
  assert(boot.observe(TOKEN, false) == Change::Disable);
  assert(boot.observe(OTHER, true) == Change::Enable);
  // B/serial exit has no reset/replay operation: the observed generation remains consumed.
  assert(boot.observe(OTHER, true) == Change::None);
  assert(boot.observe(TOKEN, false) == Change::Disable);
  assert(boot.observe(SESSION, true) == Change::Enable);
  imu_control::Selection idle;
  assert(idle.observe(SESSION, false) == Change::None);
  assert(idle.observe(TOKEN, true) == Change::Enable);
}

void motion() {
  imu_control::Motion arm;
  arm.reset(100000);
  assert(arm.yaw == 0 && arm.pitch == 0);
  assert(arm.update(150000, 150000, 100, -100, 30, 15));
  assert(std::fabs(arm.yaw - 0.2f) < 0.00001f);
  assert(std::fabs(arm.pitch + 0.2f) < 0.00001f);
  arm.discard(1000000);                           // discard time spent waiting for HTTP
  assert(arm.update(1020000, 1020000, 4, -4, 30, 15));
  assert(std::fabs(arm.yaw - 0.28f) < 0.00001f);
  assert(std::fabs(arm.pitch + 0.28f) < 0.00001f);
  const float yaw = arm.yaw, pitch = arm.pitch;
  assert(!arm.update(1200000, 1020000, 4, 4, 30, 15));
  assert(!arm.update(1200000, 1200000, std::numeric_limits<float>::infinity(), 4, 30, 15));
  assert(arm.yaw == yaw && arm.pitch == pitch);
  assert(arm.stale(1120001));
  assert(!arm.stale(1120000));

  imu_control::Motion lamp;
  lamp.reset(0);
  arm.reset(0);
  for (uint32_t now = 50000; now <= 20000000; now += 50000) {
    assert(arm.update(now, now, 4, -4, 30, 15));
    assert(lamp.update(now, now, 4, -4, 10, 5));
  }
  assert(arm.yaw == 30 && arm.pitch == -15);
  assert(lamp.yaw == 10 && lamp.pitch == -5);
  arm.reset(0xfffffff0u);
  assert(arm.update(19984, 19984, -4, 4, 30, 15));
  assert(std::fabs(arm.yaw + 0.08f) < 0.00001f);
  assert(std::fabs(arm.pitch - 0.08f) < 0.00001f);
}
}  // namespace

void buttonTransitions() {
  using Action = imu_control::ClutchAction;
  bool armed = false;
  assert(imu_control::buttons({true, true, false, false, false}, true, false, armed) == Action::None);
  assert(imu_control::buttons({false, false, true, false, false}, true, false, armed) == Action::None);
  assert(armed);
  assert(imu_control::buttons({true, true, false, false, false}, true, false, armed) == Action::Engage);
  assert(!armed);
  assert(imu_control::buttons({true, false, false, false, false}, true, true, armed) == Action::None);
  assert(imu_control::buttons({false, false, true, false, false}, true, true, armed) == Action::Release);
  armed = false;                                  // release/failure disarms until release is observed again
  assert(imu_control::buttons({true, true, false, false, false}, true, false, armed) == Action::None);
  assert(imu_control::buttons({false, false, false, false, false}, true, false, armed) == Action::None);
  assert(armed);
  // B before any clutch and simultaneous A+B must exit without an engage.
  assert(imu_control::buttons({true, true, false, true, true}, true, false, armed) == Action::Exit);
  assert(!armed);
  assert(imu_control::buttons({false, false, false, false, true}, true, false, armed) == Action::Exit);
  assert(imu_control::buttons({true, false, false, true, true}, false, true, armed) == Action::Release);
  assert(imu_control::buttons({true, false, false, false, false}, false, false, armed) == Action::None);
}

int main(int argc, char** argv) {
  assert(argc == 2);
  if (std::strcmp(argv[1], "wire") == 0) wire();
  else if (std::strcmp(argv[1], "selection") == 0) selection();
  else if (std::strcmp(argv[1], "motion") == 0) motion();
  else if (std::strcmp(argv[1], "buttons") == 0) buttonTransitions();
  else return 2;
}
