#pragma once

#include <cmath>
#include <cstdint>
#include <cstring>
#include "imu_payload.h"

namespace imu_control {
constexpr uint32_t FRESH_US = 100000;
constexpr uint32_t FRAME_US = 50000;
constexpr float RATE_DEG_S = 4.0f;

// A boot observes the existing generation without adopting its selection. Once
// observed, the same generation cannot re-enter after a local B/serial exit.
class Selection {
 public:
  enum class Change { None, Enable, Disable };

  Change observe(const char* generation, bool enabled) {
    if (!imu_wire::secret(generation) || std::strcmp(generation_, generation) == 0) return Change::None;
    const bool baseline = generation_[0] == '\0';
    std::memcpy(generation_, generation, sizeof(generation_));
    return baseline ? Change::None : enabled ? Change::Enable : Change::Disable;
  }

 private:
  char generation_[33] = {};
};


struct Buttons {
  bool aHeld, aPressed, aReleased, bHeld, bPressed;
};

enum class ClutchAction { None, Engage, Release, Exit };

// B wins even before the first clutch. A held across an error/mode change
// cannot re-engage until a release and a fresh press have both been observed.
inline ClutchAction buttons(const Buttons& input, bool armMode, bool active, bool& armed) {
  if (input.bHeld || input.bPressed) {
    armed = false;
    return armMode ? ClutchAction::Exit : active ? ClutchAction::Release : ClutchAction::None;
  }
  if (!input.aHeld || input.aReleased) {
    armed = !input.aHeld;
    return active ? ClutchAction::Release : ClutchAction::None;
  }
  if (input.aPressed && armed) {
    armed = false;
    return ClutchAction::Engage;
  }
  return ClutchAction::None;
}
inline float clamp(float value, float limit) {
  return value < -limit ? -limit : value > limit ? limit : value;
}

// Gyro integration is shared by both targets, with no robot/joint mapping here.
// reset/discard anchor frames after a blocking exchange: no initial/catch-up step.
class Motion {
 public:
  float yaw = 0, pitch = 0;

  void reset(uint32_t now) {
    yaw = pitch = 0;
    frameUs_ = freshUs_ = now;
  }

  void discard(uint32_t now) { frameUs_ = now; }
  bool stale(uint32_t now) const { return now - freshUs_ > FRESH_US; }

  bool update(uint32_t now, uint32_t sampleUs, float yawRate, float pitchRate,
              float yawLimit, float pitchLimit) {
    if (now - sampleUs > FRESH_US || !std::isfinite(yawRate) || !std::isfinite(pitchRate)) return false;
    uint32_t frame = now - frameUs_;
    if (frame > FRAME_US) frame = FRAME_US;
    frameUs_ = now;
    freshUs_ = sampleUs;
    const float dt = frame / 1000000.0f;
    yaw = clamp(yaw + clamp(yawRate, RATE_DEG_S) * dt, yawLimit);
    pitch = clamp(pitch + clamp(pitchRate, RATE_DEG_S) * dt, pitchLimit);
    return true;
  }

 private:
  uint32_t frameUs_ = 0, freshUs_ = 0;
};
}  // namespace imu_control
