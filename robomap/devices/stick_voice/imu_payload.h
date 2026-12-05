#pragma once

#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstring>

// The robot value is JSON-quoted once at engage, not on every IMU sample.
// Session and challenge values are the inbox's token_hex(16) wire contract.
namespace imu_wire {
inline bool secret(const char* value) {
  if (!value || std::strlen(value) != 32) return false;
  for (size_t i = 0; i < 32; ++i) {
    const char c = value[i];
    if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
  }
  return true;
}

inline size_t size(int written, size_t capacity) {
  return written > 0 && static_cast<size_t>(written) < capacity
      ? static_cast<size_t>(written) : 0;
}

inline size_t status(char* out, size_t capacity) {
  return size(std::snprintf(out, capacity, "{\"action\":\"status\"}"), capacity);
}

inline size_t disable(char* out, size_t capacity, const char* robotJson) {
  return size(std::snprintf(out, capacity, "{\"robot\":%s,\"action\":\"disable\"}", robotJson), capacity);
}

inline size_t engage(char* out, size_t capacity, const char* robotJson) {
  return size(std::snprintf(out, capacity, "{\"robot\":%s,\"action\":\"engage\"}", robotJson), capacity);
}

inline size_t release(char* out, size_t capacity, const char* robotJson, const char* session) {
  if (!secret(session)) return 0;
  return size(std::snprintf(out, capacity,
      "{\"robot\":%s,\"action\":\"release\",\"session\":\"%s\"}", robotJson, session), capacity);
}

inline size_t sample(char* out, size_t capacity, const char* robotJson,
                     const char* session, const char* token, float yaw, float pitch,
                     unsigned long ageMs) {
  if (!secret(session) || !secret(token) || !std::isfinite(yaw) || !std::isfinite(pitch)) return 0;
  return size(std::snprintf(out, capacity,
      "{\"robot\":%s,\"action\":\"sample\",\"session\":\"%s\",\"token\":\"%s\","
      "\"yaw_deg\":%.4f,\"pitch_deg\":%.4f,\"age_ms\":%lu}",
      robotJson, session, token, static_cast<double>(yaw), static_cast<double>(pitch), ageMs), capacity);
}
}  // namespace imu_wire
