#pragma once
#include <cstdint>
#include <vector>

namespace rc {

struct RcFrame {
  uint16_t throttle_us = 1500;
  uint16_t steer_us = 1500;
  uint32_t time_ms = 0;
  bool valid = false;
};

struct GpsFix {
  bool valid = false;
  double lat = 0.0, lon = 0.0;
  float speed_mps = 0.0f;
  float course_rad = 0.0f;  // 北为 0，顺时针
  uint8_t sats = 0;
  uint32_t time_ms = 0;
};

struct ImuSample {
  float gyro_z_rps = 0.0f;
  float ax = 0.0f, ay = 0.0f, az = 1.0f;
  uint32_t time_ms = 0;
};

struct MagSample {
  float mx = 0.0f, my = 0.0f, mz = 0.0f;
  uint32_t time_ms = 0;
};

struct RangeReading {
  int front_mm = -1;  // -1 = 无效/未接
  int rear_mm = -1;
  uint32_t time_ms = 0;
};

// 极坐标扫描（扫描舵机+ToF 或仿真）：车体前向 ±60° 扇区
struct ScanBin {
  float angle_rad = 0;  // 相对车头，右正
  float dist_m = 0;
};
struct Scan {
  uint32_t time_ms = 0;
  std::vector<ScanBin> bins;
};

struct PwmCommand {
  uint16_t esc_us = 1500;
  uint16_t steer_us = 1500;
  uint16_t pan_us = 1500;   // 云台水平舵机
  uint16_t tilt_us = 1500;  // 云台俯仰舵机
  bool light_front = false;
  bool light_rear = false;
  bool turn_left = false;
  bool turn_right = false;
  bool buzzer = false;
};

enum class Mode { MANUAL, AUTO, RTH, FAILSAFE };

inline const char* modeName(Mode m) {
  switch (m) {
    case Mode::MANUAL: return "MANUAL";
    case Mode::AUTO: return "AUTO";
    case Mode::RTH: return "RTH";
    case Mode::FAILSAFE: return "FAILSAFE";
  }
  return "?";
}

}  // namespace rc