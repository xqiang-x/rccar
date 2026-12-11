#pragma once
#include <cstdint>

namespace rc {

// 传感器任务 → 控制任务/遥测的只读快照。所有字段均为标量，配合 portMUX 拷贝。
struct SensorSnapshot {
  bool as5600_ok = false;
  uint16_t steer_raw = 0;
  uint8_t as5600_status = 0;
  uint32_t as5600_ms = 0;
  uint32_t as5600_err = 0;

  bool imu_ok = false;
  uint32_t imu_ms = 0;
  float imu_yaw = 0;        // rad，模块/积分输出，未乘安装方向
  float imu_yaw_rate = 0;   // rad/s
  float imu_roll = 0;
  float imu_pitch = 0;
  uint8_t imu_proto = 0;    // 0=未识别；确认协议后由驱动置非 0
  uint32_t imu_rx = 0;
  uint32_t imu_err = 0;
  uint8_t imu_cal_state = 0;  // 0=空闲 1=采集中 2=完成 3=不可用/失败
  bool imu_calibrated = false;
};

}  // namespace rc