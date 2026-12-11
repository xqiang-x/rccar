#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

#include "core/calib/steer_cal.h"
#include "core/control/steer_angle_loop.h"
#include "core/control/straight_assist.h"
#include "core/param/params.h"
#include "core/sensor/sensor_snapshot.h"

namespace rc {

struct DriveInputs {
  uint16_t steer_us = 1500;  // 混合器/trick 输出，辅助前
  uint16_t esc_us = 1500;
  bool failsafe = false;
  bool trick_active = false;
  bool cal_mode = false;  // 转向标定期间强制旁路
  bool px4_att_valid = false;
  double px4_yaw = 0;       // rad，北=0 顺时针
  float px4_yaw_rate = 0;   // rad/s
  float speed = 0;
  bool speed_valid = false;  // GPS 速度有效
  SensorSnapshot sensors;
};

struct DriveOutputs {
  uint16_t steer_cmd_us = 1500;  // 辅助前
  uint16_t steer_us = 1500;      // 辅助+角度环后
  bool assist_active = false;
  int assist_src = 0;  // 0=无航向 1=PX4 2=IMU
  float assist_trim_us = 0;
  bool heading_valid = false;
  float assist_heading_deg = 0;
  float assist_rate = 0;
  bool steer_angle_valid = false;
  float steer_angle_deg = 0;
  bool steer_cl_active = false;
  float steer_cl_trim_us = 0;
  bool steer_cal_valid = false;
  bool steer_cal_mode = false;
};

// 手动驾驶辅助编排：航向源选择 → 直线辅助 → AS5600 角度闭环。
// 纯逻辑，不触碰 HAL；failsafe/trick/标定模式完全直通。
class DriveAssist {
 public:
  explicit DriveAssist(const Params& p) : p_(p), assist_(p), angle_(p) {}

  DriveOutputs apply(uint32_t now_ms, const DriveInputs& in, const SteerCal& cal) {
    DriveOutputs o;
    o.steer_cmd_us = in.steer_us;
    o.steer_us = in.steer_us;
    o.steer_cal_valid = cal.valid;
    o.steer_cal_mode = in.cal_mode;

    if (in.failsafe || in.trick_active || in.cal_mode) {
      assist_.reset();
      angle_.reset();
      last_src_ = 0;
      return o;
    }

    const uint32_t imu_age = now_ms - in.sensors.imu_ms;
    const bool imu_fresh = p_.imu_enable && in.sensors.imu_ok &&
                           in.sensors.imu_ms != 0 && imu_age <= 250;
    const float imu_sign = p_.imu_yaw_sign < 0 ? -1.0f : 1.0f;

    double heading = 0;
    float rate = 0;
    int src = 0;
    if (in.px4_att_valid) {
      src = 1;
      heading = in.px4_yaw;
      rate = imu_fresh ? in.sensors.imu_yaw_rate * imu_sign : in.px4_yaw_rate;
    } else if (p_.assist_imu_fallback && imu_fresh) {
      src = 2;
      heading = static_cast<double>(in.sensors.imu_yaw) * imu_sign;
      rate = in.sensors.imu_yaw_rate * imu_sign;
    }

    if (src != last_src_) assist_.reset();
    last_src_ = src;
    o.assist_src = src;
    o.heading_valid = src != 0;
    o.assist_heading_deg = static_cast<float>(heading * 180.0 / M_PI);
    o.assist_rate = rate;

    uint16_t steer = in.steer_us;
    if (src != 0) {
      steer = assist_.updateEx(now_ms, in.steer_us, in.esc_us, heading, rate,
                               in.speed, in.speed_valid, true);
      o.assist_active = assist_.active();
      o.assist_trim_us = static_cast<float>(steer) - in.steer_us;
    } else {
      assist_.reset();
    }
    o.steer_us = steer;

    const uint32_t as_age = now_ms - in.sensors.as5600_ms;
    const bool angle_fresh = in.sensors.as5600_ok && in.sensors.as5600_ms != 0 &&
                             as_age <= 200;
    o.steer_angle_valid = cal.valid && angle_fresh;
    if (o.steer_angle_valid) {
      o.steer_angle_deg =
          cal.rawToDeg(in.sensors.steer_raw, p_.max_steer_deg);
    }
    const bool loop_valid = o.steer_angle_valid && p_.steer_cl_enable;
    const float desired =
        cal.valid ? cal.usToDeg(steer, p_.max_steer_deg) : 0.0f;
    uint16_t final_us = angle_.update(steer, desired, o.steer_angle_deg, loop_valid);
    // 角度环修正不得越过标定端点，避免在机械极限处持续顶舵机。
    if (loop_valid) {
      const int lo = std::min(cal.us_left, cal.us_right);
      const int hi = std::max(cal.us_left, cal.us_right);
      final_us = static_cast<uint16_t>(
          std::max(lo, std::min(hi, static_cast<int>(final_us))));
    }
    o.steer_us = final_us;
    o.steer_cl_active = angle_.active();
    o.steer_cl_trim_us = static_cast<float>(final_us) - steer;
    return o;
  }

 private:
  const Params& p_;
  StraightAssist assist_;
  SteerAngleLoop angle_;
  int last_src_ = 0;
};

}  // namespace rc