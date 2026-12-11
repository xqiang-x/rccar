#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

#include "core/param/params.h"

namespace rc {

// AS5600 转向角内环：把“目标转向角”跟踪到实测转向角。
// 只做 P 修正，避免和舵机内部位置环叠加积分；只修正小量，机械极限由标定端点/输出限幅兜底。
class SteerAngleLoop {
 public:
  explicit SteerAngleLoop(const Params& p) : p_(p) {}

  uint16_t update(uint16_t cmd_us, float desired_deg, float measured_deg,
                  bool valid) {
    last_trim_ = 0;
    last_err_ = 0;
    if (!p_.steer_cl_enable || !valid || !std::isfinite(desired_deg) ||
        !std::isfinite(measured_deg)) {
      active_ = false;
      return cmd_us;
    }
    active_ = true;
    const float err = desired_deg - measured_deg;
    last_err_ = err;
    if (std::fabs(err) > p_.steer_cl_deadband_deg) {
      const float lim = static_cast<float>(std::max(0, p_.steer_cl_max_trim_us));
      float trim = p_.steer_cl_kp * err;
      trim = std::max(-lim, std::min(lim, trim));
      last_trim_ = static_cast<int>(std::lround(trim));
    }
    int out = static_cast<int>(cmd_us) + last_trim_;
    out = std::max(p_.pwm_steer_min, std::min(p_.pwm_steer_max, out));
    return static_cast<uint16_t>(out);
  }

  void reset() {
    active_ = false;
    last_trim_ = 0;
    last_err_ = 0;
  }
  bool active() const { return active_; }
  int trimUs() const { return last_trim_; }
  float errorDeg() const { return last_err_; }

 private:
  const Params& p_;
  bool active_ = false;
  int last_trim_ = 0;
  float last_err_ = 0;
};

}  // namespace rc