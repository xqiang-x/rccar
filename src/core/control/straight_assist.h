#pragma once
#include <algorithm>
#include <cmath>

#include "core/nav/coords.h"
#include "core/param/params.h"

namespace rc {

// 直线保持辅助：MANUAL 且转向杆在中位死区内时，锁存当前航向为目标，
// 用 航向PI + 陀螺角速度D 输出限幅修正量叠加在遥控指令上。
// 打杆出死区/倒车/低速/无航向/开关关闭 → 完全直通，人工优先。
class StraightAssist {
 public:
  explicit StraightAssist(const Params& p) : p_(p) {}

  // 兼容旧调用：只按速度门控，假定前进油门。
  uint16_t update(uint32_t now_ms, uint16_t rc_steer_us, double heading,
                  float yaw_rate, float speed, bool heading_valid) {
    return updateEx(now_ms, rc_steer_us,
                    static_cast<uint16_t>(p_.pwm_esc_mid +
                                          std::max(0, p_.assist_min_thr_us) + 1),
                    heading, yaw_rate, speed, true, heading_valid);
  }

  // esc/speed_valid：无 GPS 时用前进油门作为运动代理；有 GPS 时严格按 assist_min_speed。
  uint16_t updateEx(uint32_t now_ms, uint16_t rc_steer_us, uint16_t esc_us,
                    double heading, float yaw_rate, float speed,
                    bool speed_valid, bool heading_valid) {
    // 中位以混控后实际指令为准：steer_trim_us 是机械零位修正，不能被当成打杆。
    int dev = static_cast<int>(rc_steer_us) - (p_.pwm_steer_mid + p_.steer_trim_us);
    if (dev < 0) dev = -dev;
    const bool forward = static_cast<int>(esc_us) > p_.pwm_esc_mid;
    const bool motion = speed_valid
                            ? speed >= p_.assist_min_speed
                            : static_cast<int>(esc_us) - p_.pwm_esc_mid >=
                                  std::max(0, p_.assist_min_thr_us);
    const bool cond = p_.assist_enable && heading_valid && forward && motion &&
                      dev <= p_.assist_deadband_us;
    if (!cond) {
      engaged_ = false;
      integ_ = 0;
      last_ms_ = now_ms;
      return rc_steer_us;
    }
    if (!engaged_) {
      engaged_ = true;
      target_ = heading;
      integ_ = 0;
    }
    float dt = last_ms_ != 0 ? (now_ms - last_ms_) / 1000.0f : 0.0f;
    last_ms_ = now_ms;
    if (dt > 0.1f) dt = 0.1f;

    double err = wrapPi(target_ - heading);
    integ_ += err * dt;
    if (integ_ > 0.3) integ_ = 0.3;
    if (integ_ < -0.3) integ_ = -0.3;
    float trim = p_.assist_kp * static_cast<float>(err) +
                 p_.assist_ki * static_cast<float>(integ_) - p_.assist_kd * yaw_rate;
    if (trim > p_.assist_max_trim_us) trim = static_cast<float>(p_.assist_max_trim_us);
    if (trim < -p_.assist_max_trim_us) trim = -static_cast<float>(p_.assist_max_trim_us);
    if (p_.assist_dir < 0) trim = -trim;

    int out = static_cast<int>(rc_steer_us) + static_cast<int>(std::lround(trim));
    if (out < p_.pwm_steer_min) out = p_.pwm_steer_min;
    if (out > p_.pwm_steer_max) out = p_.pwm_steer_max;
    return static_cast<uint16_t>(out);
  }

  void reset() {
    engaged_ = false;
    integ_ = 0;
    last_ms_ = 0;
  }

  bool active() const { return engaged_; }

 private:
  const Params& p_;
  bool engaged_ = false;
  double target_ = 0;
  double integ_ = 0;
  uint32_t last_ms_ = 0;
};

}  // namespace rc