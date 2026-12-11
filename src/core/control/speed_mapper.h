#pragma once
#include "core/param/params.h"

namespace rc {

// 内部指令源（自主导航/手机摇杆）的油门映射：
// 前进：归一化油门 [0,1] 按比例映射到当前 GPS 状态允许的 PWM 区间（限速=缩放而非削顶）；
// 倒车：映射到全 ESC 行程后钳制到区间（区间下限=1500 时禁止内部倒车）。
// 物理遥控 MANUAL 直通不经过这里（人工优先，不限速）。
class SpeedMapper {
 public:
  static uint16_t toEscUs(float throttle, bool gps_ok, const Params& p) {
    if (throttle > 1.0f) throttle = 1.0f;
    if (throttle < -1.0f) throttle = -1.0f;
    int lo = gps_ok ? p.speed_gps_pwm_min : p.speed_nogps_pwm_min;
    int hi = gps_ok ? p.speed_gps_pwm_max : p.speed_nogps_pwm_max;
    float raw = throttle >= 0
                    ? p.pwm_esc_mid + throttle * (hi - p.pwm_esc_mid)
                    : p.pwm_esc_mid + throttle * (p.pwm_esc_mid - p.pwm_esc_min);
    int v = static_cast<int>(raw + 0.5f);
    if (v < lo) v = lo;
    if (v > hi) v = hi;
    return static_cast<uint16_t>(v);
  }
};

}  // namespace rc