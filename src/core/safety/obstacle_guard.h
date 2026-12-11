#pragma once
#include "core/param/params.h"
#include "hal/types.h"

namespace rc {

// ToF 防撞安全层（速度感知）：按当前车速算制动距离
//   d_stop = v*t_react + v^2/(2*a_brake)
// 前方净空 < d_stop + 硬余量 → 刹停；超出部分在 tof_slow_mm 缓冲内比例减速。
// 作用于 AUTO/RTH；MANUAL 由 tof_manual_brake 参数决定是否介入刹停。
class ObstacleGuard {
 public:
  explicit ObstacleGuard(const Params& p) : p_(p) {}

  float stopDist(float speed) const {
    float v = speed > 0 ? speed : 0;
    return v * p_.react_delay_s + v * v / (2 * p_.brake_decel_mps2);
  }

  float cap(int front_mm, float speed) const {
    if (!p_.tof_enable || front_mm < 0) return 1.0f;
    float d = front_mm / 1000.0f;
    float need = stopDist(speed) + p_.tof_stop_mm / 1000.0f;
    if (d <= need) return 0.0f;
    float over = d - need;
    float span = p_.tof_slow_mm / 1000.0f;
    if (over < span) return over / span;
    return 1.0f;
  }

  // 手动比例限幅：前进按 tof_stop_mm→tof_slow_mm 线性减速；
  // 倒车速度低、动力弱，减速区内缩油门会提前失速停住，故只保留 tof_stop_mm 硬停。
  float manualCap(int mm, bool reverse) const {
    if (!p_.tof_enable || mm < 0) return 1.0f;
    float d = mm / 1000.0f;
    float stop = p_.tof_stop_mm / 1000.0f;
    if (d <= stop) return 0.0f;
    if (reverse) return 1.0f;
    float slow = p_.tof_slow_mm / 1000.0f;
    if (slow <= stop) return 1.0f;
    float c = (d - stop) / (slow - stop);
    return c > 1.0f ? 1.0f : c;
  }

  bool manualBrake(const RangeReading& r, uint16_t esc_us, float speed) const {
    if (!p_.tof_enable || !p_.tof_manual_brake) return false;
    if (esc_us >= static_cast<uint16_t>(p_.pwm_esc_mid)) {
      return cap(r.front_mm, speed) == 0.0f;
    }
    return cap(r.rear_mm, speed) == 0.0f;
  }

 private:
  const Params& p_;
};

}  // namespace rc