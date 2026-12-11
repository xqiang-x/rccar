#pragma once
#include "core/param/params.h"
#include "hal/types.h"

namespace rc {

// 模式仲裁：遥控永远最高优先级。
// - 遥控信号超时 → FAILSAFE（油门中位），并撤销自主请求，恢复后须重新下发
// - 任何模式下遥控打杆超过阈值 → 立即夺权回 MANUAL
class ModeManager {
 public:
  explicit ModeManager(const Params& p) : p_(p) {}

  void requestMode(Mode m) {
    if (m != Mode::FAILSAFE) requested_ = m;
  }

  Mode update(uint32_t now_ms, const RcFrame& rc) {
    // 有符号差：同 tick 内帧时间戳可能比 now 大 1ms，无符号会下溢误判丢失
    int32_t age = static_cast<int32_t>(now_ms - rc.time_ms);
    bool rc_fresh = rc.valid && age <= p_.rc_timeout_ms;
    if (!rc_fresh) {
      if (active_ != Mode::FAILSAFE) {
        fs_start_ = now_ms;
        prev_requested_ = requested_;
      }
      active_ = Mode::FAILSAFE;
      return active_;
    }
    if (active_ == Mode::FAILSAFE) {
      // 短暂停滞(<1s, 调度抖动)恢复原模式；真实遥控丢失(>=1s)降级 MANUAL 需重新请求
      requested_ = (now_ms - fs_start_ < 1000) ? prev_requested_ : Mode::MANUAL;
    }
    int dev = static_cast<int>(rc.throttle_us) - p_.pwm_esc_mid;
    if (dev < 0) dev = -dev;
    if (dev > kOverrideDevUs) requested_ = Mode::MANUAL;
    active_ = requested_;
    return active_;
  }

  Mode mode() const { return active_; }
  Mode requested() const { return requested_; }

 private:
  static constexpr int kOverrideDevUs = 80;
  const Params& p_;
  Mode requested_ = Mode::MANUAL;
  Mode active_ = Mode::MANUAL;
  Mode prev_requested_ = Mode::MANUAL;
  uint32_t fs_start_ = 0;
};

}  // namespace rc