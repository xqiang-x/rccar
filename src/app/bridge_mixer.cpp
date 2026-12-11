#include "app/bridge_mixer.h"

#include <algorithm>

namespace rc {

namespace {
constexpr uint32_t kManualTimeoutMs = 500;
constexpr int kTrickEscRangeUs = 300;  // 玩法最大油门偏移，保证低速车能完成转向
}

void BridgeMixer::setManual(float throttle, float steer, uint32_t now_ms) {
  thr_ = std::max(-1.0f, std::min(1.0f, throttle));
  str_ = std::max(-1.0f, std::min(1.0f, steer));
  manual_ms_ = now_ms;
  manual_active_ = true;
}

uint16_t BridgeMixer::mapAxis(float norm, int mid, int lo, int hi) const {
  float t = mid + norm * (norm >= 0 ? hi - mid : mid - lo);
  t = std::max(static_cast<float>(lo), std::min(static_cast<float>(hi), t));
  return static_cast<uint16_t>(t + 0.5f);
}

MixResult BridgeMixer::mix(const RcFrame& rc, uint32_t now_ms, bool phone_online) const {
  MixResult r;
  const float ts = std::max(0.0f, std::min(1.0f, p_.thr_scale));
  const int lim = std::max(0, p_.thr_limit_us);
  const int thr_lo = p_.pwm_esc_mid - lim, thr_hi = p_.pwm_esc_mid + lim;
  auto clampThr = [&](uint16_t v) {
    return static_cast<uint16_t>(std::max(thr_lo, std::min(thr_hi, static_cast<int>(v))));
  };
  const float ss = std::max(0.5f, std::min(3.0f, p_.str_scale));
  auto clampSteer = [&](int v) {
    return static_cast<uint16_t>(std::max(p_.pwm_steer_min, std::min(p_.pwm_steer_max, v)));
  };
  bool rc_fresh = rc.valid && rc.time_ms &&
                  now_ms - rc.time_ms < static_cast<uint32_t>(p_.rc_timeout_ms);
  // 手机接管期间屏蔽物理遥控：PWM→PPM 模块在发射机断电后可能仍持续出帧，
  // 只看帧新鲜度会让手机控制永远被压住；接管状态由手机显式开关。
  if (rc_fresh && !takeover_) {
    r.esc_us = clampThr(static_cast<uint16_t>(p_.pwm_esc_mid +
                                     (static_cast<int>(rc.throttle_us) - p_.pwm_esc_mid) * ts));
    r.steer_us = clampSteer(p_.pwm_steer_mid +
                            (static_cast<int>(rc.steer_us) - p_.pwm_steer_mid) * ss +
                            p_.steer_trim_us);
    r.steer_cmd_us = r.steer_us;
    r.rc_priority = true;
    return r;
  }
  if (manual_active_ && now_ms - manual_ms_ <= kManualTimeoutMs) {
    r.esc_us = clampThr(mapAxis(thr_ * ts, p_.pwm_esc_mid, p_.pwm_esc_min, p_.pwm_esc_max));
    r.steer_us = clampSteer(mapAxis(str_ * ss, p_.pwm_steer_mid, p_.pwm_steer_min, p_.pwm_steer_max) +
                            p_.steer_trim_us);
    r.steer_cmd_us = r.steer_us;
    return r;
  }
  r.esc_us = static_cast<uint16_t>(p_.pwm_esc_mid);
  r.steer_us = static_cast<uint16_t>(p_.pwm_steer_mid);
  r.steer_cmd_us = r.steer_us;
  // 只有手机链路真断（且无物理遥控）才置 failsafe。手机在线只是长时间没推摇杆时，
  // 输出的中位就是"有效的中位杆"；若把空闲态当丢控，自主模式（Mission/RTL/Offboard）
  // 下会误触发 RC-loss failsafe，App 遥测 mode 也恒为 FAILSAFE。
  r.failsafe = !phone_online;
  return r;
}

MixResult BridgeMixer::mixTrick(float throttle, float steer) const {
  MixResult r;
  throttle = std::max(-1.0f, std::min(1.0f, throttle));
  steer = std::max(-1.0f, std::min(1.0f, steer));
  int esc = p_.pwm_esc_mid + static_cast<int>(throttle * kTrickEscRangeUs);
  esc = std::max(static_cast<int>(p_.pwm_esc_min),
                 std::min(static_cast<int>(p_.pwm_esc_max), esc));
  int steer_us = p_.pwm_steer_mid +
                 static_cast<int>(steer * (steer >= 0
                                               ? p_.pwm_steer_max - p_.pwm_steer_mid
                                               : p_.pwm_steer_mid - p_.pwm_steer_min));
  steer_us = std::max(static_cast<int>(p_.pwm_steer_min),
                      std::min(static_cast<int>(p_.pwm_steer_max), steer_us));
  r.esc_us = static_cast<uint16_t>(esc);
  r.steer_us = static_cast<uint16_t>(steer_us);
  r.steer_cmd_us = r.steer_us;
  return r;
}

}  // namespace rc