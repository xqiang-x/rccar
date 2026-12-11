#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace rc {

// 转向角标定：记录“指令 us + AS5600 原始角”三点的对应关系，并据此做双向映射。
// us 端点用实际捕获值，不假设一定等于 pwm_steer_min/max，所以 str_scale/trim 不影响标定。
struct SteerCal {
  static constexpr int kCounts = 4096;
  static constexpr int kMinSpan = 100;
  static constexpr uint32_t kMagic = 0x53434C31;  // "SCL1"
  static constexpr uint16_t kVersion = 1;

  bool valid = false;
  bool have_center = false, have_left = false, have_right = false;
  uint16_t us_center = 1500, us_left = 1000, us_right = 2000;
  uint16_t raw_center = 0, raw_left = 0, raw_right = 0;
  int dir = 1;  // +1: raw 随向右指令增大；-1: 反向

  void clear() { *this = SteerCal{}; }

  void setCenter(uint16_t raw, uint16_t us) {
    raw_center = raw;
    us_center = us;
    have_center = true;
    valid = false;
  }
  void setLeft(uint16_t raw, uint16_t us) {
    raw_left = raw;
    us_left = us;
    have_left = true;
    valid = false;
  }
  void setRight(uint16_t raw, uint16_t us) {
    raw_right = raw;
    us_right = us;
    have_right = true;
    valid = false;
  }

  // 校验三点并计算方向。任一端点顺序/跨距不合理都拒绝，避免角度环正反馈。
  bool build() {
    valid = false;
    if (!have_center || !have_left || !have_right) return false;
    if (!(us_left < us_center && us_center < us_right)) return false;
    const int dr = wrapCounts(static_cast<int>(raw_right) - raw_center);
    const int dl = wrapCounts(static_cast<int>(raw_left) - raw_center);
    if (dr == 0) return false;
    dir = dr > 0 ? 1 : -1;
    const int span_right = dir * dr;
    const int span_left = -dir * dl;
    if (span_right < kMinSpan || span_left < kMinSpan) return false;
    if (span_right >= kCounts / 2 || span_left >= kCounts / 2) return false;
    valid = true;
    return true;
  }

  static int wrapCounts(int d) {
    d %= kCounts;
    if (d > kCounts / 2) d -= kCounts;
    if (d < -kCounts / 2) d += kCounts;
    return d;
  }

  // 0°=机械中位；向右/左分别映射到 ±max_steer_deg。超出标定范围时夹紧。
  float rawToDeg(uint16_t raw, float max_steer_deg) const {
    if (!valid || !(max_steer_deg > 0.0f) || dir == 0) return 0.0f;
    const int span_right = dir * wrapCounts(static_cast<int>(raw_right) - raw_center);
    const int span_left = -dir * wrapCounts(static_cast<int>(raw_left) - raw_center);
    if (span_right <= 0 || span_left <= 0) return 0.0f;
    const float signed_counts =
        static_cast<float>(dir * wrapCounts(static_cast<int>(raw) - raw_center));
    float ratio;
    if (signed_counts >= 0.0f)
      ratio = signed_counts / static_cast<float>(span_right);
    else
      ratio = signed_counts / static_cast<float>(span_left);
    return clampDeg(ratio * max_steer_deg, max_steer_deg);
  }

  float usToDeg(uint16_t us, float max_steer_deg) const {
    if (!valid || !(max_steer_deg > 0.0f)) return 0.0f;
    float ratio;
    if (us >= us_center) {
      const int span = static_cast<int>(us_right) - us_center;
      if (span <= 0) return 0.0f;
      ratio = static_cast<float>(static_cast<int>(us) - us_center) / span;
    } else {
      const int span = us_center - static_cast<int>(us_left);
      if (span <= 0) return 0.0f;
      ratio = static_cast<float>(static_cast<int>(us) - us_center) / span;
    }
    return clampDeg(ratio * max_steer_deg, max_steer_deg);
  }

 private:
  static float clampDeg(float v, float limit) {
    if (!std::isfinite(v)) return 0.0f;
    return std::max(-limit, std::min(limit, v));
  }
};

struct SteerCalBlob {
  uint32_t magic = SteerCal::kMagic;
  uint16_t version = SteerCal::kVersion;
  uint16_t reserved = 0;
  SteerCal cal;
};

}  // namespace rc