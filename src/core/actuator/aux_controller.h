#pragma once
#include <algorithm>
#include <cstdint>

#include "core/param/params.h"

namespace rc {

// 辅助输出：摄像头云台（水平/俯仰两舵机）+ 前/后车灯 + 转向灯。
// 云台目标归一化 [-1,1]，输出按 slew 限速防舵机打齿；
// 后灯 = 手动开关 OR 刹车自动点亮（light_brake_enable）；
// 转向灯跟转向指令联动闪烁，FAILSAFE 双闪（危险报警）。
class AuxController {
 public:
  struct Output {
    uint16_t pan_us = 1500, tilt_us = 1500;
    bool front = false, rear = false;
    bool turn_left = false, turn_right = false;
  };

  explicit AuxController(const Params& p) : p_(p) {}

  void setGimbal(float pan, float tilt) {
    pan_ = std::max(-1.0f, std::min(1.0f, pan));
    tilt_ = std::max(-1.0f, std::min(1.0f, tilt));
  }
  void centerGimbal() { pan_ = tilt_ = 0; }
  void setLights(bool front, bool rear) {
    front_ = front;
    rear_ = rear;
  }
  float pan() const { return pan_; }
  float tilt() const { return tilt_; }
  bool front() const { return front_; }
  bool rear() const { return rear_; }

  Output update(uint32_t now_ms, uint16_t esc_us, float speed_mps,
                uint16_t steer_us, bool failsafe) {
    float dt = last_ms_ == 0 ? 0.01f : (now_ms - last_ms_) * 0.001f;
    last_ms_ = now_ms;
    if (dt <= 0 || dt > 0.5f) dt = 0.01f;

    Output o;
    if (p_.gimbal_enable) {
      float pan_t = target(pan_, p_.gimbal_pan_mid, p_.gimbal_pan_min, p_.gimbal_pan_max);
      float tilt_t = target(tilt_, p_.gimbal_tilt_mid, p_.gimbal_tilt_min, p_.gimbal_tilt_max);
      if (!inited_) {
        cur_pan_ = static_cast<float>(p_.gimbal_pan_mid);
        cur_tilt_ = static_cast<float>(p_.gimbal_tilt_mid);
        inited_ = true;
      }
      float step = p_.gimbal_slew_us_per_s > 0 ? p_.gimbal_slew_us_per_s * dt : 1e9f;
      cur_pan_ += std::max(-step, std::min(step, pan_t - cur_pan_));
      cur_tilt_ += std::max(-step, std::min(step, tilt_t - cur_tilt_));
      o.pan_us = static_cast<uint16_t>(cur_pan_ + 0.5f);
      o.tilt_us = static_cast<uint16_t>(cur_tilt_ + 0.5f);
    } else {
      o.pan_us = static_cast<uint16_t>(p_.gimbal_pan_mid);
      o.tilt_us = static_cast<uint16_t>(p_.gimbal_tilt_mid);
    }

    bool braking = p_.light_brake_enable && speed_mps > 0.3f &&
                   esc_us < p_.pwm_esc_mid - 50;
    o.front = front_;
    o.rear = rear_ || braking;

    if (p_.turn_enable) {
      bool phase = (now_ms / 500) % 2 == 0;  // 1Hz 闪烁
      int dev = static_cast<int>(steer_us) - p_.pwm_steer_mid;
      if (failsafe) {
        o.turn_left = o.turn_right = phase;
      } else if (dev < -p_.turn_threshold_us) {
        o.turn_left = phase;
      } else if (dev > p_.turn_threshold_us) {
        o.turn_right = phase;
      }
    }
    return o;
  }

 private:
  static float target(float norm, int mid, int lo, int hi) {
    return mid + norm * (norm >= 0 ? hi - mid : mid - lo);
  }

  const Params& p_;
  float pan_ = 0, tilt_ = 0;
  bool front_ = false, rear_ = false;
  float cur_pan_ = 1500, cur_tilt_ = 1500;
  bool inited_ = false;
  uint32_t last_ms_ = 0;
};

}  // namespace rc