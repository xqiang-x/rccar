#pragma once
#include <cmath>

#include "core/param/params.h"
#include "hal/types.h"

namespace rc {

// 行程安全三件套：电子围栏 / 堵转 / 翻车。
// 纯逻辑：装配层注入本地位置（相对 home）与 IMU 加速度，update 后查 cut()。
class TripGuard {
 public:
  explicit TripGuard(const Params& p) : p_(p) {}

  struct Input {
    uint32_t now_ms = 0;
    Mode mode = Mode::FAILSAFE;
    bool gps_valid = false;  // 定位有效且未超时
    float speed_mps = 0;
    int esc_us = 1500;  // 安全切断前的油门指令
    float pos_x = 0, pos_y = 0;
    bool pos_valid = false;
    float ax = 0, ay = 0, az = 1;
    uint32_t imu_ms = 0;  // 0 = 无 IMU 数据
    bool trick = false;   // 一键玩法期间（低速动作）豁免堵转判定
  };

  void update(const Input& in) {
    const Params& p = p_;
    // 围栏：只约束自主模式（MANUAL 可驶回），越界触发、回缩 2m 解除
    float d = std::hypot(in.pos_x, in.pos_y);
    home_m_ = in.pos_valid ? d : -1.0f;
    if (!p.fence_enable || !in.pos_valid || in.mode == Mode::MANUAL ||
        in.mode == Mode::FAILSAFE) {
      fence_ = false;
    } else if (d > p.fence_radius_m) {
      fence_ = true;
    } else if (d < p.fence_radius_m - 2.0f) {
      fence_ = false;
    }

    // 翻车：倾角超阈值持续 500ms → 锁存断油门；扶正 3s 解除
    bool imu_fresh = in.imu_ms != 0 && in.now_ms - in.imu_ms < 500;
    if (p.roll_enable && imu_fresh) {
      float tilt = std::atan2(std::hypot(in.ax, in.ay), std::fabs(in.az)) *
                   180.0f / static_cast<float>(M_PI);
      tilt_deg_ = tilt;
      if (tilt > p.roll_angle_deg) {
        if (roll_since_ == 0) roll_since_ = in.now_ms;
        if (in.now_ms - roll_since_ >= 500) roll_ = true;
      } else {
        roll_since_ = 0;
      }
      if (roll_) {
        if (tilt < p.roll_angle_deg - 10.0f) {
          if (upright_since_ == 0) upright_since_ = in.now_ms;
          if (in.now_ms - upright_since_ >= 3000) {
            roll_ = false;
            upright_since_ = 0;
          }
        } else {
          upright_since_ = 0;
        }
      }
    } else if (!p.roll_enable) {
      roll_ = false;
    }

    // 堵转：有油门 + GPS 速度≈0 持续 stall_ms → 锁存断油门；松油门 1s 解除。
    // 围栏/翻车已切断时电机实际无输出，不算堵转（避免恢复后被二次锁死）；
    // 玩法期间低速动作豁免堵转（翻车/围栏/电池仍生效）
    bool thr_on = !fence_ && !roll_ && !in.trick &&
                  in.esc_us > p.pwm_esc_mid + p.stall_thr_us;
    if (p.stall_enable && thr_on && in.gps_valid &&
        in.speed_mps < p.stall_speed_mps) {
      if (stall_since_ == 0) stall_since_ = in.now_ms;
      if (in.now_ms - stall_since_ >= static_cast<uint32_t>(p.stall_ms))
        stall_ = true;
    } else {
      stall_since_ = 0;
    }
    if (stall_) {
      if (!thr_on) {
        if (release_since_ == 0) release_since_ = in.now_ms;
        if (in.now_ms - release_since_ >= 1000) {
          stall_ = false;
          release_since_ = 0;
        }
      } else {
        release_since_ = 0;
      }
    }
  }

  bool fence() const { return fence_; }
  bool stall() const { return stall_; }
  bool roll() const { return roll_; }
  bool cut() const { return fence_ || stall_ || roll_; }
  float homeDist() const { return home_m_; }
  float tiltDeg() const { return tilt_deg_; }

 private:
  const Params& p_;
  bool fence_ = false, stall_ = false, roll_ = false;
  float home_m_ = -1, tilt_deg_ = 0;
  uint32_t stall_since_ = 0, release_since_ = 0;
  uint32_t roll_since_ = 0, upright_since_ = 0;
};

}  // namespace rc