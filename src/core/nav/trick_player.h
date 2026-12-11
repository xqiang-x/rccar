#pragma once
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "core/nav/path_follower.h"
#include "core/param/params.h"

namespace rc {

enum class TrickId { NONE, UTURN, WIGGLE, ROCK, DONUT };

inline const char* trickName(TrickId t) {
  switch (t) {
    case TrickId::UTURN: return "uturn";
    case TrickId::WIGGLE: return "wiggle";
    case TrickId::ROCK: return "rock";
    case TrickId::DONUT: return "donut";
    default: return "";
  }
}

inline TrickId trickFromName(const std::string& s) {
  if (s == "uturn") return TrickId::UTURN;
  if (s == "wiggle") return TrickId::WIGGLE;
  if (s == "rock") return TrickId::ROCK;
  if (s == "donut") return TrickId::DONUT;
  return TrickId::NONE;
}

// 一键玩法播放器（扩展点④旁支）：把玩法编排成动作相位序列。
// 转向相位带目标角度——航向可用时闭环精确转到角度（几何时长兼作超时保护），
// 航向不可用时按自行车模型几何估算的时长开环兜底。纯逻辑，仿真/真机同一套。
class TrickPlayer {
 public:
  explicit TrickPlayer(const Params& p) : p_(p) {}

  void start(TrickId id, uint32_t now) {
    id_ = id;
    build();
    idx_ = 0;
    phase_start_ = now;
    yaw_set_ = false;
    active_ = id != TrickId::NONE && !phases_.empty();
  }

  void stop() {
    active_ = false;
    id_ = TrickId::NONE;
    phases_.clear();
  }

  bool active() const { return active_; }
  TrickId id() const { return id_; }

  // yaw: 当前融合航向(rad)；yaw_valid: 航向可用。done: 整段玩法完成。
  DriveCmd tick(uint32_t now, double yaw, bool yaw_valid, bool& done) {
    done = false;
    DriveCmd cmd;
    if (!active_) {
      done = true;
      return cmd;
    }
    const Phase& ph = phases_[idx_];
    if (!yaw_set_) {
      yaw_prev_ = yaw;
      yaw_cum_ = 0;
      yaw_set_ = true;
    }
    cmd.throttle = ph.throttle * p_.trick_throttle;
    cmd.steer = ph.steer;

    bool phase_done;
    if (ph.yaw_target != 0 && yaw_valid) {
      yaw_cum_ += wrapPi(yaw - yaw_prev_);
      yaw_prev_ = yaw;
      phase_done = ph.yaw_target > 0 ? yaw_cum_ >= ph.yaw_target
                                     : yaw_cum_ <= ph.yaw_target;
      // 航向闭环超时保护：几何估算 ×2.5，防航向异常时无限转
      if (now - phase_start_ > ph.dur_ms * 2.5) phase_done = true;
    } else {
      phase_done = now - phase_start_ >= ph.dur_ms;
    }

    if (phase_done) {
      idx_++;
      yaw_set_ = false;
      phase_start_ = now;
      if (idx_ >= phases_.size()) {
        active_ = false;
        done = true;
        return DriveCmd{};
      }
    }
    return cmd;
  }

 private:
  struct Phase {
    float steer;
    float throttle;
    uint32_t dur_ms;
    double yaw_target;  // rad，0=纯定时；符号与 steer 一致
  };

  // 自行车模型：满舵转弯半径 R=L/tan(δ)，角速度 ω=v/R → 转 A 弧度耗时 A/ω
  uint32_t turnMs(double angle_rad) const {
    double L = p_.wheelbase_mm / 1000.0;
    double delta = p_.max_steer_deg * M_PI / 180.0;
    double v = std::max(0.2, static_cast<double>(p_.trick_speed_mps));
    double omega = v * std::tan(delta) / std::max(0.05, L);
    double t = angle_rad / std::max(0.05, omega) * 1000.0;
    return static_cast<uint32_t>(std::max(200.0, std::min(8000.0, t)));
  }

  uint32_t driveMs(double dist_m) const {
    double v = std::max(0.2, static_cast<double>(p_.trick_speed_mps));
    return static_cast<uint32_t>(std::max(150.0, std::min(4000.0, dist_m / v * 1000.0)));
  }

  void build() {
    phases_.clear();
    const double swing = 25.0 * M_PI / 180.0;
    switch (id_) {
      case TrickId::UTURN:
        phases_.push_back({1.0f, 0.8f, turnMs(M_PI), M_PI});
        phases_.push_back({0.0f, 0.0f, 250, 0});
        break;
      case TrickId::WIGGLE:
        for (int i = 0; i < 3; i++) {
          phases_.push_back({-1.0f, 0.6f, turnMs(swing), -swing});
          phases_.push_back({1.0f, 0.6f, turnMs(swing), swing});
        }
        phases_.push_back({0.0f, 0.0f, 200, 0});
        break;
      case TrickId::ROCK:
        for (int i = 0; i < 2; i++) {
          phases_.push_back({0.0f, 0.8f, driveMs(0.5), 0});
          phases_.push_back({0.0f, 0.0f, 250, 0});
          phases_.push_back({0.0f, -0.8f, driveMs(0.5), 0});
          phases_.push_back({0.0f, 0.0f, 250, 0});
        }
        break;
      case TrickId::DONUT:
        phases_.push_back({1.0f, 0.8f, turnMs(2 * M_PI), 2 * M_PI});
        phases_.push_back({0.0f, 0.0f, 250, 0});
        break;
      default:
        break;
    }
  }

  const Params& p_;
  TrickId id_ = TrickId::NONE;
  std::vector<Phase> phases_;
  size_t idx_ = 0;
  bool active_ = false;
  uint32_t phase_start_ = 0;
  bool yaw_set_ = false;
  double yaw_prev_ = 0, yaw_cum_ = 0;
};

}  // namespace rc