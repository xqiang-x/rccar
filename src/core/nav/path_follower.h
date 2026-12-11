#pragma once
#include <cmath>
#include <vector>

#include "core/nav/coords.h"
#include "core/param/params.h"

namespace rc {

struct Pose {
  double x = 0, y = 0, heading = 0;
  float speed = 0;
};

struct DriveCmd {
  float throttle = 0;  // [-1,1]，交给 SpeedMapper 限速
  float steer = 0;     // [-1,1]，右转为正
};

// 循迹算法接口（扩展点④）：可换 Stanley/LQR 等
class IPathFollower {
 public:
  virtual ~IPathFollower() = default;
  virtual void setPath(const std::vector<Pt>& path) = 0;
  virtual DriveCmd follow(const Pose& pose, bool& done) = 0;
};

class PurePursuit : public IPathFollower {
 public:
  explicit PurePursuit(const Params& p) : p_(p) {}

  void setPath(const std::vector<Pt>& path) override {
    path_ = path;
    seg_ = 0;
  }

  DriveCmd follow(const Pose& pose, bool& done) override {
    done = false;
    DriveCmd cmd;
    if (path_.size() < 2) {
      done = true;
      return cmd;
    }
    Pt pos{pose.x, pose.y};
    Pt end = path_.back();
    double dist_end = dist(pos, end);
    // 终点用更严的到点判定，让蠕行把车停到点上而非半径边界
    double done_r = std::min(0.35, static_cast<double>(p_.waypoint_radius_m));
    if (dist_end < done_r && seg_ >= path_.size() - 2) {
      done = true;
      return cmd;
    }

    // 前视距离随速度自适应
    double ld = std::max<double>(p_.pursuit_lookahead_m, pose.speed * 0.8);
    // 末段剩余路径不足前视距离时直接瞄准终点，避免前视圆交点落到车后方
    // （闭环路线起点=终点，须限定末段）
    Pt goal = (seg_ >= path_.size() - 2 && dist_end < ld) ? end : lookahead(pos, ld);

    double bearing = std::atan2(goal.x - pos.x, goal.y - pos.y);
    double alpha = wrapPi(bearing - pose.heading);
    float thr;
    if (std::fabs(alpha) > M_PI / 2) {
      // 目标在车后方：纯追踪奇异点(sin≈0)，满舵转向目标再走
      cmd.steer = alpha > 0 ? 1.0f : -1.0f;
      thr = 0.3f * p_.cruise_throttle;
    } else {
      double kappa = 2.0 * std::sin(alpha) / ld;
      double steer_rad = std::atan(kappa * p_.wheelbase_mm / 1000.0);
      double max_rad = p_.max_steer_deg * M_PI / 180.0;
      cmd.steer = static_cast<float>(std::max(-1.0, std::min(1.0, steer_rad / max_rad)));
      // 巡航油门，转弯越急越减速
      thr = p_.cruise_throttle * (1.0f - 0.6f * std::fabs(cmd.steer));
      if (thr < 0.15f * p_.cruise_throttle) thr = 0.15f * p_.cruise_throttle;
    }
    // 接近终点二次收油，抑制滑行过冲（闭环路线起点=终点，须限定末段才收油）；
    // 保留蠕行下限，确保能爬进到点半径而不是提前失速停住
    if (seg_ >= path_.size() - 2 && dist_end < 3.0) {
      thr *= static_cast<float>((dist_end / 3.0) * (dist_end / 3.0));
      if (thr < 0.15f * p_.cruise_throttle) thr = 0.15f * p_.cruise_throttle;
    }
    cmd.throttle = thr;
    return cmd;
  }

 private:
  // 前视交点只在 [当前段, +2] 窗口内找，避免闭环路线上选中后方段；
  // 无交点则取全路径最近点
  Pt lookahead(const Pt& pos, double ld) {
    while (seg_ + 2 < path_.size() &&
           dist(pos, path_[seg_ + 1]) < p_.waypoint_radius_m) {
      seg_++;
    }
    size_t last = std::min(seg_ + 2, path_.size() - 2);
    Pt best{};
    bool found = false;
    for (size_t i = seg_; i <= last; i++) {
      Pt c = circleIntersect(pos, ld, path_[i], path_[i + 1]);
      if (std::isfinite(c.x)) {
        best = c;
        found = true;
      }
    }
    if (found) return best;
    return nearestOnPath(pos);
  }

  // 圆(圆心 pos 半径 ld)与线段 ab 的交点，取靠 b 一侧；无交点返回 NaN
  static Pt circleIntersect(const Pt& pos, double ld, const Pt& a, const Pt& b) {
    Pt nan{NAN, NAN};
    double dx = b.x - a.x, dy = b.y - a.y;
    double fx = a.x - pos.x, fy = a.y - pos.y;
    double A = dx * dx + dy * dy;
    if (A < 1e-12) return nan;
    double B = 2 * (fx * dx + fy * dy);
    double C = fx * fx + fy * fy - ld * ld;
    double disc = B * B - 4 * A * C;
    if (disc < 0) return nan;
    disc = std::sqrt(disc);
    double t2 = (-B + disc) / (2 * A);
    double t1 = (-B - disc) / (2 * A);
    double t = (t2 >= 0 && t2 <= 1) ? t2 : ((t1 >= 0 && t1 <= 1) ? t1 : -1);
    if (t < 0) return nan;
    return {a.x + t * dx, a.y + t * dy};
  }

  Pt nearestOnPath(const Pt& pos) {
    Pt best = path_[0];
    double bd = 1e18;
    for (size_t i = 0; i + 1 < path_.size(); i++) {
      const Pt& a = path_[i];
      const Pt& b = path_[i + 1];
      double dx = b.x - a.x, dy = b.y - a.y;
      double len2 = dx * dx + dy * dy;
      double t = len2 > 0 ? ((pos.x - a.x) * dx + (pos.y - a.y) * dy) / len2 : 0;
      t = std::max(0.0, std::min(1.0, t));
      Pt c{a.x + t * dx, a.y + t * dy};
      double d = dist(pos, c);
      if (d < bd) {
        bd = d;
        best = c;
      }
    }
    return best;
  }

  const Params& p_;
  std::vector<Pt> path_;
  size_t seg_ = 0;
};

}  // namespace rc