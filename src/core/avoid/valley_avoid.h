#pragma once
#include <cstdint>
#include <utility>
#include <vector>

#include "core/nav/path_follower.h"
#include "hal/types.h"

namespace rc {

// 世界固定局部占用栅格（128x128 @0.1m，覆盖 [-1.4, 11.4)m，适配场地路线）。
// 扫描射线沿途清零、端点累加，随时间衰减 → 稳定谷地判断 + 仪表盘可视化。
class OccupancyGrid {
 public:
  static constexpr int N = 128;
  static constexpr float RES = 0.1f;
  static constexpr float MAX_RANGE = 3.2f;
  static constexpr float OX = -1.4f, OY = -1.4f;

  void integrate(const Pose& pose, const Scan& scan) {
    for (auto& c : c_) {
      if (c > 2) c -= 2;
    }
    for (const auto& b : scan.bins) {
      double a = pose.heading + b.angle_rad;
      double sx = std::sin(a), cy = std::cos(a);
      float d = b.dist_m < MAX_RANGE ? b.dist_m : MAX_RANGE;
      for (float t = 0.1f; t < d - 0.08f; t += RES) {
        int i = idx(static_cast<float>(pose.x + t * sx),
                    static_cast<float>(pose.y + t * cy));
        if (i >= 0) c_[i] = c_[i] > 30 ? c_[i] - 30 : 0;
      }
      if (b.dist_m < MAX_RANGE) {
        int i = idx(static_cast<float>(pose.x + d * sx),
                    static_cast<float>(pose.y + d * cy));
        if (i >= 0) {
          int v = c_[i] + 80;
          c_[i] = static_cast<uint8_t>(v > 255 ? 255 : v);
        }
      }
    }
  }

  // 从车位沿世界角 angle 的净空距离
  float clearance(const Pose& pose, double angle, float max_dist) const {
    double sx = std::sin(angle), cy = std::cos(angle);
    for (float t = 0.15f; t < max_dist; t += RES) {
      int i = idx(static_cast<float>(pose.x + t * sx),
                  static_cast<float>(pose.y + t * cy));
      if (i >= 0 && c_[i] > 128) return t;
    }
    return max_dist;
  }

  const uint8_t* cells() const { return c_; }
  void reset() {
    for (auto& c : c_) c = 0;
  }

 private:
  int idx(float x, float y) const {
    int cx = static_cast<int>((x - OX) / RES);
    int cy = static_cast<int>((y - OY) / RES);
    if (cx < 0 || cx >= N || cy < 0 || cy >= N) return -1;
    return cy * N + cx;
  }
  uint8_t c_[N * N]{};
};

// VFH 简化：极坐标净空直方图 → 自由谷地 → 选最接近期望方向的谷心转向。
// 期望方向被挡才改舵；净空不足按比例限速/刹停。
class ValleyAvoid {
 public:
  explicit ValleyAvoid(const Params& p) : p_(p) {}

  DriveCmd adjust(const DriveCmd& nav, const Pose& pose,
                  const OccupancyGrid& g) const {
    if (!p_.avoid_enable) return nav;
    constexpr int NB = 25;
    constexpr float STEP = 5.0f * static_cast<float>(M_PI) / 180.0f;
    constexpr float HALF = 60.0f * static_cast<float>(M_PI) / 180.0f;
    float margin = p_.avoid_margin_m + pose.speed * 0.3f;
    // 走廊语义：候选方向上任何占用点的横向距离 < margin 即视为被挡
    // （射线净空会漏掉"擦边通过"的方向）
    std::vector<std::pair<float, float>> obs;
    const uint8_t* cells = g.cells();
    for (int cy = 0; cy < OccupancyGrid::N; cy++) {
      for (int cx = 0; cx < OccupancyGrid::N; cx++) {
        if (cells[cy * OccupancyGrid::N + cx] > 128) {
          obs.emplace_back(OccupancyGrid::OX + (cx + 0.5f) * OccupancyGrid::RES,
                           OccupancyGrid::OY + (cy + 0.5f) * OccupancyGrid::RES);
        }
      }
    }
    float clr[NB];
    bool free[NB];
    for (int i = 0; i < NB; i++) {
      float a = -HALF + i * STEP;
      double wa = pose.heading + a;
      float ux = static_cast<float>(std::sin(wa)), uy = static_cast<float>(std::cos(wa));
      bool blocked = false;
      float dmin = OccupancyGrid::MAX_RANGE;
      for (const auto& o : obs) {
        float vx = o.first - static_cast<float>(pose.x);
        float vy = o.second - static_cast<float>(pose.y);
        float along = vx * ux + vy * uy;
        float lat = std::fabs(vx * uy - vy * ux);
        if (along > 0 && along < OccupancyGrid::MAX_RANGE && lat < margin) {
          blocked = true;
          if (along < dmin) dmin = along;
        }
      }
      clr[i] = dmin;
      free[i] = !blocked;
    }
    float max_rad = p_.max_steer_deg * static_cast<float>(M_PI) / 180.0f;
    float desired = nav.steer * max_rad;
    int di = static_cast<int>((desired + HALF) / STEP);
    if (di < 0) di = 0;
    if (di >= NB) di = NB - 1;

    DriveCmd out = nav;
    if (!free[di]) {
      float best_score = 1e9f;
      float best_center = 0;
      bool found = false;
      int s = -1;
      for (int i = 0; i <= NB; i++) {
        bool f = i < NB && free[i];
        if (f && s < 0) s = i;
        if (!f && s >= 0) {
          if (i - s >= 3) {
            float center = -HALF + (s + i - 1) * 0.5f * STEP;
            float score = std::fabs(center - desired);
            if (score < best_score) {
              best_score = score;
              best_center = center;
              found = true;
            }
          }
          s = -1;
        }
      }
      if (!found) {
        out.throttle = 0;
        return out;
      }
      out.steer = best_center / max_rad;
      if (out.steer > 1) out.steer = 1;
      if (out.steer < -1) out.steer = -1;
    }
    // 限速看车头方向净空（而非所选谷地方向），接近障碍即蠕行；
    // 保留最低蠕行速度：阿克曼车静止无法转向
    int fi = static_cast<int>(HALF / STEP);
    float span = p_.avoid_slow_m - margin;
    float cap = span > 0.05f ? (clr[fi] - margin) / span : 0.0f;
    if (cap < 0.08f) cap = 0.08f;
    if (cap > 1) cap = 1;
    out.throttle = nav.throttle * cap;
    return out;
  }

 private:
  const Params& p_;
};

}  // namespace rc