#pragma once
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "core/nav/coords.h"

namespace rc {

// 原路返回轨迹记录：armed + GPS 有效时，间隔 ≥1s 且位移 ≥2m 才采样；
// 满 250 点后丢弃最旧点（环形），保证记录的是最近一段行程。
class TrailRecorder {
 public:
  static constexpr size_t kMaxPoints = 250;
  static constexpr uint32_t kMinIntervalMs = 1000;
  static constexpr double kMinDistM = 2.0;

  // 返回 true 表示本次采样入列
  bool update(uint32_t now_ms, double lat, double lon, bool armed, bool gps_valid) {
    if (!armed || !gps_valid || lat == 0.0 || lon == 0.0) return false;
    GeoPoint p{lat, lon};
    if (!pts_.empty()) {
      if (static_cast<uint32_t>(now_ms - last_ms_) < kMinIntervalMs) return false;
      if (distanceM(pts_.back(), p) < kMinDistM) return false;
    }
    if (pts_.size() >= kMaxPoints) pts_.erase(pts_.begin());
    pts_.push_back(p);
    last_ms_ = now_ms;
    return true;
  }

  void clear() {
    pts_.clear();
    last_ms_ = 0;
  }
  bool empty() const { return pts_.empty(); }
  size_t size() const { return pts_.size(); }
  const std::vector<GeoPoint>& points() const { return pts_; }

  std::vector<GeoPoint> reversed() const {
    return std::vector<GeoPoint>(pts_.rbegin(), pts_.rend());
  }

 private:
  static double distanceM(const GeoPoint& a, const GeoPoint& b) {
    constexpr double kMetersPerDeg = 111320.0;
    constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
    const double cos_lat = std::cos((a.lat + b.lat) * 0.5 * kDegToRad);
    const double dx = (b.lon - a.lon) * kMetersPerDeg * cos_lat;
    const double dy = (b.lat - a.lat) * kMetersPerDeg;
    return std::sqrt(dx * dx + dy * dy);
  }

  std::vector<GeoPoint> pts_;
  uint32_t last_ms_ = 0;
};

}  // namespace rc