#pragma once
#include <cmath>
#include <vector>

#include "core/nav/coords.h"

namespace rc {

// 电子围栏多边形（WGS84）：局部等距平面 + 射线法判断内外。
// 场地 <几 km 时误差可忽略；边界点结果不保证，视为围栏外更安全。
class GeoFence {
 public:
  void setPoints(const std::vector<GeoPoint>& pts) { pts_ = pts; }
  void clear() { pts_.clear(); }
  const std::vector<GeoPoint>& points() const { return pts_; }
  bool valid() const { return pts_.size() >= 3; }

  bool contains(double lat, double lon) const {
    if (!valid()) return false;
    const size_t n = pts_.size();
    const double cos_lat = std::cos(pts_[0].lat * kDegToRad);
    const double x = (lon - pts_[0].lon) * kMetersPerDeg * cos_lat;
    const double y = (lat - pts_[0].lat) * kMetersPerDeg;
    bool inside = false;
    for (size_t i = 0, j = n - 1; i < n; j = i++) {
      const double xi = (pts_[i].lon - pts_[0].lon) * kMetersPerDeg * cos_lat;
      const double yi = (pts_[i].lat - pts_[0].lat) * kMetersPerDeg;
      const double xj = (pts_[j].lon - pts_[0].lon) * kMetersPerDeg * cos_lat;
      const double yj = (pts_[j].lat - pts_[0].lat) * kMetersPerDeg;
      if (((yi > y) != (yj > y)) &&
          (x < (xj - xi) * (y - yi) / (yj - yi) + xi)) {
        inside = !inside;
      }
    }
    return inside;
  }

 private:
  static constexpr double kMetersPerDeg = 111320.0;
  static constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

  std::vector<GeoPoint> pts_;
};

}  // namespace rc