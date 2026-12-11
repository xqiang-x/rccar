#pragma once
#include <vector>

namespace rc {

struct GeoPoint {
  double lat = 0, lon = 0;
};

struct Pt {
  double x = 0, y = 0;  // 本地 ENU 米：x 东，y 北
};

// GCJ-02(高德/国测局) ⇄ WGS-84(GPS) 转换
GeoPoint wgsToGcj(const GeoPoint& wgs);
GeoPoint gcjToWgs(const GeoPoint& gcj);  // 迭代反解，误差 <1mm
bool outOfChina(double lat, double lon);

// 本地切平面：以 home 为原点的小范围等距近似（场地 <几 km 误差可忽略）
class LocalFrame {
 public:
  void setOrigin(double lat, double lon);
  bool valid() const { return valid_; }
  Pt toLocal(double lat, double lon) const;
  GeoPoint toGlobal(double x, double y) const;
  double originLat() const { return lat0_; }
  double originLon() const { return lon0_; }

 private:
  double lat0_ = 0, lon0_ = 0;
  bool valid_ = false;
};

double dist(const Pt& a, const Pt& b);
double wrapPi(double a);
// 点到折线的最近距离（横向误差评估用）
double crossTrack(const Pt& p, const std::vector<Pt>& path);
// Ramer-Douglas-Peucker 折线简化（返航面包屑去噪）
std::vector<Pt> simplify(const std::vector<Pt>& pts, double eps);

}  // namespace rc