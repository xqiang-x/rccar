#include "core/nav/coords.h"

#include <cmath>

namespace rc {
namespace {

constexpr double kA = 6378245.0;
constexpr double kEE = 0.00669342162296594323;

double transformLat(double x, double y) {
  double r = -100.0 + 2.0 * x + 3.0 * y + 0.2 * y * y + 0.1 * x * y +
             0.2 * std::sqrt(std::fabs(x));
  r += (20.0 * std::sin(6.0 * x * M_PI) + 20.0 * std::sin(2.0 * x * M_PI)) *
       2.0 / 3.0;
  r += (20.0 * std::sin(y * M_PI) + 40.0 * std::sin(y / 3.0 * M_PI)) * 2.0 /
       3.0;
  r += (160.0 * std::sin(y / 12.0 * M_PI) + 320.0 * std::sin(y * M_PI / 30.0)) *
       2.0 / 3.0;
  return r;
}

double transformLon(double x, double y) {
  double r = 300.0 + x + 2.0 * y + 0.1 * x * x + 0.1 * x * y +
             0.1 * std::sqrt(std::fabs(x));
  r += (20.0 * std::sin(6.0 * x * M_PI) + 20.0 * std::sin(2.0 * x * M_PI)) *
       2.0 / 3.0;
  r += (20.0 * std::sin(x * M_PI) + 40.0 * std::sin(x / 3.0 * M_PI)) * 2.0 /
       3.0;
  r += (150.0 * std::sin(x / 12.0 * M_PI) +
        300.0 * std::sin(x / 30.0 * M_PI)) *
       2.0 / 3.0;
  return r;
}

}  // namespace

bool outOfChina(double lat, double lon) {
  return lon < 72.004 || lon > 137.8347 || lat < 0.8293 || lat > 55.8271;
}

GeoPoint wgsToGcj(const GeoPoint& wgs) {
  if (outOfChina(wgs.lat, wgs.lon)) return wgs;
  double dLat = transformLat(wgs.lon - 105.0, wgs.lat - 35.0);
  double dLon = transformLon(wgs.lon - 105.0, wgs.lat - 35.0);
  double radLat = wgs.lat / 180.0 * M_PI;
  double magic = std::sin(radLat);
  magic = 1 - kEE * magic * magic;
  double sqrtMagic = std::sqrt(magic);
  dLat = (dLat * 180.0) / ((kA * (1 - kEE)) / (magic * sqrtMagic) * M_PI);
  dLon = (dLon * 180.0) / (kA / sqrtMagic * std::cos(radLat) * M_PI);
  return {wgs.lat + dLat, wgs.lon + dLon};
}

GeoPoint gcjToWgs(const GeoPoint& gcj) {
  if (outOfChina(gcj.lat, gcj.lon)) return gcj;
  GeoPoint w = gcj;
  for (int i = 0; i < 3; i++) {
    GeoPoint g = wgsToGcj(w);
    w.lat += gcj.lat - g.lat;
    w.lon += gcj.lon - g.lon;
  }
  return w;
}

void LocalFrame::setOrigin(double lat, double lon) {
  lat0_ = lat;
  lon0_ = lon;
  valid_ = true;
}

Pt LocalFrame::toLocal(double lat, double lon) const {
  double x = (lon - lon0_) * 111320.0 * std::cos(lat0_ * M_PI / 180.0);
  double y = (lat - lat0_) * 111320.0;
  return {x, y};
}

GeoPoint LocalFrame::toGlobal(double x, double y) const {
  double lat = lat0_ + y / 111320.0;
  double lon = lon0_ + x / (111320.0 * std::cos(lat0_ * M_PI / 180.0));
  return {lat, lon};
}

double dist(const Pt& a, const Pt& b) {
  return std::hypot(a.x - b.x, a.y - b.y);
}

double wrapPi(double a) {
  while (a > M_PI) a -= 2 * M_PI;
  while (a < -M_PI) a += 2 * M_PI;
  return a;
}

double crossTrack(const Pt& p, const std::vector<Pt>& path) {
  if (path.empty()) return 0;
  if (path.size() == 1) return dist(p, path[0]);
  double best = 1e18;
  for (size_t i = 0; i + 1 < path.size(); i++) {
    const Pt& a = path[i];
    const Pt& b = path[i + 1];
    double dx = b.x - a.x, dy = b.y - a.y;
    double len2 = dx * dx + dy * dy;
    double t = len2 > 0 ? ((p.x - a.x) * dx + (p.y - a.y) * dy) / len2 : 0;
    if (t < 0) t = 0;
    if (t > 1) t = 1;
    best = std::min(best, std::hypot(p.x - (a.x + t * dx), p.y - (a.y + t * dy)));
  }
  return best;
}

std::vector<Pt> simplify(const std::vector<Pt>& pts, double eps) {
  if (pts.size() < 3) return pts;
  std::vector<bool> keep(pts.size(), false);
  keep.front() = keep.back() = true;
  std::vector<std::pair<size_t, size_t>> stack{{0, pts.size() - 1}};
  while (!stack.empty()) {
    auto [a, b] = stack.back();
    stack.pop_back();
    double dmax = 0;
    size_t idx = a;
    for (size_t i = a + 1; i < b; i++) {
      double d = crossTrack(pts[i], {pts[a], pts[b]});
      if (d > dmax) {
        dmax = d;
        idx = i;
      }
    }
    if (dmax > eps) {
      keep[idx] = true;
      stack.push_back({a, idx});
      stack.push_back({idx, b});
    }
  }
  std::vector<Pt> out;
  for (size_t i = 0; i < pts.size(); i++) {
    if (keep[i]) out.push_back(pts[i]);
  }
  return out;
}

}  // namespace rc