#pragma once
#include <cmath>

#include "core/nav/coords.h"
#include "hal/types.h"

namespace rc {

// 航向融合：陀螺积分为主，磁力计低频修漂移，GPS 航向运动时辅助。
// 互补滤波起步；接口不变可换 Mahony/EKF（扩展点③）。
// 航向约定：北为 0，顺时针为正（与 GPS course、模型一致）。
class HeadingEstimator {
 public:
  void init(double heading) {
    h_ = wrapPi(heading);
    init_ = true;
  }
  bool initialized() const { return init_; }

  void predict(float gyro_z_rps, float dt) {
    if (init_) h_ = wrapPi(h_ + gyro_z_rps * dt);
  }

  void aidMag(double mag_heading, double weight = 0.005) {
    if (init_) h_ = wrapPi(h_ + weight * wrapPi(mag_heading - h_));
  }

  void aidGps(double course_rad, float speed_mps) {
    if (init_ && speed_mps > 1.0f)
      h_ = wrapPi(h_ + 0.05 * wrapPi(course_rad - h_));
  }

  double heading() const { return h_; }

 private:
  double h_ = 0;
  bool init_ = false;
};

// 磁样本 → 航向（mx=车体右向分量, my=前向分量；北在车体系=(-sin h, cos h)）
inline double magHeading(const MagSample& m) {
  return std::atan2(-m.mx, m.my);
}

}  // namespace rc