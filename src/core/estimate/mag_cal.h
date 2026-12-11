#pragma once
#include <cmath>
#include <cstdint>

#include "hal/types.h"

namespace rc {

// 硬铁+软铁(对角)校准：水平旋转采样，min/max 包络求偏移与缩放。
// 进度 = min(样本数/400, 航向覆盖 bin/24)，两者都满才完成（保证转够一圈）。
// 水平旋转不激励 Z 轴 → 只标 X/Y，Z 保持默认。
class MagCalibrator {
 public:
  void start() {
    running_ = true;
    done_ = false;
    n_ = 0;
    mask_ = 0;
    for (int i = 0; i < 2; i++) {
      mn_[i] = 1e9f;
      mx_[i] = -1e9f;
    }
  }
  void stop() { running_ = false; }
  bool running() const { return running_; }

  float progress() const {
    if (!running_) return 0;
    float by_n = n_ / 400.0f;
    int cov = __builtin_popcount(mask_);
    float by_c = cov / 24.0f;
    float p = by_n < by_c ? by_n : by_c;
    return p > 1 ? 1 : p;
  }

  // 喂原始体轴磁样本；返回 true 表示本次刚好完成
  bool feed(const MagSample& s) {
    if (!running_) return false;
    const float v[2] = {s.mx, s.my};
    for (int i = 0; i < 2; i++) {
      if (v[i] < mn_[i]) mn_[i] = v[i];
      if (v[i] > mx_[i]) mx_[i] = v[i];
    }
    n_++;
    double h = std::atan2(-s.mx, s.my);
    int bin = static_cast<int>((h + M_PI) / (2 * M_PI) * 24);
    if (bin < 0) bin = 0;
    if (bin > 23) bin = 23;
    mask_ |= 1u << bin;
    if (n_ >= 400 && __builtin_popcount(mask_) >= 24) {
      running_ = false;
      done_ = true;
      float r[2], avg = 0;
      for (int i = 0; i < 2; i++) {
        off_[i] = (mn_[i] + mx_[i]) / 2;
        r[i] = (mx_[i] - mn_[i]) / 2;
        avg += r[i];
      }
      avg /= 2;
      for (int i = 0; i < 2; i++) {
        scale_[i] = r[i] > 1e-6f ? avg / r[i] : 1.0f;
      }
      return true;
    }
    return false;
  }

  bool takeResult(float off[2], float scale[2]) {
    if (!done_) return false;
    done_ = false;
    for (int i = 0; i < 2; i++) {
      off[i] = off_[i];
      scale[i] = scale_[i];
    }
    return true;
  }

 private:
  bool running_ = false, done_ = false;
  uint32_t n_ = 0, mask_ = 0;
  float mn_[2], mx_[2], off_[2] = {0, 0}, scale_[2] = {1, 1};
};

}  // namespace rc