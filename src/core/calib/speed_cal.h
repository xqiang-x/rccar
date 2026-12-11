#pragma once
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace rc {

// ToF 测速标定：按行驶方向选前/后向距离，10Hz 滑动窗口最小二乘拟合距离斜率，
// 取 |速度| 按 ESC 中位偏移（±400µs，20µs/箱）累积「PWM→车速」表，供限速参数参考。
// 纯被动：只统计油门稳定且拟合良好的窗口，不参与任何控制。无有效距离时零影响。
class SpeedCal {
 public:
  static constexpr int kOffMin = -400;
  static constexpr int kStep = 20;
  static constexpr int kBins = 41;  // -400..+400 共 41 箱

  struct Bin {
    float speed_mps = 0.0f;
    uint16_t n = 0;
  };

  static int offsetAt(int i) { return kOffMin + i * kStep; }

  void update(uint16_t esc_us, int front_mm, int rear_mm, uint16_t mid_us,
              uint32_t now_ms) {
    const int off = static_cast<int>(esc_us) - static_cast<int>(mid_us);
    const int side = off > 10 ? 1 : (off < -10 ? -1 : 0);
    if (side == 0) {
      resetWin_();
      return;
    }
    const int mm = side > 0 ? front_mm : rear_mm;
    if (mm <= 0 || mm >= 8000) {
      resetWin_();
      return;
    }
    if (side != win_side_) {
      resetWin_();
      win_side_ = side;
    }
    if (win_n_ > 0 && now_ms - last_sample_ms_ < 90) return;
    last_sample_ms_ = now_ms;
    push_(now_ms, mm, esc_us);
    evaluate_(mid_us);
  }

  const Bin& bin(int i) const { return bins_[i]; }
  int samples() const { return total_n_; }
  float lastSpeed() const { return last_speed_; }

  void clear() {
    memset(bins_, 0, sizeof(bins_));
    total_n_ = 0;
    last_speed_ = 0.0f;
    resetWin_();
    dirty_ = true;
  }

  bool dirty() const { return dirty_; }
  void clean() { dirty_ = false; }

  // 持久化 blob：magic(4) + ver(2) + count(2) + count×{u16 n, f32 speed}
  static constexpr uint32_t kMagic = 0x53433031;  // 'SC01'
  static constexpr uint16_t kVer = 1;
  static constexpr size_t kBlobSize = 8 + kBins * 6;

  size_t serialize(uint8_t* out, size_t max) const {
    if (!out || max < kBlobSize) return 0;
    uint32_t magic = kMagic;
    uint16_t ver = kVer, cnt = kBins;
    memcpy(out, &magic, 4);
    memcpy(out + 4, &ver, 2);
    memcpy(out + 6, &cnt, 2);
    uint8_t* p = out + 8;
    for (int i = 0; i < kBins; i++) {
      memcpy(p, &bins_[i].n, 2);
      memcpy(p + 2, &bins_[i].speed_mps, 4);
      p += 6;
    }
    return kBlobSize;
  }

  bool deserialize(const uint8_t* in, size_t len) {
    if (!in || len < kBlobSize) return false;
    uint32_t magic;
    uint16_t ver, cnt;
    memcpy(&magic, in, 4);
    memcpy(&ver, in + 4, 2);
    memcpy(&cnt, in + 6, 2);
    if (magic != kMagic || ver != kVer || cnt != kBins) return false;
    const uint8_t* p = in + 8;
    int total = 0;
    for (int i = 0; i < kBins; i++) {
      memcpy(&bins_[i].n, p, 2);
      memcpy(&bins_[i].speed_mps, p + 2, 4);
      if (!std::isfinite(bins_[i].speed_mps) || bins_[i].speed_mps < 0 ||
          bins_[i].speed_mps > 20) {
        bins_[i].n = 0;
        bins_[i].speed_mps = 0.0f;
      }
      total += bins_[i].n;
      p += 6;
    }
    total_n_ = total;
    resetWin_();
    dirty_ = false;
    return true;
  }

 private:
  struct Sample {
    uint32_t t;
    int mm;
    uint16_t esc;
  };

  void resetWin_() {
    win_n_ = 0;
    win_side_ = 0;
  }

  void push_(uint32_t t, int mm, uint16_t esc) {
    if (win_n_ < kWin) {
      win_[win_n_++] = Sample{t, mm, esc};
    } else {
      memmove(&win_[0], &win_[1], sizeof(Sample) * (kWin - 1));
      win_[kWin - 1] = Sample{t, mm, esc};
    }
  }

  void evaluate_(uint16_t mid_us) {
    if (win_n_ < 4) return;
    const uint32_t t0 = win_[0].t;
    if (win_[win_n_ - 1].t - t0 < 350) return;  // 窗口跨度不足

    uint16_t mn = win_[0].esc, mx = win_[0].esc;
    for (int i = 1; i < win_n_; i++) {
      if (win_[i].esc < mn) mn = win_[i].esc;
      if (win_[i].esc > mx) mx = win_[i].esc;
    }
    if (mx - mn > 20) {
      resetWin_();  // 油门不稳定，重新起窗
      return;
    }

    const double n = win_n_;
    double sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (int i = 0; i < win_n_; i++) {
      double x = (win_[i].t - t0) / 1000.0;
      double y = win_[i].mm;
      sx += x;
      sy += y;
      sxx += x * x;
      sxy += x * y;
    }
    double den = n * sxx - sx * sx;
    if (den <= 1e-9) return;
    double b = (n * sxy - sx * sy) / den;  // mm/s
    double a = (sy - b * sx) / n;
    double res = 0;
    for (int i = 0; i < win_n_; i++) {
      double x = (win_[i].t - t0) / 1000.0;
      double e = std::fabs(win_[i].mm - (a + b * x));
      if (e > res) res = e;
    }
    if (res > 30.0) return;  // 跳变/遮挡

    double speed = std::fabs(b) / 1000.0;
    if (speed < 0.1 || speed > 5.0) return;

    double mean_esc = 0;
    for (int i = 0; i < win_n_; i++) mean_esc += win_[i].esc;
    mean_esc /= n;
    int off = static_cast<int>(std::lround(mean_esc)) - static_cast<int>(mid_us);
    int idx = static_cast<int>(
        std::lround((off - kOffMin) / static_cast<double>(kStep)));
    if (idx < 0) idx = 0;
    if (idx >= kBins) idx = kBins - 1;
    Bin& bin = bins_[idx];
    bin.n++;
    bin.speed_mps += (static_cast<float>(speed) - bin.speed_mps) / bin.n;
    total_n_++;
    last_speed_ = static_cast<float>(speed);
    dirty_ = true;
    resetWin_();  // 已吸收，重新起窗（样本独立）
  }

  static constexpr int kWin = 6;
  Sample win_[kWin];
  int win_n_ = 0;
  int win_side_ = 0;
  uint32_t last_sample_ms_ = 0;
  Bin bins_[kBins];
  int total_n_ = 0;
  float last_speed_ = 0.0f;
  bool dirty_ = false;
};

}  // namespace rc