#pragma once
#include <cstdint>

#include "core/safety/obstacle_guard.h"

namespace rc {

// 按行驶方向对油门做距离限幅：前进读前向距离，倒车读后向距离。
// mm<0（无有效测距）或传感器关闭时原样返回。
inline uint16_t capEscTowardRange(uint16_t esc_us, int mm, uint16_t mid,
                                  const ObstacleGuard& guard) {
  if (esc_us == mid || mm < 0) return esc_us;
  float c = guard.manualCap(mm, esc_us < mid);
  if (c >= 1.0f) return esc_us;
  if (esc_us > mid) {
    uint16_t out = static_cast<uint16_t>(mid + (esc_us - mid) * c + 0.5f);
    return out < mid ? mid : out;
  }
  uint16_t out = static_cast<uint16_t>(mid - (mid - esc_us) * c + 0.5f);
  return out > mid ? mid : out;
}

}  // namespace rc