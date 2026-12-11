#pragma once
#include <cstdint>

#include "core/param/params.h"

namespace rc {

// 电池保护：按单体电压判级（带迟滞），临界全模式断油门，低压限自主油门。
// 电压由装配层 10Hz 注入（HAL 已乘分压比）；batt_enable=0 或未注入 → UNKNOWN 不介入。
class BatteryGuard {
 public:
  enum class State { UNKNOWN, OK, LOW_VOLT, CRIT_VOLT };

  explicit BatteryGuard(const Params& p) : p_(p) {}

  void set(float pack_volts, bool valid) {
    valid_ = valid;
    volts_ = pack_volts;
    if (!p_.batt_enable || !valid || p_.batt_cells < 1) {
      state_ = State::UNKNOWN;
      return;
    }
    float cell = pack_volts / p_.batt_cells;
    // 迟滞 0.1V/单体：防负载压降导致级别抖动
    switch (state_) {
      case State::CRIT_VOLT:
        if (cell > p_.batt_crit_cell_v + 0.1f)
          state_ = cell < p_.batt_low_cell_v ? State::LOW_VOLT : State::OK;
        break;
      case State::LOW_VOLT:
        if (cell < p_.batt_crit_cell_v) state_ = State::CRIT_VOLT;
        else if (cell > p_.batt_low_cell_v + 0.1f) state_ = State::OK;
        break;
      default:
        if (cell < p_.batt_crit_cell_v) state_ = State::CRIT_VOLT;
        else if (cell < p_.batt_low_cell_v) state_ = State::LOW_VOLT;
        else state_ = State::OK;
        break;
    }
  }

  State state() const { return state_; }
  float volts() const { return volts_; }
  bool valid() const { return valid_ && p_.batt_enable; }
  // 自主油门上限系数：低压半油门，临界停车（MANUAL 临界也在 VehicleApp 断）
  float throttleCap() const {
    if (state_ == State::CRIT_VOLT) return 0.0f;
    if (state_ == State::LOW_VOLT) return 0.5f;
    return 1.0f;
  }

 private:
  const Params& p_;
  State state_ = State::UNKNOWN;
  float volts_ = 0;
  bool valid_ = false;
};

}  // namespace rc