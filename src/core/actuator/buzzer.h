#pragma once
#include <cstdint>

namespace rc {

// 有源蜂鸣器提示音：事件一次性鸣叫 + 电池告警循环鸣叫（告警优先）。
// 装配层每控制周期 update() 取电平；事件由协议/模式仲裁触发。
class BuzzerController {
 public:
  enum class Beep { NONE, SINGLE, DOUBLE, TRIPLE, LOW_BATT, CRIT_BATT };

  void event(Beep b) {
    if (b == Beep::NONE || b == Beep::LOW_BATT || b == Beep::CRIT_BATT) return;
    pending_ = b;
    start_ms_ = 0;  // 下次 update 启动
  }
  void setAlarm(Beep b) { alarm_ = b; }

  bool update(uint32_t now_ms) {
    if (alarm_ == Beep::CRIT_BATT) return (now_ms / 200) % 2 == 0;
    if (alarm_ == Beep::LOW_BATT) return now_ms % 2000 < 100;
    if (pending_ == Beep::NONE) return false;
    if (start_ms_ == 0) start_ms_ = now_ms;
    uint32_t t = now_ms - start_ms_;
    bool on = false;
    switch (pending_) {
      case Beep::SINGLE: on = t < 100; break;
      case Beep::DOUBLE: on = t < 100 || (t >= 200 && t < 300); break;
      case Beep::TRIPLE:
        on = t < 80 || (t >= 160 && t < 240) || (t >= 320 && t < 400);
        break;
      default: break;
    }
    if (t > 500) pending_ = Beep::NONE;
    return on;
  }

 private:
  Beep pending_ = Beep::NONE;
  Beep alarm_ = Beep::NONE;
  uint32_t start_ms_ = 0;
};

}  // namespace rc