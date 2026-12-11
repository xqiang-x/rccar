#pragma once
#include <cstdint>
#include <string>

#include "hal/types.h"

namespace rc {

// NMEA-0183 解析（GGA: 位置/定位/卫星数；RMC: 速度/航向），喂整行或流式字符均可
class NmeaParser {
 public:
  void feed(const char* data, size_t len);
  void feedLine(const std::string& line);
  // 取出最近 fix（time_ms 由调用方时钟打戳）
  GpsFix fix() const { return fix_; }
  uint32_t lastSentenceMs() const { return last_ms_; }
  void setClockMs(uint32_t now) { now_ms_ = now; }

 private:
  void parse(const std::string& s);
  std::string buf_;
  GpsFix fix_;
  uint32_t now_ms_ = 0;
  uint32_t last_ms_ = 0;
};

}  // namespace rc