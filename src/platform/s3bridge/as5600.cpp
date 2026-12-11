#include "platform/s3bridge/as5600.h"

#include <Arduino.h>
#include <Wire.h>

#include "platform/s3bridge/hal_s3.h"

namespace rc {
namespace s3hal {
namespace {
constexpr uint8_t kAddr = 0x36;
constexpr uint8_t kRegStatus = 0x0B;
constexpr uint8_t kStatusMd = 0x20;
}  // namespace

void As5600::recover() {
  Wire1.end();
  Wire1.begin(PIN_STEER_SDA, PIN_STEER_SCL, 100000);
  Wire1.setTimeOut(3);
}

bool As5600::begin() {
  consecutive_ = 0;
  Wire1.begin(PIN_STEER_SDA, PIN_STEER_SCL, 100000);
  Wire1.setTimeOut(3);  // 3ms；I2C 从设备卡死时尽快返回传感器任务
  uint16_t raw = 0;
  uint8_t status = 0;
  present_ = read(raw, status);
  return present_;
}

bool As5600::read(uint16_t& raw, uint8_t& status) {
  Wire1.beginTransmission(kAddr);
  Wire1.write(kRegStatus);
  if (Wire1.endTransmission(false) != 0) {
    ++errors_;
    if (++consecutive_ >= 100) {
      consecutive_ = 0;
      recover();
    }
    return false;
  }
  if (Wire1.requestFrom(kAddr, static_cast<uint8_t>(3)) != 3) {
    ++errors_;
    if (++consecutive_ >= 100) {
      consecutive_ = 0;
      recover();
    }
    return false;
  }
  consecutive_ = 0;
  status = static_cast<uint8_t>(Wire1.read());
  const uint8_t hi = static_cast<uint8_t>(Wire1.read());
  const uint8_t lo = static_cast<uint8_t>(Wire1.read());
  raw = static_cast<uint16_t>(((hi & 0x0F) << 8) | lo);
  if (status & kStatusMd) present_ = true;
  return true;
}

}  // namespace s3hal
}  // namespace rc