#include "platform/esp32/hal_esp32.h"

namespace rc {
namespace esp32hal {

volatile uint32_t Esp32RcIn::rise_thr_ = 0, Esp32RcIn::rise_str_ = 0;
volatile uint32_t Esp32RcIn::upd_thr_ = 0, Esp32RcIn::upd_str_ = 0;
volatile uint16_t Esp32RcIn::w_thr_ = 1500, Esp32RcIn::w_str_ = 1500;

void Esp32RcIn::isrThr() {
  uint32_t now = micros();
  if (digitalRead(PIN_RC_THR)) {
    rise_thr_ = now;
  } else {
    uint32_t w = now - rise_thr_;
    if (w >= 500 && w <= 2500) {
      w_thr_ = static_cast<uint16_t>(w);
      upd_thr_ = millis();
    }
  }
}

void Esp32RcIn::isrStr() {
  uint32_t now = micros();
  if (digitalRead(PIN_RC_STR)) {
    rise_str_ = now;
  } else {
    uint32_t w = now - rise_str_;
    if (w >= 500 && w <= 2500) {
      w_str_ = static_cast<uint16_t>(w);
      upd_str_ = millis();
    }
  }
}

void Esp32RcIn::begin() {
  pinMode(PIN_RC_THR, INPUT);
  pinMode(PIN_RC_STR, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_RC_THR), isrThr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_RC_STR), isrStr, CHANGE);
}

RcFrame Esp32RcIn::read() {
  RcFrame f;
  uint32_t now = ::millis();
  noInterrupts();
  uint32_t ut = upd_thr_, us = upd_str_;
  uint16_t wt = w_thr_, ws = w_str_;
  interrupts();
  bool ft = ut && now - ut < 100;
  bool fs = us && now - us < 100;
  f.valid = ft && fs;
  f.throttle_us = ft ? wt : 1500;
  f.steer_us = fs ? ws : 1500;
  f.time_ms = ut > us ? ut : us;
  return f;
}

bool Esp32Imu::begin() {
  if (!bus_.writeReg(0x68, 0x6B, 0x00)) return false;  // wake
  bus_.writeReg(0x68, 0x1B, 0x00);                    // gyro ±250dps
  return true;
}

bool Esp32Imu::read(ImuSample& out) {
  uint8_t b[14];
  if (!bus_.readRegs(0x68, 0x3B, b, 14)) return false;
  auto be16 = [](const uint8_t* p) {
    return static_cast<int16_t>((p[0] << 8) | p[1]);
  };
  out.ax = be16(b) / 16384.0f;
  out.ay = be16(b + 2) / 16384.0f;
  out.az = be16(b + 4) / 16384.0f;
  out.gyro_z_rps = be16(b + 12) / 131.0f * static_cast<float>(M_PI) / 180.0f;
  out.time_ms = ::millis();
  return true;
}

bool Esp32Mag::begin() {
  if (!bus_.writeReg(0x0D, 0x0B, 0x01)) return false;
  bus_.writeReg(0x0D, 0x09, 0x0D);
  return true;
}

bool Esp32Mag::read(MagSample& out) {
  uint8_t b[6];
  if (!bus_.readRegs(0x0D, 0x00, b, 6)) return false;
  auto le16 = [](const uint8_t* p) {
    return static_cast<int16_t>((p[1] << 8) | p[0]);
  };
  out.mx = le16(b) / 12000.0f;
  out.my = le16(b + 2) / 12000.0f;
  out.mz = le16(b + 4) / 12000.0f;
  out.time_ms = ::millis();
  return true;
}

}  // namespace esp32hal
}  // namespace rc