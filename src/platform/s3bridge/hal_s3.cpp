#include "platform/s3bridge/hal_s3.h"

#include <VL53L1X.h>
#include <Wire.h>

#include <cstring>

namespace rc {
namespace s3hal {

volatile uint32_t S3RcIn::rise_thr_ = 0, S3RcIn::rise_str_ = 0;
volatile uint32_t S3RcIn::upd_thr_ = 0, S3RcIn::upd_str_ = 0;
volatile uint16_t S3RcIn::w_thr_ = 1500, S3RcIn::w_str_ = 1500;

void S3RcIn::isrThr() {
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

void S3RcIn::isrStr() {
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

void S3RcIn::begin() {
  pinMode(PIN_RC_THR, INPUT);
  pinMode(PIN_RC_STR, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_RC_THR), isrThr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_RC_STR), isrStr, CHANGE);
}

RcFrame S3RcIn::read() {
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

volatile uint32_t S3PpmIn::fall_us_ = 0, S3PpmIn::ok_ms_ = 0;
volatile uint16_t S3PpmIn::ch_[8] = {1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500};
volatile uint16_t S3PpmIn::pub_[8] = {1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500};
volatile uint16_t S3PpmIn::hist_[3][8];
volatile uint8_t S3PpmIn::idx_ = 0, S3PpmIn::hidx_ = 0;

// PPM 帧解码：下降沿间隔=通道脉宽，间隔≥3ms 判帧同步头。
// 发布值取逐通道最近 3 帧中值：单帧毛刺被中值剔除，真实打杆仅延迟约 1 帧（不卡顿）。100ms 无有效帧判无效。
void S3PpmIn::isr() {
  uint32_t now = micros();
  uint32_t w = now - fall_us_;
  fall_us_ = now;
  if (w >= 3000) {  // 同步间隔 → 上一帧结束，入历史并按中值发布
    uint8_t n = idx_;
    if (n >= 4) {
      uint8_t s = hidx_ % 3;
      for (uint8_t k = 0; k < 8; ++k) hist_[s][k] = ch_[k];
      ++hidx_;
      for (uint8_t k = 0; k < 8; ++k) {
        uint16_t a = hist_[0][k], b = hist_[1][k], c = hist_[2][k];
        uint16_t mn = a < b ? a : b, mx = a > b ? a : b;
        pub_[k] = mn > c ? mn : (mx < c ? mx : c);  // median3
      }
      ok_ms_ = millis();
    }
    idx_ = 0;
  } else if (w >= 700 && w <= 2300 && idx_ < 8) {
    ch_[idx_++] = static_cast<uint16_t>(w);
  }
}

void S3PpmIn::begin() {
  for (uint8_t i = 0; i < 3; ++i)
    for (uint8_t k = 0; k < 8; ++k) hist_[i][k] = 1500;
  idx_ = 0;
  hidx_ = 0;
  pinMode(PIN_RC_THR, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_RC_THR), isr, FALLING);
}

RcFrame S3PpmIn::read() {
  RcFrame f;
  uint32_t now = ::millis();
  noInterrupts();
  uint32_t fm = ok_ms_;
  uint16_t thr = (thr_ch_ >= 1 && thr_ch_ <= 8) ? pub_[thr_ch_ - 1] : 1500;
  uint16_t str = (str_ch_ >= 1 && str_ch_ <= 8) ? pub_[str_ch_ - 1] : 1500;
  interrupts();
  f.valid = fm && (now - fm < 100);
  f.throttle_us = f.valid ? thr : 1500;
  f.steer_us = f.valid ? str : 1500;
  f.time_ms = fm;
  return f;
}

namespace {
uint16_t crc16Modbus(const uint8_t* d, size_t n) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < n; ++i) {
    crc ^= d[i];
    for (int b = 0; b < 8; ++b)
      crc = (crc & 1) ? static_cast<uint16_t>((crc >> 1) ^ 0xA001) : static_cast<uint16_t>(crc >> 1);
  }
  return crc;
}
}  // namespace

void S3ToF::begin() { uart_.begin(115200, SERIAL_8N1, PIN_TOF_RX, PIN_TOF_TX); }

void S3ToF::poll(uint32_t now_ms) {
  while (uart_.available()) {
    if (len_ >= sizeof(buf_)) len_ = 0;
    buf_[len_++] = static_cast<uint8_t>(uart_.read());
    ++rx_bytes_;

    // 帧: 01 03 02 HI LO CRCL CRCH（跳过前导杂字节）
    while (len_ >= 1 && buf_[0] != 0x01) {
      memmove(buf_, buf_ + 1, --len_);
    }
    if (len_ >= 7) {
      uint16_t crc = crc16Modbus(buf_, 5);
      if (buf_[1] == 0x03 && buf_[2] == 0x02 && (crc & 0xFF) == buf_[5] &&
          (crc >> 8) == buf_[6]) {
        int d = (buf_[3] << 8) | buf_[4];
        if (d > 0) {
          front_mm_ = d;
          last_ok_ms_ = now_ms;
        }
        len_ = 0;
      } else {
        memmove(buf_, buf_ + 1, --len_);  // 坏帧/错位，丢首字节重同步
      }
    }
  }
  if (front_mm_ > 0 && now_ms - last_ok_ms_ > 500) front_mm_ = -1;
}

namespace {
VL53L1X rear_sensor;
constexpr uint16_t kRearOutOfRange = 8190;
constexpr uint32_t kRearPollMs = 50;
bool wire_begun = false;
}  // namespace

void S3RearToF::begin() {
  pinMode(PIN_TOF_R_SHUT, OUTPUT);
  digitalWrite(PIN_TOF_R_SHUT, LOW);
  delay(2);
  digitalWrite(PIN_TOF_R_SHUT, HIGH);
  delay(10);
  if (!wire_begun) {
    Wire.begin(PIN_TOF_R_SDA, PIN_TOF_R_SCL, 100000);
    wire_begun = true;
  }
  rear_sensor.setTimeout(100);
  bool ok = false;
  for (int i = 0; i < 3 && !ok; i++) {
    if (i) {
      delay(100);
      pinMode(PIN_TOF_R_SHUT, OUTPUT);
      digitalWrite(PIN_TOF_R_SHUT, LOW);
      delay(2);
      digitalWrite(PIN_TOF_R_SHUT, HIGH);
      delay(10);
    }
    ok = rear_sensor.init();
  }
  if (!ok) {
    uint16_t id = rear_sensor.readReg16Bit(VL53L1X::IDENTIFICATION__MODEL_ID);
    uint8_t fs = rear_sensor.readReg(VL53L1X::FIRMWARE__SYSTEM_STATUS);
    Serial.printf("[rear] VL53L1X init failed (id=0x%04X fs=0x%02X status=%u, "
                  "check 3V3/GND/SDA10/SCL11/XSHUT12)\n",
                  id, fs, rear_sensor.last_status);
    present_ = false;
    return;
  }
  rear_sensor.setDistanceMode(VL53L1X::Medium);
  rear_sensor.setMeasurementTimingBudget(20000);
  rear_sensor.startContinuous(kRearPollMs);
  present_ = true;
  rear_mm_ = -1;
  Serial.println("[rear] VL53L1X ready (SDA=10 SCL=11)");
}

void S3RearToF::poll(uint32_t now_ms) {
  if (!present_ || now_ms - last_poll_ms_ < kRearPollMs) return;
  last_poll_ms_ = now_ms;
  // 非阻塞：等中断就绪再读，避免传感器异常时卡住 loop（WiFi/OTA 也在该任务）
  if (rear_sensor.dataReady()) {
    uint16_t d = rear_sensor.readRangeContinuousMillimeters(false);
    VL53L1X::RangeStatus st = rear_sensor.ranging_data.range_status;
    bool status_ok = st == VL53L1X::RangeValid ||
                     st == VL53L1X::RangeValidMinRangeClipped ||
                     st == VL53L1X::RangeValidNoWrapCheckFail;
    bool bad = rear_sensor.last_status != 0 || !status_ok ||
               d == 0 || d >= kRearOutOfRange;
    if (!bad) {
      rear_mm_ = d < 30 ? 30 : static_cast<int>(d);
      last_ok_ms_ = now_ms;
    }
  }
  if (rear_mm_ > 0 && now_ms - last_ok_ms_ > 500) rear_mm_ = -1;
}


}  // namespace s3hal
}  // namespace rc