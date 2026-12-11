#pragma once
#include <Arduino.h>
#include <Preferences.h>

#include "core/param/params.h"
#include "hal/interfaces.h"

namespace rc {
namespace s3hal {

// ESP32-S3 桥接引脚（沿用现车 S3 接线；ESC/转向舵机改由 PX4 驱动，不在此输出）
constexpr int PIN_RC_THR = 4, PIN_RC_STR = 5;      // 物理接收机 PWM 入
constexpr int PIN_MAV_TX = 18, PIN_MAV_RX = 15;    // UART1 → PX4 USART2（MAVLink 57600）
constexpr int PIN_GIMBAL_PAN = 38, PIN_GIMBAL_TILT = 39;
constexpr int PIN_LIGHT_F = 40, PIN_LIGHT_R = 41;
constexpr int PIN_TURN_L = 42, PIN_TURN_R = 47;
constexpr int PIN_BUZZER = 21;
constexpr int PIN_TOF_RX = 6, PIN_TOF_TX = 7;  // ToF400F(VL53L1X) Modbus RTU 115200
constexpr int PIN_TOF_R_SDA = 10, PIN_TOF_R_SCL = 11, PIN_TOF_R_SHUT = 12;  // 后向 VL53L1X I2C
constexpr int PIN_STEER_SDA = 8, PIN_STEER_SCL = 9;  // AS5600，独立 Wire1
constexpr int PIN_IMU_RX = 16, PIN_IMU_TX = 17;      // SGPM61，UART0 重映射

class S3Clock : public IClock {
 public:
  uint32_t millis() override { return ::millis(); }
};

class S3Storage : public IStorage {
 public:
  bool load(const char* key, void* buf, size_t len) override {
    prefs_.begin("rccar", true);
    size_t n = prefs_.getBytes(key, buf, len);
    prefs_.end();
    return n == len;
  }
  bool save(const char* key, const void* buf, size_t len) override {
    prefs_.begin("rccar", false);
    size_t n = prefs_.putBytes(key, buf, len);
    prefs_.end();
    return n == len;
  }

 private:
  Preferences prefs_;
};

// 云台 LEDC 50Hz + 车灯/转向/蜂鸣 GPIO
class S3PwmOut : public IPwmOut {
 public:
  explicit S3PwmOut(const Params& p) : p_(p) {}
  void begin() {
    ledcAttach(PIN_GIMBAL_PAN, 50, 14);
    ledcAttach(PIN_GIMBAL_TILT, 50, 14);
    pinMode(PIN_LIGHT_F, OUTPUT);
    pinMode(PIN_LIGHT_R, OUTPUT);
    pinMode(PIN_TURN_L, OUTPUT);
    pinMode(PIN_TURN_R, OUTPUT);
    pinMode(PIN_BUZZER, OUTPUT);
    safe();
  }
  void write(const PwmCommand& cmd) override {
    ledcWrite(PIN_GIMBAL_PAN, duty(cmd.pan_us));
    ledcWrite(PIN_GIMBAL_TILT, duty(cmd.tilt_us));
    digitalWrite(PIN_LIGHT_F, cmd.light_front ? HIGH : LOW);
    digitalWrite(PIN_LIGHT_R, cmd.light_rear ? HIGH : LOW);
    digitalWrite(PIN_TURN_L, cmd.turn_left ? HIGH : LOW);
    digitalWrite(PIN_TURN_R, cmd.turn_right ? HIGH : LOW);
    digitalWrite(PIN_BUZZER, cmd.buzzer ? HIGH : LOW);
  }
  void safe() {
    ledcWrite(PIN_GIMBAL_PAN, duty(p_.gimbal_pan_mid));
    ledcWrite(PIN_GIMBAL_TILT, duty(p_.gimbal_tilt_mid));
    digitalWrite(PIN_LIGHT_F, LOW);
    digitalWrite(PIN_LIGHT_R, LOW);
    digitalWrite(PIN_TURN_L, LOW);
    digitalWrite(PIN_TURN_R, LOW);
    digitalWrite(PIN_BUZZER, LOW);
  }

 private:
  static uint32_t duty(uint16_t us) {
    return static_cast<uint32_t>(us) * 16383 / 20000;
  }
  const Params& p_;
};

// GPIO 双边沿中断测遥控脉宽（800–2200µs，100ms 无更新判无效）
class S3RcIn : public IRcIn {
 public:
  void begin();
  RcFrame read() override;

 private:
  static void isrThr();
  static void isrStr();
  static volatile uint32_t rise_thr_, rise_str_, upd_thr_, upd_str_;
  static volatile uint16_t w_thr_, w_str_;
};

// PPM 单线解码（GPIO4）：下降沿间隔=通道脉宽，间隔≥3ms 判帧同步头。
// thr_ch/str_ch 为 1 起的通道号；连续两帧一致才采纳（滤除串位/毛刺），100ms 无有效帧判无效。
class S3PpmIn : public IRcIn {
 public:
  S3PpmIn(int thr_ch, int str_ch) : thr_ch_(thr_ch), str_ch_(str_ch) {}
  void setChannels(int thr_ch, int str_ch) { thr_ch_ = thr_ch; str_ch_ = str_ch; }
  void begin();
  RcFrame read() override;
  static const volatile uint16_t* channels() { return pub_; }

 private:
  static void isr();
  static volatile uint32_t fall_us_, ok_ms_;
  static volatile uint16_t ch_[8], pub_[8], hist_[3][8];
  static volatile uint8_t idx_, hidx_;
  int thr_ch_, str_ch_;
};

// ToF400F 避障测距（UART2）：Modbus RTU 主动上报 01 03 02 HI LO CRC16(LE)，单位 mm，~10Hz
class S3ToF {
 public:
  void begin();
  void poll(uint32_t now_ms);
  int frontMm() const { return front_mm_; }  // -1 = 无效/超时
  uint32_t rxBytes() const { return rx_bytes_; }

 private:
  HardwareSerial uart_{2};
  uint8_t buf_[16];
  uint8_t len_ = 0;
  int front_mm_ = -1;
  uint32_t last_ok_ms_ = 0;
  uint32_t rx_bytes_ = 0;
};

// 后向 VL53L1X（I2C GPIO10/11，XSHUT GPIO12 释放）：50ms 连续测量，仅 loop 任务轮询
class S3RearToF {
 public:
  void begin();
  void poll(uint32_t now_ms);
  int rearMm() const { return rear_mm_; }  // -1 = 无效/未接/超时
  bool present() const { return present_; }

 private:
  int rear_mm_ = -1;
  bool present_ = false;
  uint32_t last_poll_ms_ = 0;
  uint32_t last_ok_ms_ = 0;
};

}  // namespace s3hal
}  // namespace rc