#pragma once
#include <Arduino.h>
#include <Preferences.h>

#include "driver/i2c_master.h"

#include "core/nav/nmea.h"
#include "core/param/params.h"
#include "hal/interfaces.h"

namespace rc {
namespace esp32hal {

// 引脚分配见 docs/方案.md §2
constexpr int PIN_ESC = 6, PIN_STEER = 7;
constexpr int PIN_RC_THR = 4, PIN_RC_STR = 5;
constexpr int PIN_GPS_RX = 18, PIN_GPS_TX = 17;
constexpr int PIN_I2C0_SDA = 8, PIN_I2C0_SCL = 9;
constexpr int PIN_GIMBAL_PAN = 38, PIN_GIMBAL_TILT = 39;
constexpr int PIN_LIGHT_F = 40, PIN_LIGHT_R = 41;
constexpr int PIN_TURN_L = 42, PIN_TURN_R = 47;
constexpr int PIN_BUZZER = 21;
constexpr int PIN_BATT_ADC = 1;  // ADC1_CH0，分压后接电池

class Esp32Clock : public IClock {
 public:
  uint32_t millis() override { return ::millis(); }
};

class Esp32Storage : public IStorage {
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

// LEDC 硬件 PWM 50Hz：进程/看门狗异常时写中位
class Esp32PwmOut : public IPwmOut {
 public:
  explicit Esp32PwmOut(const Params& p) : p_(p) {}
  void begin() {
    ledcAttach(PIN_ESC, 50, 14);
    ledcAttach(PIN_STEER, 50, 14);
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
    ledcWrite(PIN_ESC, duty(cmd.esc_us));
    ledcWrite(PIN_STEER, duty(cmd.steer_us));
    ledcWrite(PIN_GIMBAL_PAN, duty(cmd.pan_us));
    ledcWrite(PIN_GIMBAL_TILT, duty(cmd.tilt_us));
    digitalWrite(PIN_LIGHT_F, cmd.light_front ? HIGH : LOW);
    digitalWrite(PIN_LIGHT_R, cmd.light_rear ? HIGH : LOW);
    digitalWrite(PIN_TURN_L, cmd.turn_left ? HIGH : LOW);
    digitalWrite(PIN_TURN_R, cmd.turn_right ? HIGH : LOW);
    digitalWrite(PIN_BUZZER, cmd.buzzer ? HIGH : LOW);
  }
  void safe() {
    ledcWrite(PIN_ESC, duty(p_.pwm_esc_mid));
    ledcWrite(PIN_STEER, duty(p_.pwm_steer_mid));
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

// 电池电压：ADC1_CH0 读引脚 mV × 分压比 = pack 电压（4 次均值）
class Esp32Battery {
 public:
  explicit Esp32Battery(const Params& p) : p_(p) {}
  bool read(float& pack_volts) {
    uint32_t mv = 0;
    for (int i = 0; i < 4; i++) mv += analogReadMilliVolts(PIN_BATT_ADC);
    pack_volts = mv * 0.00025f * p_.batt_divider;
    return true;
  }

 private:
  const Params& p_;
};

// GPIO 双边沿中断测遥控脉宽（50Hz 遥控，ISR 抖动 µs 级）
class Esp32RcIn : public IRcIn {
 public:
  void begin();
  RcFrame read() override;

 private:
  static void isrThr();
  static void isrStr();
  static volatile uint32_t rise_thr_, rise_str_, upd_thr_, upd_str_;
  static volatile uint16_t w_thr_, w_str_;
};

class Esp32Gps : public IGps {
 public:
  void begin() { Serial1.begin(9600, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX); }
  bool poll(GpsFix& out) override {
    while (Serial1.available()) {
      parser_.setClockMs(::millis());
      char c = static_cast<char>(Serial1.read());
      parser_.feed(&c, 1);
    }
    out = parser_.fix();
    return out.valid;
  }

 private:
  NmeaParser parser_;
};

class Esp32Imu : public IImu {  // MPU6050 @0x68
 public:
  explicit Esp32Imu(II2cBus& bus) : bus_(bus) {}
  bool begin();
  bool read(ImuSample& out) override;

 private:
  II2cBus& bus_;
};

class Esp32Mag : public IMag {  // QMC5883L @0x0D
 public:
  explicit Esp32Mag(II2cBus& bus) : bus_(bus) {}
  bool begin();
  bool read(MagSample& out) override;

 private:
  II2cBus& bus_;
};

// ESP-IDF 新版 I2C 主机驱动：legacy Wire 驱动在 NACK 后 FSM 卡死返回 INVALID_STATE，
// 新驱动对 NACK/时钟拉伸处理稳健，不会锁死总线
class Esp32WireBus : public II2cBus {
 public:
  void begin(int sda, int scl, uint32_t freq = 100000) {
    freq_ = freq;
    i2c_master_bus_config_t bc = {};
    bc.i2c_port = I2C_NUM_0;
    bc.sda_io_num = static_cast<gpio_num_t>(sda);
    bc.scl_io_num = static_cast<gpio_num_t>(scl);
    bc.clk_source = I2C_CLK_SRC_DEFAULT;
    bc.glitch_ignore_cnt = 7;
    bc.flags.enable_internal_pullup = 1;
    i2c_new_master_bus(&bc, &bus_);
  }
  bool writeReg(uint8_t addr, uint8_t reg, uint8_t val) override {
    i2c_master_dev_handle_t d = dev(addr);
    if (!d) return false;
    uint8_t b[2] = {reg, val};
    return i2c_master_transmit(d, b, 2, 20) == ESP_OK;
  }
  bool readRegs(uint8_t addr, uint8_t reg, uint8_t* buf, size_t n) override {
    i2c_master_dev_handle_t d = dev(addr);
    if (!d) return false;
    return i2c_master_transmit_receive(d, &reg, 1, buf, n, 20) == ESP_OK;
  }
  bool probe(uint8_t addr) {
    return bus_ && i2c_master_probe(bus_, addr, 20) == ESP_OK;
  }
  void recover() {
    if (bus_) i2c_master_bus_reset(bus_);
  }

 private:
  i2c_master_dev_handle_t dev(uint8_t addr) {
    for (int i = 0; i < n_; i++)
      if (cache_[i].addr == addr) return cache_[i].h;
    if (n_ >= 8 || !bus_) return nullptr;
    i2c_device_config_t dc = {};
    dc.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dc.device_address = addr;
    dc.scl_speed_hz = freq_;
    dc.scl_wait_us = 1000000;  // 容忍从机时钟拉伸，避免写事务超时 NACK
    i2c_master_dev_handle_t h = nullptr;
    if (i2c_master_bus_add_device(bus_, &dc, &h) != ESP_OK) return nullptr;
    cache_[n_].addr = addr;
    cache_[n_].h = h;
    n_++;
    return h;
  }
  struct Entry {
    uint8_t addr;
    i2c_master_dev_handle_t h;
  };
  Entry cache_[8];
  int n_ = 0;
  i2c_master_bus_handle_t bus_ = nullptr;
  uint32_t freq_ = 100000;
};

}  // namespace esp32hal
}  // namespace rc