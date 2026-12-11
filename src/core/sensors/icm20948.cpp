#include "core/sensors/icm20948.h"

#include <cmath>

namespace rc {
namespace {
int16_t be16(const uint8_t* p) {
  return static_cast<int16_t>((p[0] << 8) | p[1]);
}
int16_t le16(const uint8_t* p) {
  return static_cast<int16_t>((p[1] << 8) | p[0]);
}
}  // namespace

bool Icm20948::begin() {
  uint8_t who = 0;
  bank(0);
  if (!bus_.readRegs(addr_, 0x00, &who, 1) || who != 0xEA) return false;
  // 不做软件复位：复位后芯片会进入唤醒写不生效的状态；上电默认 0x41(SLEEP)，直接唤醒
  uint32_t t0 = clock_.millis();
  // 唤醒：清 SLEEP 位。总线 marginal 时单次写可能不生效，且读可能误返回 0，
  // 需连续两次回读确认 SLEEP 清除，最多重试 40 次
  int awake = 0;
  for (int i = 0; i < 40 && awake < 2; i++) {
    bus_.writeReg(addr_, 0x06, 0x01);
    t0 = clock_.millis();
    while (clock_.millis() - t0 < 10) {
    }
    uint8_t pm = 0xFF;
    if (bus_.readRegs(addr_, 0x06, &pm, 1) && !(pm & 0x40))
      awake++;
    else
      awake = 0;
  }
  awake_ = awake >= 2;
  for (int i = 0; i < 10; i++) {
    bus_.writeReg(addr_, 0x07, 0x00);  // all axes on
    t0 = clock_.millis();
    while (clock_.millis() - t0 < 3) {
    }
    uint8_t p2 = 0xFF;
    if (bus_.readRegs(addr_, 0x07, &p2, 1) && p2 == 0x00) break;
  }

  bank(2);
  bus_.writeReg(addr_, 0x01, 0x00);  // gyro ±250dps
  bus_.writeReg(addr_, 0x14, 0x00);  // accel ±2g

  bank(0);
  bus_.writeReg(addr_, 0x03, 0x20);  // USER_CTRL: I2C_MST_EN（读内部 AK09916 磁力计）
  bank(3);
  bus_.writeReg(addr_, 0x01, 0x07);  // I2C_MST_CTRL: 主机时钟 ~267kHz
  // AK09916 CNTL2(0x31)=0x08（100Hz 连续）via SLV0 写
  bus_.writeReg(addr_, 0x03, 0x0C);
  bus_.writeReg(addr_, 0x04, 0x31);
  bus_.writeReg(addr_, 0x06, 0x08);
  bus_.writeReg(addr_, 0x05, 0x81);
  t0 = clock_.millis();
  while (clock_.millis() - t0 < 10) {
  }
  // SLV0 读: ST1+6data+TMPS+ST2 = 9 bytes from 0x10（必须含 ST2 完成一次测量）
  bus_.writeReg(addr_, 0x03, 0x8C);
  bus_.writeReg(addr_, 0x04, 0x10);
  mag_ok_ = bus_.writeReg(addr_, 0x05, 0x89);
  bank(0);
  return true;
}

bool Icm20948::read(ImuSample& out) {
  uint8_t b[14];
  if (!bus_.readRegs(addr_, 0x2D, b, 14)) return false;
  out.ax = be16(b) / 16384.0f;
  out.ay = be16(b + 2) / 16384.0f;
  out.az = be16(b + 4) / 16384.0f;
  out.gyro_z_rps = be16(b + 6) / 131.0f * static_cast<float>(M_PI) / 180.0f;
  out.time_ms = clock_.millis();
  return true;
}

bool Icm20948::ensureAwake() {
  if (awake_) return true;
  // 用加速度 az 非零作为"真正醒了"的判据，避免总线误读 PWR1=0 造成假阳性
  for (int i = 0; i < 4; i++) {
    bus_.writeReg(addr_, 0x06, 0x01);
    uint32_t t0 = clock_.millis();
    while (clock_.millis() - t0 < 8) {
    }
    uint8_t b[6];
    if (bus_.readRegs(addr_, 0x2D, b, 6) && be16(b + 4) != 0) {
      awake_ = true;
      return true;
    }
  }
  return false;
}

bool Icm20948::read(MagSample& out) {
  if (!mag_ok_) return false;
  uint8_t b[9];
  if (!bus_.readRegs(addr_, 0x3B, b, 9)) return false;  // EXT_SLV_SENS_DATA_00..08
  if (!(b[0] & 0x01) || (b[8] & 0x08)) return false;     // ST1.DRDY / ST2.HOFL
  out.mx = le16(b + 1) * 0.0015f;
  out.my = le16(b + 3) * 0.0015f;
  out.mz = le16(b + 5) * 0.0015f;
  out.time_ms = clock_.millis();
  return true;
}

}  // namespace rc