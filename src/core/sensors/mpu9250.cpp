#include "core/sensors/mpu9250.h"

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

bool Mpu9250::begin() {
  uint8_t who = 0;
  if (!bus_.readRegs(addr_, 0x75, &who, 1) || who != 0x71) return false;
  bus_.writeReg(addr_, 0x6B, 0x00);  // wake
  bus_.writeReg(addr_, 0x1A, 0x03);  // DLPF 41Hz
  bus_.writeReg(addr_, 0x1B, 0x00);  // gyro ±250dps
  bus_.writeReg(addr_, 0x1C, 0x00);  // accel ±2g
  bus_.writeReg(addr_, 0x37, 0x02);  // bypass → AK8963 可见

  uint8_t asa[3] = {128, 128, 128};
  if (bus_.writeReg(0x0C, 0x0A, 0x0F) && bus_.readRegs(0x0C, 0x10, asa, 3)) {
    for (int i = 0; i < 3; i++) asa_[i] = (asa[i] - 128) / 256.0f + 1.0f;
  }
  mag_ok_ = bus_.writeReg(0x0C, 0x0A, 0x16);  // 16bit, 100Hz continuous
  return true;
}

bool Mpu9250::read(ImuSample& out) {
  uint8_t b[14];
  if (!bus_.readRegs(addr_, 0x3B, b, 14)) return false;
  out.ax = be16(b) / 16384.0f;
  out.ay = be16(b + 2) / 16384.0f;
  out.az = be16(b + 4) / 16384.0f;
  out.gyro_z_rps = be16(b + 12) / 131.0f * static_cast<float>(M_PI) / 180.0f;
  out.time_ms = clock_.millis();
  return true;
}

bool Mpu9250::read(MagSample& out) {
  if (!mag_ok_) return false;
  uint8_t st1 = 0;
  if (!bus_.readRegs(0x0C, 0x02, &st1, 1) || !(st1 & 0x01)) return false;
  uint8_t b[7];
  if (!bus_.readRegs(0x0C, 0x03, b, 7)) return false;
  if (b[6] & 0x08) return false;  // HOFL 溢出
  float x = le16(b) * 0.0015f * asa_[0];
  float y = le16(b + 2) * 0.0015f * asa_[1];
  float z = le16(b + 4) * 0.0015f * asa_[2];
  out.mx = -y;  // die 旋转映射到体轴
  out.my = x;
  out.mz = -z;
  out.time_ms = clock_.millis();
  return true;
}

}  // namespace rc