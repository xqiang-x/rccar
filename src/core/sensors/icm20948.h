#pragma once
#include "hal/interfaces.h"

namespace rc {

// ICM20948：陀螺+加计 + AK09916 磁力计（经芯片内部 I2C master 读取）
// 磁力计轴默认与体轴同向；装车旋转试验校验，必要时 mag_* 参数修正
class Icm20948 : public IImu, public IMag {
 public:
  Icm20948(II2cBus& bus, IClock& clock, uint8_t addr = 0x68)
      : bus_(bus), clock_(clock), addr_(addr) {}
  bool begin();
  bool read(ImuSample& out) override;
  bool read(MagSample& out) override;
  // 后台保活：芯片若仍在睡眠则重试唤醒，成功唤醒一次后永久保持清醒
  bool ensureAwake();

 private:
  void bank(uint8_t b) { bus_.writeReg(addr_, 0x7F, b << 4); }
  II2cBus& bus_;
  IClock& clock_;
  uint8_t addr_;
  bool mag_ok_ = false;
  bool awake_ = false;
};

}  // namespace rc