#pragma once
#include "hal/interfaces.h"

namespace rc {

// MPU9250：陀螺+加计(@0x68) + AK8963 磁力计(@0x0C，bypass 模式)
// 体轴约定：mx=车体右, my=车体前；AK8963 die 旋转 90° → mx=-rawY, my=rawX
// （装车后以旋转试验校验，必要时用 mag_swap_xy/mag_neg_* 参数修正）
class Mpu9250 : public IImu, public IMag {
 public:
  Mpu9250(II2cBus& bus, IClock& clock, uint8_t addr = 0x68)
      : bus_(bus), clock_(clock), addr_(addr) {}
  bool begin();
  bool read(ImuSample& out) override;
  bool read(MagSample& out) override;

 private:
  II2cBus& bus_;
  IClock& clock_;
  uint8_t addr_;
  float asa_[3] = {1, 1, 1};
  bool mag_ok_ = false;
};

}  // namespace rc