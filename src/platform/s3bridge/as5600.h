#pragma once
#include <cstdint>

namespace rc {
namespace s3hal {

// AS5600 只读驱动：0x0B 状态 + 0x0C/0x0D 原始角（12 位）。
// 不写 OTP；I2C 失败只计数，不阻塞控制任务（由传感器任务调用）。
class As5600 {
 public:
  bool begin();
  bool read(uint16_t& raw, uint8_t& status);
  uint32_t errors() const { return errors_; }
  bool present() const { return present_; }

 private:
  void recover();

  bool present_ = false;
  uint32_t errors_ = 0;
  uint32_t consecutive_ = 0;
};

}  // namespace s3hal
}  // namespace rc