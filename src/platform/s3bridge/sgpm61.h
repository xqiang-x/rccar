#pragma once
#include <Arduino.h>
#include <cstdint>

namespace rc {
namespace s3hal {

// SGPM61 UART 传输/协议发现。具体帧格式尚未确认，因此只做原始字节捕获与波特率探测；
// 确认协议后在这个类里补解析器，imu_proto 变为非 0。绝不按 JY60/WitMotion 猜测。
class Sgpm61 {
 public:
  struct ProbeResult {
    uint32_t baud = 0;
    uint32_t bytes = 0;
    uint8_t first[8] = {};
    uint8_t first_len = 0;
  };

  void begin(uint32_t baud = 115200);
  void poll(uint32_t now_ms);
  int probe(ProbeResult out[4]);
  String captureHex() const;

  bool protocolKnown() const { return proto_ != 0; }
  uint8_t protocol() const { return proto_; }
  bool valid() const { return valid_; }
  uint32_t rxBytes() const { return rx_bytes_; }
  uint32_t errors() const { return errors_; }
  float yaw() const { return yaw_; }
  float yawRate() const { return yaw_rate_; }
  float roll() const { return roll_; }
  float pitch() const { return pitch_; }

 private:
  void restart(uint32_t baud);
  void pushByte(uint8_t b);
  static constexpr int kCap = 128;

  uint32_t baud_ = 115200;
  uint8_t cap_[kCap] = {};
  int cap_len_ = 0;
  int cap_head_ = 0;
  uint32_t rx_bytes_ = 0;
  uint32_t errors_ = 0;
  uint8_t proto_ = 0;
  bool valid_ = false;
  float yaw_ = 0, yaw_rate_ = 0, roll_ = 0, pitch_ = 0;
};

}  // namespace s3hal
}  // namespace rc