#pragma once
#include <cstddef>
#include <string>

#include "hal/types.h"

namespace rc {

// core 层只依赖这些接口；platform/esp32 与 platform/sim 各自实现。
// 新增传感器 = 新增一个接口 + 在 app 装配，core 不感知具体硬件。

class IClock {
 public:
  virtual ~IClock() = default;
  virtual uint32_t millis() = 0;
};

class IPwmOut {
 public:
  virtual ~IPwmOut() = default;
  virtual void write(const PwmCommand& cmd) = 0;
};

class IRcIn {
 public:
  virtual ~IRcIn() = default;
  virtual RcFrame read() = 0;
};

class IGps {
 public:
  virtual ~IGps() = default;
  // 返回最近一次 fix（不阻塞）；bool 表示 fix 是否有效
  virtual bool poll(GpsFix& out) = 0;
};

class IImu {
 public:
  virtual ~IImu() = default;
  virtual bool read(ImuSample& out) = 0;
};

class IMag {
 public:
  virtual ~IMag() = default;
  virtual bool read(MagSample& out) = 0;
};

class IRange {
 public:
  virtual ~IRange() = default;
  virtual bool read(RangeReading& out) = 0;
};

class IScanSensor {
 public:
  virtual ~IScanSensor() = default;
  virtual bool read(Scan& out) = 0;
};

class IStorage {
 public:
  virtual ~IStorage() = default;
  virtual bool load(const char* key, void* buf, size_t len) = 0;
  virtual bool save(const char* key, const void* buf, size_t len) = 0;
};

// 通信链路（WebSocket 文本消息）：send 广播给所有客户端，receive 非阻塞取一条
class ILink {
 public:
  virtual ~ILink() = default;
  virtual void send(const std::string& text) = 0;
  // 低优先级（可丢弃）消息：网络拥塞时实现方可优先丢弃，默认等同 send
  virtual void sendLowPriority(const std::string& text) { send(text); }
  // 当前是否有在线客户端（无客户端时可跳过遥测构造），默认 true
  virtual bool hasClients() { return true; }
  virtual bool receive(std::string& out) = 0;
};

// I2C 总线抽象：芯片驱动写一次，ESP32(Wire)/Linux(/dev/i2c) 共用
class II2cBus {
 public:
  virtual ~II2cBus() = default;
  virtual bool writeReg(uint8_t addr, uint8_t reg, uint8_t val) = 0;
  virtual bool readRegs(uint8_t addr, uint8_t reg, uint8_t* buf, size_t n) = 0;
};

}  // namespace rc