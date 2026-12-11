#pragma once
#include <Arduino.h>

#include "core/param/params.h"
#include "core/sensor/sensor_snapshot.h"
#include "platform/s3bridge/as5600.h"
#include "platform/s3bridge/sgpm61.h"

namespace rc {
namespace s3hal {

// 传感器任务：core0 低优先级，5ms 周期，只做 AS5600 I2C 和 SGPM61 UART。
// 100Hz 控制任务只通过 snapshot() 读取，绝不接触总线/flash。
class SensorHub {
 public:
  using ImuProbeResult = Sgpm61::ProbeResult;

  explicit SensorHub(const Params& p) : p_(p) {}

  void begin();
  void startTask();

  SensorSnapshot snapshot() {
    SensorSnapshot s;
    portENTER_CRITICAL(&mux_);
    s = snap_;
    portEXIT_CRITICAL(&mux_);
    return s;
  }

  int probeImu(ImuProbeResult out[4]);
  String imuCaptureHex();
  bool imuProtocolKnown();
  bool startImuCal();
  void cancelImuCal() {}
  uint8_t imuCalState();

 private:
  static void taskEntry(void* arg);
  void taskLoop();
  void updateOnce();

  const Params& p_;
  As5600 as_;
  Sgpm61 imu_;
  SensorSnapshot snap_;
  portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
  volatile bool paused_ = false;
};

}  // namespace s3hal
}  // namespace rc