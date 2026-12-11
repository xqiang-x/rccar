#include "platform/s3bridge/sensor_hub.h"

namespace rc {
namespace s3hal {
namespace {
constexpr uint32_t kPeriodMs = 5;
constexpr uint8_t kStatusMd = 0x20;
constexpr uint8_t kStatusMl = 0x10;
constexpr uint8_t kStatusMh = 0x08;
}  // namespace

void SensorHub::begin() {
  as_.begin();
  imu_.begin(115200);
  SensorSnapshot s;
  s.as5600_err = as_.errors();
  s.imu_proto = imu_.protocol();
  s.imu_rx = imu_.rxBytes();
  s.imu_err = imu_.errors();
  s.imu_cal_state = imu_.protocolKnown() ? 0 : 3;
  portENTER_CRITICAL(&mux_);
  snap_ = s;
  portEXIT_CRITICAL(&mux_);
}

void SensorHub::startTask() {
  xTaskCreatePinnedToCore(taskEntry, "sensors", 4096, this, 2, nullptr, 0);
}

void SensorHub::taskEntry(void* arg) {
  static_cast<SensorHub*>(arg)->taskLoop();
}

void SensorHub::taskLoop() {
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(kPeriodMs));
    updateOnce();
  }
}

void SensorHub::updateOnce() {
  const uint32_t now = millis();
  const bool as_enabled = p_.as5600_enable && !paused_;
  const bool imu_enabled = p_.imu_enable && !paused_;

  bool as_ok = false;
  uint16_t raw = 0;
  uint8_t status = 0;
  if (as_enabled && as_.read(raw, status)) {
    as_ok = (status & kStatusMd) && !(status & (kStatusMl | kStatusMh));
  }
  if (imu_enabled) imu_.poll(now);

  SensorSnapshot s = snapshot();
  s.as5600_ok = as_ok;
  s.as5600_err = as_.errors();
  if (as_enabled && as_ok) {
    s.steer_raw = raw;
    s.as5600_status = status;
    s.as5600_ms = now;
  }
  s.imu_ok = imu_enabled && imu_.valid();
  s.imu_proto = imu_.protocol();
  s.imu_rx = imu_.rxBytes();
  s.imu_err = imu_.errors();
  if (s.imu_ok) {
    s.imu_ms = now;
    s.imu_yaw = imu_.yaw();
    s.imu_yaw_rate = imu_.yawRate();
    s.imu_roll = imu_.roll();
    s.imu_pitch = imu_.pitch();
  }
  s.imu_cal_state = imu_.protocolKnown() ? (s.imu_calibrated ? 2 : 0) : 3;

  portENTER_CRITICAL(&mux_);
  snap_ = s;
  portEXIT_CRITICAL(&mux_);
}

int SensorHub::probeImu(ImuProbeResult out[4]) {
  paused_ = true;
  delay(20);
  int n = imu_.probe(out);
  paused_ = false;
  SensorSnapshot s = snapshot();
  s.imu_proto = imu_.protocol();
  s.imu_rx = imu_.rxBytes();
  s.imu_err = imu_.errors();
  s.imu_cal_state = imu_.protocolKnown() ? (s.imu_calibrated ? 2 : 0) : 3;
  portENTER_CRITICAL(&mux_);
  snap_ = s;
  portEXIT_CRITICAL(&mux_);
  return n;
}

String SensorHub::imuCaptureHex() {
  paused_ = true;
  delay(20);
  String s = imu_.captureHex();
  paused_ = false;
  return s;
}

bool SensorHub::imuProtocolKnown() { return imu_.protocolKnown(); }

bool SensorHub::startImuCal() {
  if (!imu_.protocolKnown()) {
    portENTER_CRITICAL(&mux_);
    snap_.imu_cal_state = 3;
    portEXIT_CRITICAL(&mux_);
    return false;
  }
  return true;
}

uint8_t SensorHub::imuCalState() { return snapshot().imu_cal_state; }

}  // namespace s3hal
}  // namespace rc