#pragma once
#include "core/actuator/aux_controller.h"
#include "core/actuator/buzzer.h"
#include "core/control/straight_assist.h"
#include "core/param/params.h"
#include "core/safety/battery_guard.h"
#include "core/safety/mode_manager.h"
#include "core/safety/obstacle_guard.h"
#include "core/safety/trip_guard.h"
#include "hal/interfaces.h"

namespace rc {

// 100Hz 控制入口：采集 → 模式仲裁 → 解算 → PWM 输出。
// M2 起 nav_task 通过 setInternalThrottle/setInternalSteer 注入自主指令。
class VehicleApp {
 public:
  struct Deps {
    IClock* clock;
    IPwmOut* pwm;
    IRcIn* rc;
    IGps* gps;
  };

  VehicleApp(const Deps& deps, ParamStore& params)
      : deps_(deps), params_(params), modes_(params.get()), assist_(params.get()),
        guard_(params.get()), aux_(params.get()), batt_(params.get()),
        trip_(params.get()) {}

  void controlTick();

  // 直线辅助输入（由装配层每控制周期注入；无航向源时辅助自动不生效）
  void setHeadingState(bool valid, double heading, float yaw_rate) {
    heading_valid_ = valid;
    heading_ = heading;
    yaw_rate_ = yaw_rate;
  }
  void setRange(const RangeReading& r) { range_ = r; }
  // 装配层 10Hz 注入电池 pack 电压（HAL 已乘分压比）
  void setBattery(float volts, bool valid) { batt_.set(volts, valid); }
  BatteryGuard::State batteryState() const { return batt_.state(); }
  float batteryVolts() const { return batt_.volts(); }
  BuzzerController& buzzer() { return buzz_; }

  // 行程安全输入：IMU 样本（翻车）+ 相对 home 的本地位置（围栏）
  void onImu(const ImuSample& s) { imu_ = s; }
  void setLocalPos(float x, float y, bool valid) {
    pos_x_ = x;
    pos_y_ = y;
    pos_valid_ = valid;
  }
  bool fenceActive() const { return trip_.fence(); }
  bool stallActive() const { return trip_.stall(); }
  bool rollActive() const { return trip_.roll(); }
  float homeDist() const { return trip_.homeDist(); }
  float tiltDeg() const { return trip_.tiltDeg(); }

  void requestMode(Mode m) { modes_.requestMode(m); }
  Mode mode() const { return modes_.mode(); }
  Mode requestedMode() const { return modes_.requested(); }

  void setInternalThrottle(float t) { internal_throttle_ = t; }
  void setInternalSteer(float s) { internal_steer_ = s; }
  // 一键玩法：开环通道，跳过 GPS 门槛、油门直接映射全行程（装配层按 nav.trickActive 注入）
  void setTrickMode(bool on) { trick_mode_ = on; }

  const GpsFix& gpsFix() const { return gps_; }
  bool gpsFresh() const;
  PwmCommand lastOutput() const { return out_; }
  const RcFrame& rcFrame() const { return rc_; }
  AuxController& aux() { return aux_; }

 private:
  uint16_t clampEsc(int us) const;
  uint16_t clampSteer(int us) const;
  uint16_t trickEscUs(float throttle) const;

  Deps deps_;
  ParamStore& params_;
  ModeManager modes_;
  StraightAssist assist_;
  ObstacleGuard guard_;
  AuxController aux_;
  BatteryGuard batt_;
  TripGuard trip_;
  BuzzerController buzz_;
  Mode prev_mode_ = Mode::FAILSAFE;
  bool prev_fence_ = false, prev_stall_ = false, prev_roll_ = false;
  RangeReading range_;
  ImuSample imu_;
  float pos_x_ = 0, pos_y_ = 0;
  bool pos_valid_ = false;
  bool heading_valid_ = false;
  double heading_ = 0;
  float yaw_rate_ = 0;
  RcFrame rc_;
  GpsFix gps_;
  PwmCommand out_;
  float internal_throttle_ = 0.0f;
  float internal_steer_ = 0.0f;
  bool trick_mode_ = false;
};

}  // namespace rc