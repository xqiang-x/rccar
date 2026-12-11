#include "app/vehicle_app.h"

#include "core/control/speed_mapper.h"

namespace rc {

bool VehicleApp::gpsFresh() const {
  uint32_t now = deps_.clock->millis();
  int32_t age = static_cast<int32_t>(now - gps_.time_ms);
  return gps_.time_ms != 0 && age <= params_.get().failsafe_gps_timeout_ms;
}

uint16_t VehicleApp::clampEsc(int us) const {
  const Params& p = params_.get();
  if (us < p.pwm_esc_min) us = p.pwm_esc_min;
  if (us > p.pwm_esc_max) us = p.pwm_esc_max;
  return static_cast<uint16_t>(us);
}

uint16_t VehicleApp::clampSteer(int us) const {
  const Params& p = params_.get();
  if (us < p.pwm_steer_min) us = p.pwm_steer_min;
  if (us > p.pwm_steer_max) us = p.pwm_steer_max;
  return static_cast<uint16_t>(us);
}

// 玩法油门：直接映射到电调全行程（含倒车），不走 GPS 限速区
uint16_t VehicleApp::trickEscUs(float throttle) const {
  const Params& p = params_.get();
  if (throttle > 1.0f) throttle = 1.0f;
  if (throttle < -1.0f) throttle = -1.0f;
  int raw = throttle >= 0
                ? p.pwm_esc_mid + static_cast<int>(throttle * (p.pwm_esc_max - p.pwm_esc_mid))
                : p.pwm_esc_mid + static_cast<int>(throttle * (p.pwm_esc_mid - p.pwm_esc_min));
  return clampEsc(raw);
}

void VehicleApp::controlTick() {
  const Params& p = params_.get();
  rc_ = deps_.rc->read();
  uint32_t now = deps_.clock->millis();
  deps_.gps->poll(gps_);
  Mode m = modes_.update(now, rc_);
  if (m == Mode::FAILSAFE && prev_mode_ != Mode::FAILSAFE) {
    buzz_.event(BuzzerController::Beep::DOUBLE);
  }
  prev_mode_ = m;
  using BS = BatteryGuard::State;
  buzz_.setAlarm(batt_.state() == BS::CRIT_VOLT ? BuzzerController::Beep::CRIT_BATT
                 : batt_.state() == BS::LOW_VOLT ? BuzzerController::Beep::LOW_BATT
                                            : BuzzerController::Beep::NONE);

  PwmCommand cmd;
  switch (m) {
    case Mode::FAILSAFE:
      cmd.esc_us = p.pwm_esc_mid;
      cmd.steer_us = p.pwm_steer_mid;
      break;
    case Mode::MANUAL:
      cmd.esc_us = clampEsc(rc_.throttle_us);
      cmd.steer_us = assist_.update(now, clampSteer(rc_.steer_us), heading_,
                                    yaw_rate_, gps_.speed_mps, heading_valid_);
      if (guard_.manualBrake(range_, cmd.esc_us, gps_.speed_mps))
        cmd.esc_us = p.pwm_esc_mid;
      break;
    case Mode::AUTO:
    case Mode::RTH:
      if (trick_mode_) {
        // 玩法开环：不要求 GPS，油门直映射全行程，避障/电池限幅仍叠加
        cmd.esc_us = trickEscUs(internal_throttle_ *
                                guard_.cap(range_.front_mm, gps_.speed_mps) *
                                batt_.throttleCap());
        cmd.steer_us = clampSteer(
            p.pwm_steer_mid +
            static_cast<int>(internal_steer_ * (p.pwm_steer_max - p.pwm_steer_mid)));
      } else if (!gpsFresh()) {
        // GPS 丢失超时：停车（丢失但未超时走无 GPS 限速区间）
        cmd.esc_us = p.pwm_esc_mid;
      } else {
        cmd.esc_us = SpeedMapper::toEscUs(
            internal_throttle_ * guard_.cap(range_.front_mm, gps_.speed_mps) *
                batt_.throttleCap(),
            gps_.valid, p);
        cmd.steer_us = clampSteer(
            p.pwm_steer_mid +
            static_cast<int>(internal_steer_ * (p.pwm_steer_max - p.pwm_steer_mid)));
      }
      break;
  }
  // 电池临界：全模式断油门（保电池优先于遥控）
  if (batt_.state() == BatteryGuard::State::CRIT_VOLT) cmd.esc_us = p.pwm_esc_mid;

  // 行程安全：围栏/堵转/翻车（输入为电池切断后的油门意图）
  TripGuard::Input ti;
  ti.now_ms = now;
  ti.mode = m;
  ti.gps_valid = gps_.valid && gpsFresh();
  ti.speed_mps = gps_.speed_mps;
  ti.esc_us = cmd.esc_us;
  ti.pos_x = pos_x_;
  ti.pos_y = pos_y_;
  ti.pos_valid = pos_valid_;
  ti.ax = imu_.ax;
  ti.ay = imu_.ay;
  ti.az = imu_.az;
  ti.imu_ms = imu_.time_ms;
  ti.trick = trick_mode_;
  trip_.update(ti);
  if (trip_.fence() && !prev_fence_) buzz_.event(BuzzerController::Beep::DOUBLE);
  if (trip_.stall() && !prev_stall_) buzz_.event(BuzzerController::Beep::TRIPLE);
  if (trip_.roll() && !prev_roll_) buzz_.event(BuzzerController::Beep::TRIPLE);
  prev_fence_ = trip_.fence();
  prev_stall_ = trip_.stall();
  prev_roll_ = trip_.roll();
  if (trip_.cut()) cmd.esc_us = p.pwm_esc_mid;

  AuxController::Output ax =
      aux_.update(now, cmd.esc_us, gps_.speed_mps, cmd.steer_us, m == Mode::FAILSAFE);
  cmd.pan_us = ax.pan_us;
  cmd.tilt_us = ax.tilt_us;
  cmd.light_front = ax.front;
  cmd.light_rear = ax.rear;
  cmd.turn_left = ax.turn_left;
  cmd.turn_right = ax.turn_right;
  cmd.buzzer = buzz_.update(now);
  out_ = cmd;
  deps_.pwm->write(cmd);
}

}  // namespace rc