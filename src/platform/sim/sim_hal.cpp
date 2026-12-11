#include "platform/sim/sim_hal.h"

#include <cmath>

namespace rc {
namespace sim {

void BicycleModel::step(const PwmCommand& cmd, float dt) {
  if (blocked) {
    speed = 0;
    yaw_rate = 0;
    return;
  }
  float thr;
  if (cmd.esc_us >= p_.pwm_esc_mid) {
    thr = static_cast<float>(cmd.esc_us - p_.pwm_esc_mid) /
          (p_.pwm_esc_max - p_.pwm_esc_mid);
  } else {
    thr = -static_cast<float>(p_.pwm_esc_mid - cmd.esc_us) /
          (p_.pwm_esc_mid - p_.pwm_esc_min);
  }
  float steer = static_cast<float>(static_cast<int>(cmd.steer_us) +
                                   steer_bias_us - p_.pwm_steer_mid) /
                (p_.pwm_steer_max - p_.pwm_steer_mid);

  constexpr float kAccel = 4.0f;  // m/s^2 满油门
  constexpr float kDrag = 0.5f;
  constexpr float kBrake = 3.0f;  // 电调中位=主动刹车
  speed += (thr * kAccel - kDrag * speed) * dt;
  int esc_dev = static_cast<int>(cmd.esc_us) - p_.pwm_esc_mid;
  if (esc_dev >= -5 && esc_dev <= 5 && std::fabs(speed) > 0.01f) {
    float dv = kBrake * dt;
    if (dv > std::fabs(speed)) dv = static_cast<float>(std::fabs(speed));
    speed -= (speed > 0 ? dv : -dv);
  }

  double steer_rad = steer * p_.max_steer_deg * M_PI / 180.0;
  double L = p_.wheelbase_mm / 1000.0;
  double yaw = speed / L * std::tan(steer_rad);
  heading += yaw * dt;
  x += speed * std::sin(heading) * dt;
  y += speed * std::cos(heading) * dt;
  yaw_rate = yaw;
}

void SimGps::tick() {
  uint32_t now = clock_.millis();
  if (!connected) return;
  if (!first_ && now - last_update_ < 100) return;  // 10Hz
  first_ = false;
  last_update_ = now;

  fix_.time_ms = now;
  fix_.valid = enabled;
  fix_.sats = enabled ? 12 : 0;
  if (!enabled) return;

  constexpr double kLat0 = 31.2304, kLon0 = 121.4737;
  std::normal_distribution<double> noise(0.0, noise_m);
  double nx = model_.x + noise(rng_);
  double ny = model_.y + noise(rng_);
  fix_.lat = kLat0 + ny / 111320.0;
  fix_.lon = kLon0 + nx / (111320.0 * std::cos(kLat0 * M_PI / 180.0));
  fix_.speed_mps = static_cast<float>(std::fabs(model_.speed));
  double h = std::fmod(model_.heading, 2 * M_PI);
  if (h < 0) h += 2 * M_PI;
  fix_.course_rad = static_cast<float>(h);
}

}  // namespace sim
}  // namespace rc