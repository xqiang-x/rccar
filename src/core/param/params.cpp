#include "core/param/params.h"

#include <algorithm>
#include <cstring>

namespace rc {
namespace {

#define DEF_INT(name, lo, hi) \
  {#name, PType::INT, offsetof(Params, name), lo, hi}
#define DEF_FLOAT(name, lo, hi) \
  {#name, PType::FLOAT, offsetof(Params, name), lo, hi}

const ParamDef kDefs[] = {
    DEF_INT(wheelbase_mm, 50, 2000),
    DEF_INT(pwm_steer_mid, 1200, 1800),
    DEF_INT(pwm_steer_min, 500, 1500),
    DEF_INT(pwm_steer_max, 1500, 2500),
    DEF_INT(pwm_esc_mid, 1200, 1800),
    DEF_INT(pwm_esc_min, 500, 1500),
    DEF_INT(pwm_esc_max, 1500, 2500),
    DEF_INT(speed_nogps_pwm_min, 1000, 2000),
    DEF_INT(speed_nogps_pwm_max, 1000, 2000),
    DEF_INT(speed_gps_pwm_min, 1000, 2000),
    DEF_INT(speed_gps_pwm_max, 1000, 2000),
    DEF_FLOAT(steer_pid_kp, 0, 100),
    DEF_FLOAT(steer_pid_ki, 0, 100),
    DEF_FLOAT(steer_pid_kd, 0, 100),
    DEF_FLOAT(pursuit_lookahead_m, 0.2, 20),
    DEF_FLOAT(waypoint_radius_m, 0.2, 20),
    DEF_FLOAT(max_steer_deg, 5, 45),
    DEF_FLOAT(cruise_throttle, 0.05, 1),
    DEF_INT(tof_stop_mm, 50, 4000),
    DEF_INT(tof_slow_mm, 100, 4000),
    DEF_INT(tof_enable, 0, 1),
    DEF_INT(tof_manual_brake, 0, 1),
    DEF_FLOAT(brake_decel_mps2, 0.5, 10),
    DEF_FLOAT(react_delay_s, 0, 1),
    DEF_INT(rc_timeout_ms, 100, 2000),
    DEF_INT(rc_ppm_enable, 0, 1),
    DEF_INT(rc_ppm_thr_ch, 1, 8),
    DEF_INT(rc_ppm_str_ch, 1, 8),
    DEF_INT(failsafe_gps_timeout_ms, 500, 60000),
    DEF_INT(rth_mode, 0, 1),
    DEF_INT(assist_enable, 0, 1),
    DEF_INT(assist_deadband_us, 0, 200),
    DEF_FLOAT(assist_kp, 0, 3000),
    DEF_FLOAT(assist_ki, 0, 2000),
    DEF_FLOAT(assist_kd, 0, 500),
    DEF_INT(assist_max_trim_us, 0, 500),
    DEF_FLOAT(assist_min_speed, 0, 5),
    DEF_INT(avoid_enable, 0, 1),
    DEF_FLOAT(avoid_margin_m, 0.1, 2),
    DEF_FLOAT(avoid_slow_m, 0.5, 5),
    DEF_INT(imu_type, 0, 2),
    DEF_INT(mag_swap_xy, 0, 1),
    DEF_INT(mag_neg_x, 0, 1),
    DEF_INT(mag_neg_y, 0, 1),
    DEF_FLOAT(mag_off_x, -2, 2),
    DEF_FLOAT(mag_off_y, -2, 2),
    DEF_FLOAT(mag_scale_x, 0.2, 5),
    DEF_FLOAT(mag_scale_y, 0.2, 5),
    DEF_INT(gimbal_enable, 0, 1),
    DEF_INT(gimbal_pan_mid, 1200, 1800),
    DEF_INT(gimbal_pan_min, 500, 1500),
    DEF_INT(gimbal_pan_max, 1500, 2500),
    DEF_INT(gimbal_tilt_mid, 1200, 1800),
    DEF_INT(gimbal_tilt_min, 500, 1500),
    DEF_INT(gimbal_tilt_max, 1500, 2500),
    DEF_FLOAT(gimbal_slew_us_per_s, 0, 5000),
    DEF_INT(light_brake_enable, 0, 1),
    DEF_INT(turn_enable, 0, 1),
    DEF_INT(turn_threshold_us, 0, 500),
    DEF_INT(batt_enable, 0, 1),
    DEF_FLOAT(batt_divider, 1, 50),
    DEF_INT(batt_cells, 1, 8),
    DEF_FLOAT(batt_low_cell_v, 2.5, 4.5),
    DEF_FLOAT(batt_crit_cell_v, 2.0, 4.5),
    DEF_INT(fence_enable, 0, 1),
    DEF_FLOAT(fence_radius_m, 5, 1000),
    DEF_INT(stall_enable, 0, 1),
    DEF_FLOAT(stall_speed_mps, 0.05, 1),
    DEF_INT(stall_ms, 500, 15000),
    DEF_INT(stall_thr_us, 20, 300),
    DEF_INT(roll_enable, 0, 1),
    DEF_FLOAT(roll_angle_deg, 30, 85),
    DEF_FLOAT(follow_dist_m, 0.5, 20),
    DEF_FLOAT(trick_throttle, 0.1, 1),
    DEF_FLOAT(trick_speed_mps, 0.2, 3),
    DEF_FLOAT(thr_scale, 0, 1),
    DEF_INT(thr_limit_us, 0, 500),
    DEF_FLOAT(str_scale, 0.5, 3),
    DEF_INT(steer_trim_us, -300, 300),
    DEF_INT(assist_min_thr_us, 0, 300),
    DEF_INT(assist_dir, -1, 1),
    DEF_INT(assist_imu_fallback, 0, 1),
    DEF_INT(steer_cl_enable, 0, 1),
    DEF_FLOAT(steer_cl_kp, 0, 500),
    DEF_FLOAT(steer_cl_deadband_deg, 0, 10),
    DEF_INT(steer_cl_max_trim_us, 0, 500),
    DEF_INT(as5600_enable, 0, 1),
    DEF_INT(imu_enable, 0, 1),
    DEF_INT(imu_yaw_sign, -1, 1),
};

constexpr uint32_t kMagic = 0x52434331;  // "RCC1"
constexpr uint32_t kVersion = 7;
// v6 的 Params 大小（2026-12-10 新增字段之前）。新字段必须继续追加在末尾，
// 这样旧 blob 的公共前缀布局不变，可无损迁移。
constexpr size_t kLegacyV6Bytes = 316;
static_assert(offsetof(Params, steer_trim_us) + sizeof(int) == kLegacyV6Bytes,
              "v6 parameter prefix layout changed");

struct Blob {
  uint32_t magic;
  uint32_t version;
  Params params;
};

struct LegacyV6Blob {
  uint32_t magic;
  uint32_t version;
  uint8_t params[kLegacyV6Bytes];
};

double readField(const Params& p, const ParamDef& d) {
  const char* base = reinterpret_cast<const char*>(&p);
  if (d.type == PType::INT) {
    int v;
    memcpy(&v, base + d.offset, sizeof(v));
    return v;
  }
  float v;
  memcpy(&v, base + d.offset, sizeof(v));
  return v;
}

void writeField(Params& p, const ParamDef& d, double value) {
  char* base = reinterpret_cast<char*>(&p);
  if (d.type == PType::INT) {
    int v = static_cast<int>(value);
    memcpy(base + d.offset, &v, sizeof(v));
  } else {
    float v = static_cast<float>(value);
    memcpy(base + d.offset, &v, sizeof(v));
  }
}

const ParamDef* findDef(const char* name) {
  for (const auto& d : kDefs) {
    if (strcmp(d.name, name) == 0) return &d;
  }
  return nullptr;
}

void sanitize(Params& p) {
  const Params defaults{};
  for (const auto& d : kDefs) {
    double v = readField(p, d);
    if (v < d.min || v > d.max) writeField(p, d, readField(defaults, d));
  }
}

}  // namespace

const ParamDef* ParamStore::defs(size_t& count) {
  count = sizeof(kDefs) / sizeof(kDefs[0]);
  return kDefs;
}

bool ParamStore::setByName(const char* name, double value) {
  const ParamDef* d = findDef(name);
  if (!d || value < d->min || value > d->max) return false;
  writeField(p_, *d, value);
  return true;
}

bool ParamStore::getByName(const char* name, double& out) const {
  const ParamDef* d = findDef(name);
  if (!d) return false;
  out = readField(p_, *d);
  return true;
}

void ParamStore::load() {
  if (!storage_) return;
  Blob blob;
  if (storage_->load("params", &blob, sizeof(blob))) {
    if (blob.magic != kMagic || blob.version != kVersion) return;
    p_ = blob.params;
    sanitize(p_);
    return;
  }

  // v6 → v7：只复制公共前缀，新字段保留默认值；随后一次性写回 v7。
  LegacyV6Blob old;
  if (storage_->load("params", &old, sizeof(old)) && old.magic == kMagic &&
      old.version == 6) {
    Params migrated{};
    memcpy(&migrated, old.params,
           std::min(sizeof(migrated), sizeof(old.params)));
    p_ = migrated;
    sanitize(p_);
    save();
  }
}

void ParamStore::save() {
  if (!storage_) return;
  Blob blob{kMagic, kVersion, p_};
  storage_->save("params", &blob, sizeof(blob));
}

}  // namespace rc