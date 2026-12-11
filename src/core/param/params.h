#pragma once
#include <cstddef>
#include "hal/interfaces.h"

namespace rc {

// 声明式参数表：新增参数 = 这里加一个字段 + kDefs 加一行，
// 校验/持久化/按名读写全链路自动生效（后续 Web 表单与协议同样遍历此表）。
struct Params {
  int wheelbase_mm = 257;

  int pwm_steer_mid = 1500, pwm_steer_min = 1000, pwm_steer_max = 2000;
  int pwm_esc_mid = 1500, pwm_esc_min = 1000, pwm_esc_max = 2000;

  // 内部指令（自主/手机）允许的油门 PWM 区间，按 GPS 状态选择
  int speed_nogps_pwm_min = 1500, speed_nogps_pwm_max = 1580;
  int speed_gps_pwm_min = 1500, speed_gps_pwm_max = 1700;

  float steer_pid_kp = 2.0f, steer_pid_ki = 0.0f, steer_pid_kd = 0.1f;
  float pursuit_lookahead_m = 1.5f;
  float waypoint_radius_m = 1.0f;
  float max_steer_deg = 25.0f;
  float cruise_throttle = 0.4f;

  int tof_stop_mm = 400, tof_slow_mm = 1000;
  int tof_enable = 1;
  int tof_manual_brake = 0;
  float brake_decel_mps2 = 3.0f;  // 电调刹车减速度，实车标定
  float react_delay_s = 0.15f;    // 感知+执行延迟
  int rc_timeout_ms = 300;
  int rc_ppm_enable = 1;      // 0=两路PWM(GPIO4/5) 1=PPM单线(GPIO4)，重启生效
  int rc_ppm_thr_ch = 2;      // PPM 油门通道号(1起)，实测本遥控油门在 ch2
  int rc_ppm_str_ch = 1;      // PPM 转向通道号(1起)，实测本遥控转向在 ch1
  int failsafe_gps_timeout_ms = 5000;
  int rth_mode = 0;  // 0=原路返回 1=直线返回

  int assist_enable = 1;
  int assist_deadband_us = 30;
  float assist_kp = 1000.0f, assist_ki = 200.0f, assist_kd = 60.0f;
  int assist_max_trim_us = 150;
  float assist_min_speed = 0.5f;

  int avoid_enable = 1;
  float avoid_margin_m = 0.9f;
  float avoid_slow_m = 1.5f;

  int imu_type = 2;  // 0=MPU6050+QMC5883L 1=MPU9250 2=ICM20948（重启生效）
  int mag_swap_xy = 0, mag_neg_x = 0, mag_neg_y = 0;  // 装车旋转试验后修正
  float mag_off_x = 0, mag_off_y = 0;      // 硬铁偏移(G)，校准写入
  float mag_scale_x = 1, mag_scale_y = 1;  // 软铁对角缩放，校准写入

  int gimbal_enable = 1;
  int gimbal_pan_mid = 1500, gimbal_pan_min = 1000, gimbal_pan_max = 2000;
  int gimbal_tilt_mid = 1500, gimbal_tilt_min = 1000, gimbal_tilt_max = 2000;
  float gimbal_slew_us_per_s = 1500;  // 云台舵机限速，0=不限
  int light_brake_enable = 1;         // 刹车时后灯自动点亮
  int turn_enable = 1;                // 转向灯联动+FAILSAFE 双闪
  int turn_threshold_us = 120;        // 转向偏差超过此值点亮对应转向灯

  int batt_enable = 0;         // 接好分压采样后再开（悬空 ADC 会误报）
  float batt_divider = 11.0f;  // 分压比 (R1+R2)/R2，如 100k/10k
  int batt_cells = 2;          // 串联锂电芯数
  float batt_low_cell_v = 3.3f;   // 单体低压告警+自主半油门
  float batt_crit_cell_v = 3.0f;  // 单体临界全模式断油门

  int fence_enable = 0;          // 电子围栏（home=首个定位点，仅约束自主模式）
  float fence_radius_m = 50;     // 围栏半径
  int stall_enable = 1;          // 堵转保护：有油门但 GPS 速度≈0 持续→断油门
  float stall_speed_mps = 0.2f;  // 堵转判定速度上限
  int stall_ms = 3000;           // 堵转持续判定时间
  int stall_thr_us = 80;         // 油门偏差超过中位此值才算"有油门"
  int roll_enable = 1;           // 翻车保护：IMU 倾角过大→断油门
  float roll_angle_deg = 60;     // 翻车判定倾角

  float follow_dist_m = 2.0f;  // 跟随模式：与手机目标保持的距离

  float trick_throttle = 0.5f;   // 一键玩法总速度（归一化油门缩放）
  float trick_speed_mps = 1.0f;  // 玩法标称车速：无航向时按几何估算转向时长用

  float thr_scale = 1.0f;  // 油门比例增益：偏离中位的油门量乘此系数（1.0=不缩放，由 thr_limit_us 决定上限）
  int thr_limit_us = 100;  // 油门绝对限幅：esc_us 钳位到中位±此值（100=1500±100，满杆20%），硬上限
  float str_scale = 1.5f;  // 转向增益：偏离中位的转向量乘此系数放大（>1 增大转角），钳位到全行程
  int steer_trim_us = 0;   // 转向中位微调：叠加到转向输出修正直行跑偏（可正可负，实车标定）

  // ---- 2026-12 传感器/直线辅助新增；必须追加在末尾以兼容 v6 前缀迁移 ----
  int assist_min_thr_us = 40;     // 无 GPS 速度时的前进油门代理门槛
  int assist_dir = 1;             // 辅助修正方向：1/-1
  int assist_imu_fallback = 1;    // PX4 ATTITUDE 失效时允许 SGPM61 航向回退
  int steer_cl_enable = 0;        // AS5600 转向角闭环；标定保存后可置 1
  float steer_cl_kp = 40.0f;      // us/deg
  float steer_cl_deadband_deg = 0.5f;
  int steer_cl_max_trim_us = 200;
  int as5600_enable = 1;
  int imu_enable = 1;
  int imu_yaw_sign = 1;
};

enum class PType { INT, FLOAT };

struct ParamDef {
  const char* name;
  PType type;
  size_t offset;
  double min, max;
};

class ParamStore {
 public:
  explicit ParamStore(IStorage* storage = nullptr) : storage_(storage) {}

  Params& get() { return p_; }
  const Params& get() const { return p_; }

  static const ParamDef* defs(size_t& count);
  bool setByName(const char* name, double value);
  bool getByName(const char* name, double& out) const;

  void load();
  void save();

 private:
  Params p_;
  IStorage* storage_;
};

}  // namespace rc