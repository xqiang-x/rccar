#pragma once
#include <cstdint>

#include "core/param/params.h"
#include "hal/types.h"

namespace rc {

// 桥接混合器（纯逻辑，可移植/可单测）：物理遥控夺权 > 手机摇杆(500ms 心跳) > 中位
// failsafe 仅表示"真丢控"：手机链路断开且无物理遥控；手机在线但空闲 = 有效中位杆
struct MixResult {
  uint16_t esc_us = 1500;
  uint16_t steer_us = 1500;
  bool failsafe = false;    // 手机离线且无 RC → 真丢控（本地告警；持续发中位使车停住）
  bool rc_priority = false; // true=物理遥控源 false=手机源

  // 辅助前指令与直线/角度环诊断（由控制任务填充；默认值保持旧行为）
  uint16_t steer_cmd_us = 1500;
  bool assist_active = false;
  int assist_src = 0;
  float assist_trim_us = 0;
  bool heading_valid = false;
  float assist_heading_deg = 0;
  float assist_rate = 0;
  bool steer_angle_valid = false;
  float steer_angle_deg = 0;
  bool steer_cl_active = false;
  float steer_cl_trim_us = 0;
  bool steer_cal_valid = false;
  bool steer_cal_mode = false;
};

class BridgeMixer {
 public:
  explicit BridgeMixer(const Params& p) : p_(p) {}

  void setManual(float throttle, float steer, uint32_t now_ms);
  void clearManual() { manual_active_ = false; }

  // 手机接管：置位后物理遥控即使 PPM 帧持续有效也被屏蔽，直到手机显式关闭。
  // PPM 模块在发射机断电后仍输出默认帧时，靠这个开关把控制权交给手机。
  void setPhoneTakeover(bool on) { takeover_ = on; }
  bool phoneTakeover() const { return takeover_; }

  MixResult mix(const RcFrame& rc, uint32_t now_ms, bool phone_online) const;

  // 一键玩法：油门/转向直接按归一化量映射，不走手动限幅（玩法需要足够动作量）；
  // 调用方仍会叠加避障限幅。
  MixResult mixTrick(float throttle, float steer) const;

 private:
  uint16_t mapAxis(float norm, int mid, int lo, int hi) const;

  const Params& p_;
  float thr_ = 0, str_ = 0;
  uint32_t manual_ms_ = 0;
  bool manual_active_ = false;
  volatile bool takeover_ = false;  // loop 任务写、控制任务读；单字节访问天然原子
};

}  // namespace rc