#pragma once
#include <ArduinoJson.h>

#include <cstdint>
#include <functional>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "app/bridge_mixer.h"
#include "core/actuator/aux_controller.h"
#include "core/actuator/buzzer.h"
#include "core/calib/speed_cal.h"
#include "core/nav/geo_fence.h"
#include "core/nav/trail_recorder.h"
#include "core/nav/trick_player.h"
#include "core/param/params.h"
#include "core/sensor/sensor_snapshot.h"
#include "hal/interfaces.h"
#include "core/comms/mavlink_bridge.h"

namespace rc {

// 桥接应用：自带轻量 JSON 分发（复用 Protocol 信封 {cmd,seq,data}→{cmd,seq,ok,data}），
// 不改 app/protocol。本地命令（云台/灯/参数/摇杆）即时生效；PX4 命令经 IMavlinkBridge。
class BridgeApp {
 public:
  struct Deps {
    ParamStore* params;
    IClock* clock;
    ILink* link;
    IMavlinkBridge* mav;
  };

  explicit BridgeApp(const Deps& d);
  void begin();  // 注册内置命令

  using Handler = std::function<bool(JsonObject data, JsonObject resp)>;
  void registerCommand(const std::string& cmd, Handler h) { handlers_[cmd] = h; }
  void setEventLogger(std::function<void(const std::string&)> f) {
    event_log_ = std::move(f);
  }

  void tick();  // 收消息分发 + MAVLink 轮询
  void sendTelemetry(const MixResult& mix, const AuxController::Output& aux);

  BridgeMixer& mixer() { return mixer_; }
  AuxController& aux() { return aux_; }
  BuzzerController& buzzer() { return buzzer_; }
  SpeedCal& speedCal() { return speed_cal_; }
  void setFrontMm(int mm) { front_mm_ = mm; }
  void setRearMm(int mm) { rear_mm_ = mm; }
  void setSensors(const SensorSnapshot& s) { sensors_ = s; }
  void setEscTelemetry(bool ok, float v, int32_t erpm, float t1, float t2, float dir) {
    esc_ok_ = ok;
    esc_v_ = v;
    esc_erpm_ = erpm;
    esc_t1_ = t1;
    esc_t2_ = t2;
    esc_dir_ = dir;
  }
  void setFenceSaver(std::function<void()> f) { fence_saver_ = std::move(f); }
  void restoreFence(const std::vector<GeoPoint>& pts, bool enabled, int action);
  const GeoFence& fence() const { return fence_; }
  bool fenceEnabled() const { return fence_enabled_; }
  int fenceAction() const { return fence_action_; }
  TrailRecorder& trail() { return trail_; }
  // 控制任务只读玩法输出；TrickPlayer 本身只在 loop 任务推进
  bool trickActive() const { return trick_active_; }
  float trickThrottle() const { return trick_throttle_; }
  float trickSteer() const { return trick_steer_; }
  void requestTrickStop() { trick_stop_req_ = true; }

 private:
  void handle(const std::string& text);
  bool px4Unavailable(JsonObject resp);
  void emitParamEvent(const char* name, double value, bool px4);
  void stopTrick(const char* reason);
  std::vector<BridgeGeo> fenceAsBridge() const;

  Deps deps_;
  std::map<std::string, Handler> handlers_;
  AuxController aux_;
  BuzzerController buzzer_;
  BridgeMixer mixer_;
  TrickPlayer trick_;
  SpeedCal speed_cal_;
  GeoFence fence_;
  TrailRecorder trail_;
  std::vector<BridgeGeo> route_;  // 最近一次上传的航线（WGS，仪表盘绘制用）
  bool fence_enabled_ = false;
  bool fence_uploaded_ = false;
  int fence_action_ = 2;
  bool mav_was_available_ = false;
  uint32_t fence_retry_ms_ = 0;
  std::function<void()> fence_saver_;
  int front_mm_ = -1;
  int rear_mm_ = -1;
  SensorSnapshot sensors_;
  bool esc_ok_ = false;
  float esc_v_ = 0.0f;
  int32_t esc_erpm_ = 0;
  float esc_t1_ = 0.0f, esc_t2_ = 0.0f, esc_dir_ = 0.0f;
  bool params_dirty_ = false;
  uint32_t params_dirty_ms_ = 0;
  std::function<void(const std::string&)> event_log_;
  TrickId trick_id_ = TrickId::NONE;
  volatile bool trick_active_ = false;
  volatile bool trick_stop_req_ = false;
  volatile float trick_throttle_ = 0.0f;
  volatile float trick_steer_ = 0.0f;
};

}  // namespace rc