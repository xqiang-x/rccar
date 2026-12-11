#pragma once
#include <cstdint>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "common/mavlink.h"
#include "hal/interfaces.h"

namespace rc {

struct BridgeGeo {
  double lat = 0, lon = 0;
};

// PX4 状态快照（telemetry 回填用），由 MAVLink 心跳/遥测消息缓存。
struct Px4State {
  bool connected = false;
  bool armed = false;
  uint8_t system_status = 0;   // MAV_STATE
  uint32_t custom_mode = 0;    // PX4 主/子模式
  double lat = 0, lon = 0;
  float heading_deg = 0;
  float speed_mps = 0;
  // ATTITUDE（NED；yaw 北=0 顺时针，yawspeed 顺时针为正）
  float yaw_rad = 0, yaw_rate_rps = 0;
  float roll_rad = 0, pitch_rad = 0;
  uint32_t attitude_ms = 0;
  float batt_v = -1;
  int batt_pct = -1;
  bool gps_valid = false;
  int gps_fix = 0;
  int sats = 0;
  uint32_t sensors_health = 0;
  uint32_t last_heartbeat_ms = 0;
};

// MAVLink 桥接接缝。M1 绑 NullMavlinkBridge；M2 绑 MavlinkBridge（UART1→PX4 TELEM2）。
class IMavlinkBridge {
 public:
  virtual ~IMavlinkBridge() = default;
  virtual bool available() = 0;
  virtual const Px4State& state() = 0;
  virtual void sendManual(uint16_t thr_us, uint16_t steer_us) = 0;
  virtual bool setParam(const std::string& name, double value) = 0;
  virtual bool getParam(const std::string& name, double& out) = 0;
  virtual std::vector<std::pair<std::string, double>> cachedParams() = 0;
  virtual bool arm(bool force) = 0;
  virtual bool disarm() = 0;
  virtual void enterManual() = 0;  // 切手动模式（解锁前调用，避免锁存 failsafe 忽略手动量）
  virtual void setRanges(int front_mm, int rear_mm) = 0;  // ToF 距离 → PX4 DISTANCE_SENSOR
  virtual bool uploadRoute(const std::vector<BridgeGeo>& wgs, bool auto_start = false) = 0;
  virtual bool uploadFence(const std::vector<BridgeGeo>& pts, int action) = 0;
  virtual bool startRoute() = 0;
  virtual bool stopRoute() = 0;
  virtual bool startRth() = 0;
  virtual bool startFollow() = 0;
  virtual bool stopFollow() = 0;
  virtual bool followPos(double lat, double lon) = 0;
  virtual void tick() = 0;
};

// 字节传输抽象：S3 用 Serial1(UART1)，native 测试用内存回环。
class IMavlinkPort {
 public:
  virtual ~IMavlinkPort() = default;
  virtual void write(const uint8_t* data, size_t len) = 0;
  virtual int read(uint8_t* buf, size_t max) = 0;
};

class NullMavlinkBridge : public IMavlinkBridge {
 public:
  bool available() override { return false; }
  const Px4State& state() override { return state_; }
  void sendManual(uint16_t, uint16_t) override {}
  bool setParam(const std::string&, double) override { return false; }
  bool getParam(const std::string&, double&) override { return false; }
  std::vector<std::pair<std::string, double>> cachedParams() override { return {}; }
  bool arm(bool) override { return false; }
  bool disarm() override { return false; }
  void enterManual() override {}
  void setRanges(int, int) override {}
  bool uploadRoute(const std::vector<BridgeGeo>&, bool) override { return false; }
  bool uploadFence(const std::vector<BridgeGeo>&, int) override { return false; }
  bool startRoute() override { return false; }
  bool stopRoute() override { return false; }
  bool startRth() override { return false; }
  bool startFollow() override { return false; }
  bool stopFollow() override { return false; }
  bool followPos(double, double) override { return false; }
  void tick() override {}

 private:
  Px4State state_;
};

// M2：MAVLink v2 桥接（c_library_v2）。解析 PX4 遥测/事件并转发到 App，
// 下发解锁/任务/返航/跟随/参数命令。所有耗时操作非阻塞，状态机在 tick() 推进。
class MavlinkBridge : public IMavlinkBridge {
 public:
  MavlinkBridge(IMavlinkPort* port, IClock* clock, ILink* link);

  bool available() override;
  const Px4State& state() override { return state_; }
  void sendManual(uint16_t thr_us, uint16_t steer_us) override;
  bool setParam(const std::string& name, double value) override;
  bool getParam(const std::string& name, double& out) override;
  std::vector<std::pair<std::string, double>> cachedParams() override;
  bool arm(bool force) override;
  bool disarm() override;
  void enterManual() override;  // 切手动模式（解锁前调用，避免锁存 AUTO failsafe）
  void setRanges(int front_mm, int rear_mm) override;
  bool uploadRoute(const std::vector<BridgeGeo>& wgs, bool auto_start = false) override;
  bool uploadFence(const std::vector<BridgeGeo>& pts, int action) override;
  bool startRoute() override;
  bool stopRoute() override;
  bool startRth() override;
  bool startFollow() override;
  bool stopFollow() override;
  bool followPos(double lat, double lon) override;
  void tick() override;

 private:
  struct ParamInfo {
    double value = 0;
    uint8_t type = 9;  // MAV_PARAM_TYPE_REAL32
    bool valid = false;
  };

  void handleMessage(uint32_t now);
  void sendHeartbeat();
  void requestStreams();
  void requestParams();
  void sendCommandLong(uint16_t cmd, float p1, float p2, float p3 = 0,
                       float p4 = 0, float p5 = 0, float p6 = 0, float p7 = 0);
  void setMode(uint8_t main_mode, uint8_t sub_mode);
  void sendFollowSetpoint();
  void sendMissionCount(uint8_t mission_type, uint16_t count);
  void sendMissionItem(uint8_t mission_type, uint16_t seq);
  void sendDistance();
  void sendRcOverride(uint16_t steer_us, uint16_t thr_us);
  void emitEvent(const char* event, const char* json_data);
  static uint8_t missionTypeOf(const mavlink_message_t& msg, uint8_t base_len);

  IMavlinkPort* port_;
  IClock* clock_;
  ILink* link_;
  Px4State state_;

  uint8_t target_system_ = 1;
  uint8_t target_component_ = 1;
  uint8_t seq_ = 0;

  uint32_t last_hb_send_ms_ = 0;
  uint32_t last_manual_ms_ = 0;
  bool streams_requested_ = false;
  bool params_requested_ = false;

  std::map<std::string, ParamInfo> params_;
  std::string pending_param_;       // 等待 PARAM_VALUE 确认的名字
  uint32_t pending_param_ms_ = 0;

  // 0xFF 空闲；0=航线；2=围栏（MAV_MISSION_TYPE_*）
  static constexpr uint8_t kUploadNone = 0xFF;
  std::vector<BridgeGeo> upload_pts_;
  uint8_t upload_kind_ = kUploadNone;
  uint16_t upload_seq_ = 0;
  uint32_t upload_last_ms_ = 0;
  bool upload_auto_start_ = false;
  uint8_t auto_start_state_ = 0;  // 0=无；1..3=待发/已发次数
  uint32_t auto_start_ms_ = 0;
  bool fence_action_pending_ = false;
  uint32_t fence_action_ms_ = 0;
  int fence_action_ = 2;  // GF_ACTION to apply after fence upload ACK

  int front_mm_ = -1;
  int rear_mm_ = -1;
  uint32_t last_range_ms_ = 0;
  bool range_front_next_ = true;

  bool follow_active_ = false;
  BridgeGeo follow_target_;
  uint32_t last_follow_ms_ = 0;

  void sendMsg(mavlink_message_t& msg);

  mavlink_message_t rxmsg_{};
  mavlink_status_t rxstatus_{};
};

}  // namespace rc