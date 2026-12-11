#include "core/comms/mavlink_bridge.h"

#include <ArduinoJson.h>
#include <cmath>
#include <cstring>

namespace rc {
namespace {

constexpr uint8_t kGcsSys = 255;
constexpr uint8_t kGcsComp = 190;  // MAV_COMP_ID_MISSIONPLANNER
constexpr uint8_t kPx4Sys = 1;
constexpr uint8_t kPx4Comp = 1;  // MAV_COMP_ID_AUTOPILOT1

constexpr uint16_t kCmdArmDisarm = 400;
constexpr uint16_t kCmdMissionStart = 300;
constexpr uint16_t kCmdNavRtl = 20;
constexpr uint16_t kCmdDoSetMode = 176;
constexpr uint16_t kCmdSetMsgInterval = 511;

constexpr uint8_t kModeManual = 1, kModeAuto = 4, kModeOffboard = 6;
constexpr uint8_t kSubLoiter = 3, kSubMission = 4, kSubRtl = 5;

constexpr uint8_t kParamInt32 = 6, kParamReal32 = 9;

// 暴露给手机的关键 PX4 参数及类型（连接后按需读取缓存）
struct KnownParam {
  const char* name;
  uint8_t type;
};
const KnownParam kKnownParams[] = {
    {"RA_WHEEL_BASE", kParamReal32},   {"RA_MAX_STR_ANG", kParamReal32},
    {"RA_STR_RATE_LIM", kParamReal32}, {"RA_ACC_RAD_MAX", kParamReal32},
    {"RA_ACC_RAD_GAIN", kParamReal32}, {"NAV_ACC_RAD", kParamReal32},
    {"RC_MAP_ROLL", kParamInt32},      {"RC_MAP_THROTTLE", kParamInt32},
    {"COM_RC_IN_MODE", kParamInt32},   {"EKF2_MAG_TYPE", kParamInt32},
    {"NAV_RCL_ACT", kParamInt32},      {"SYS_AUTOSTART", kParamInt32},
    {"CA_R_REV", kParamInt32},         {"GF_ACTION", kParamInt32},
};

float bitcastIntToFloat(int32_t v) {
  float f;
  memcpy(&f, &v, sizeof(f));
  return f;
}
int32_t bitcastFloatToInt(float f) {
  int32_t v;
  memcpy(&v, &f, sizeof(v));
  return v;
}
bool isIntType(uint8_t t) { return t >= 1 && t <= 8; }

}  // namespace

MavlinkBridge::MavlinkBridge(IMavlinkPort* port, IClock* clock, ILink* link)
    : port_(port), clock_(clock), link_(link) {}

bool MavlinkBridge::available() {
  return state_.connected &&
         clock_->millis() - state_.last_heartbeat_ms < 3000;
}

void MavlinkBridge::sendMsg(mavlink_message_t& msg) {
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];
  unsigned len = mavlink_msg_to_send_buffer(buf, &msg);
  port_->write(buf, len);
}

void MavlinkBridge::emitEvent(const char* event, const char* json_data) {
  char buf[220];
  snprintf(buf, sizeof(buf), "{\"event\":\"%s\",\"data\":%s}", event, json_data);
  link_->send(buf);
}

void MavlinkBridge::sendCommandLong(uint16_t cmd, float p1, float p2, float p3,
                                    float p4, float p5, float p6, float p7) {
  mavlink_message_t msg;
  mavlink_msg_command_long_pack(kGcsSys, kGcsComp, &msg, kPx4Sys, kPx4Comp, cmd,
                                0, p1, p2, p3, p4, p5, p6, p7);
  sendMsg(msg);
}

void MavlinkBridge::setMode(uint8_t main_mode, uint8_t sub_mode) {
  // 本固件 DO_SET_MODE：param2=主模式(低字节,不位移)、param3=子模式（Commander 直接取 uint8）
  sendCommandLong(kCmdDoSetMode, 1.0f, static_cast<float>(main_mode),
                  static_cast<float>(sub_mode));
}

void MavlinkBridge::sendHeartbeat() {
  mavlink_message_t msg;
  mavlink_msg_heartbeat_pack(kGcsSys, kGcsComp, &msg, MAV_TYPE_GCS,
                             MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
  sendMsg(msg);
}

void MavlinkBridge::requestStreams() {
  auto req = [&](uint32_t id, int32_t us) {
    sendCommandLong(kCmdSetMsgInterval, static_cast<float>(id),
                    static_cast<float>(us));
  };
  req(0, 1000000);    // HEARTBEAT 1Hz
  req(1, 1000000);    // SYS_STATUS 1Hz
  req(33, 200000);    // GLOBAL_POSITION_INT 5Hz
  req(30, 50000);     // ATTITUDE 20Hz（直线辅助航向源）
  req(24, 1000000);   // GPS_RAW_INT 1Hz
  req(147, 1000000);  // BATTERY_STATUS 1Hz
}

void MavlinkBridge::requestParams() {
  for (const auto& kp : kKnownParams) {
    mavlink_message_t msg;
    mavlink_msg_param_request_read_pack(kGcsSys, kGcsComp, &msg, kPx4Sys,
                                        kPx4Comp, kp.name, -1);
    sendMsg(msg);
  }
}

void MavlinkBridge::tick() {
  uint32_t now = clock_->millis();

  uint8_t buf[256];
  int n = port_->read(buf, sizeof(buf));
  for (int i = 0; i < n; i++) {
    if (mavlink_parse_char(MAVLINK_COMM_0, buf[i], &rxmsg_, &rxstatus_)) {
      handleMessage(now);
    }
  }

  if (now - last_hb_send_ms_ >= 1000) {
    sendHeartbeat();
    last_hb_send_ms_ = now;
    if (state_.connected && !streams_requested_) {
      requestStreams();
      streams_requested_ = true;
    }
    if (state_.connected && !params_requested_) {
      requestParams();
      params_requested_ = true;
    }
  }

  if (state_.connected && now - state_.last_heartbeat_ms > 3000) {
    state_.connected = false;
    streams_requested_ = false;
    params_requested_ = false;
  }

  // 距离传感器流：前后交替 5Hz（PX4 同一 uORB 实例被两条消息覆盖，错开避免互踩）
  if (available() && now - last_range_ms_ >= 100) {
    sendDistance();
    last_range_ms_ = now;
  }

  // 任务/围栏上传握手超时重发
  if (upload_kind_ != kUploadNone && now - upload_last_ms_ > 1000) {
    if (upload_seq_ == 0) {
      sendMissionCount(upload_kind_, static_cast<uint16_t>(upload_pts_.size()));
    } else {
      sendMissionItem(upload_kind_, upload_seq_ - 1);
    }
    upload_last_ms_ = now;
  }

  // 围栏上传 ACK 后延迟 1s 再打开 GF_ACTION：避免加载瞬间因 Home/当前位置校验丢弃
  if (fence_action_pending_ && now - fence_action_ms_ >= 1000) {
    setParam("GF_ACTION", fence_action_);
    fence_action_pending_ = false;
  }

  // 原路返回：navigator 异步加载航线，ACK 后立即 MISSION_START 会被拒；
  // 延迟 0.8s 开始，最多 3 次，进入 MISSION 即停
  if (auto_start_state_ && now - auto_start_ms_ >= 800) {
    const uint8_t main = (state_.custom_mode >> 16) & 0xFF;
    const uint8_t sub = (state_.custom_mode >> 24) & 0xFF;
    if (main == 4 && sub == 4) {
      auto_start_state_ = 0;  // 已在 MISSION
    } else if (auto_start_state_ >= 3) {
      auto_start_state_ = 0;  // 多次重试仍未切换，放弃
    } else {
      sendCommandLong(kCmdMissionStart, 0, 0);
      auto_start_state_++;
      auto_start_ms_ = now;
    }
  }

  // 跟随设定点流式下发 ≥2Hz
  if (follow_active_ && now - last_follow_ms_ >= 400) {
    sendFollowSetpoint();
    last_follow_ms_ = now;
  }
}

void MavlinkBridge::handleMessage(uint32_t now) {
  if (rxmsg_.sysid != kPx4Sys) return;
  switch (rxmsg_.msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT: {
      mavlink_heartbeat_t hb;
      mavlink_msg_heartbeat_decode(&rxmsg_, &hb);
      state_.connected = true;
      state_.armed = (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
      state_.system_status = hb.system_status;
      state_.custom_mode = hb.custom_mode;
      state_.last_heartbeat_ms = now;
      break;
    }
    case MAVLINK_MSG_ID_SYS_STATUS: {
      mavlink_sys_status_t s;
      mavlink_msg_sys_status_decode(&rxmsg_, &s);
      state_.sensors_health = s.onboard_control_sensors_health;
      if (s.voltage_battery > 0 && s.voltage_battery != UINT16_MAX)
        state_.batt_v = s.voltage_battery / 1000.0f;
      if (s.battery_remaining >= 0) state_.batt_pct = s.battery_remaining;
      break;
    }
    case MAVLINK_MSG_ID_GLOBAL_POSITION_INT: {
      mavlink_global_position_int_t g;
      mavlink_msg_global_position_int_decode(&rxmsg_, &g);
      state_.lat = g.lat / 1e7;
      state_.lon = g.lon / 1e7;
      if (g.hdg != UINT16_MAX) state_.heading_deg = g.hdg / 100.0f;
      state_.speed_mps = std::sqrt(static_cast<float>(g.vx) * g.vx +
                                   static_cast<float>(g.vy) * g.vy) / 100.0f;
      break;
    }
    case MAVLINK_MSG_ID_ATTITUDE: {
      mavlink_attitude_t a;
      mavlink_msg_attitude_decode(&rxmsg_, &a);
      state_.roll_rad = a.roll;
      state_.pitch_rad = a.pitch;
      state_.yaw_rad = a.yaw;
      state_.yaw_rate_rps = a.yawspeed;
      state_.attitude_ms = now;
      break;
    }
    case MAVLINK_MSG_ID_GPS_RAW_INT: {
      mavlink_gps_raw_int_t g;
      mavlink_msg_gps_raw_int_decode(&rxmsg_, &g);
      state_.gps_fix = g.fix_type;
      state_.sats = g.satellites_visible;
      state_.gps_valid = g.fix_type >= 3;
      break;
    }
    case MAVLINK_MSG_ID_BATTERY_STATUS: {
      mavlink_battery_status_t b;
      mavlink_msg_battery_status_decode(&rxmsg_, &b);
      if (b.voltages[0] > 0 && b.voltages[0] != UINT16_MAX)
        state_.batt_v = b.voltages[0] / 1000.0f;
      if (b.battery_remaining >= 0) state_.batt_pct = b.battery_remaining;
      break;
    }
    case MAVLINK_MSG_ID_STATUSTEXT: {
      mavlink_statustext_t st;
      mavlink_msg_statustext_decode(&rxmsg_, &st);
      char text[51];
      memcpy(text, st.text, 50);
      text[50] = 0;
      JsonDocument d;
      d["severity"] = st.severity;
      d["text"] = text;
      char data[160];
      serializeJson(d, data, sizeof(data));
      emitEvent("px4.log", data);
      break;
    }
    case MAVLINK_MSG_ID_COMMAND_ACK: {
      mavlink_command_ack_t ack;
      mavlink_msg_command_ack_decode(&rxmsg_, &ack);
      if (ack.command == kCmdArmDisarm) {
        char data[64];
        snprintf(data, sizeof(data), "{\"ok\":%s,\"result\":%u}",
                 ack.result == MAV_RESULT_ACCEPTED ? "true" : "false",
                 static_cast<unsigned>(ack.result));
        emitEvent("arm.result", data);
      } else if (ack.command == kCmdMissionStart) {
        char data[64];
        snprintf(data, sizeof(data), "{\"ok\":%s,\"result\":%u}",
                 ack.result == MAV_RESULT_ACCEPTED ? "true" : "false",
                 static_cast<unsigned>(ack.result));
        emitEvent("route.start", data);
      }
      break;
    }
    case MAVLINK_MSG_ID_PARAM_VALUE: {
      mavlink_param_value_t pv;
      mavlink_msg_param_value_decode(&rxmsg_, &pv);
      char name[17];
      memcpy(name, pv.param_id, 16);
      name[16] = 0;
      ParamInfo info;
      info.type = pv.param_type;
      info.value = isIntType(pv.param_type)
                       ? static_cast<double>(bitcastFloatToInt(pv.param_value))
                       : static_cast<double>(pv.param_value);
      info.valid = true;
      params_[name] = info;
      break;
    }
    case MAVLINK_MSG_ID_MISSION_REQUEST_INT: {
      mavlink_mission_request_int_t req;
      mavlink_msg_mission_request_int_decode(&rxmsg_, &req);
      const uint8_t mission_type = missionTypeOf(rxmsg_, MAVLINK_MSG_ID_MISSION_REQUEST_INT_LEN);
      if (upload_kind_ != kUploadNone && mission_type == upload_kind_ &&
          req.seq < upload_pts_.size()) {
        sendMissionItem(upload_kind_, req.seq);
        upload_seq_ = req.seq + 1;
        upload_last_ms_ = now;
      }
      break;
    }
    case MAVLINK_MSG_ID_MISSION_ACK: {
      mavlink_mission_ack_t ack;
      mavlink_msg_mission_ack_decode(&rxmsg_, &ack);
      const uint8_t mission_type = missionTypeOf(rxmsg_, MAVLINK_MSG_ID_MISSION_ACK_LEN);
      if (upload_kind_ == kUploadNone || mission_type != upload_kind_) break;
      const uint8_t kind = upload_kind_;
      upload_kind_ = kUploadNone;
      const bool accepted = ack.type == MAV_MISSION_ACCEPTED;
      char data[80];
      if (kind == 2) {  // 围栏：ACK 成功后再启用 GF_ACTION
        if (accepted) {
          fence_action_pending_ = true;
          fence_action_ms_ = now;
        }
        snprintf(data, sizeof(data), "{\"ok\":%s,\"type\":%u}",
                 accepted ? "true" : "false", static_cast<unsigned>(ack.type));
        emitEvent("fence.upload", data);
      } else {
        snprintf(data, sizeof(data), "{\"ok\":%s,\"type\":%u,\"auto\":%s}",
                 accepted ? "true" : "false", static_cast<unsigned>(ack.type),
                 upload_auto_start_ ? "true" : "false");
        emitEvent("route.upload", data);
        if (accepted && upload_auto_start_) {
          // 延迟到 navigator 加载完成后再开始
          auto_start_state_ = 1;
          auto_start_ms_ = now;
        }
        upload_auto_start_ = false;
      }
      break;
    }
    default:
      break;
  }
}

uint8_t MavlinkBridge::missionTypeOf(const mavlink_message_t& msg, uint8_t base_len) {
  // 旧方言无 mission_type 字段：按原始 payload 读取扩展字节（0=航线 2=围栏）
  return msg.len > base_len ? reinterpret_cast<const uint8_t*>(msg.payload64)[base_len]
                            : 0;
}

void MavlinkBridge::sendMissionCount(uint8_t mission_type, uint16_t count) {
  mavlink_message_t msg;
  mavlink_msg_mission_count_pack(kGcsSys, kGcsComp, &msg, kPx4Sys, kPx4Comp, count);
  if (mission_type != 0) {
    // MAVLink2 扩展字段追加后按新长度重新算 CRC（扩展不影响 crc_extra）
    reinterpret_cast<uint8_t*>(msg.payload64)[MAVLINK_MSG_ID_MISSION_COUNT_LEN] =
        mission_type;
    mavlink_finalize_message(&msg, kGcsSys, kGcsComp, MAVLINK_MSG_ID_MISSION_COUNT_LEN,
                             static_cast<uint8_t>(MAVLINK_MSG_ID_MISSION_COUNT_LEN + 1),
                             MAVLINK_MSG_ID_MISSION_COUNT_CRC);
  }
  sendMsg(msg);
}

void MavlinkBridge::sendMissionItem(uint8_t mission_type, uint16_t seq) {
  if (seq >= upload_pts_.size()) return;
  const auto& wp = upload_pts_[seq];
  const bool fence = mission_type == 2;
  mavlink_message_t msg;
  mavlink_msg_mission_item_int_pack(
      kGcsSys, kGcsComp, &msg, kPx4Sys, kPx4Comp, seq,
      fence ? MAV_FRAME_GLOBAL : MAV_FRAME_GLOBAL_RELATIVE_ALT,
      fence ? 5001 : MAV_CMD_NAV_WAYPOINT,  // 5001=NAV_FENCE_POLYGON_VERTEX_INCLUSION
      seq == 0 ? 1 : 0, 1,
      fence ? static_cast<float>(upload_pts_.size()) : 0.f,  // param1=围栏顶点数
      0, 0, 0,
      static_cast<int32_t>(wp.lat * 1e7), static_cast<int32_t>(wp.lon * 1e7), 0);
  if (fence) {
    reinterpret_cast<uint8_t*>(msg.payload64)[MAVLINK_MSG_ID_MISSION_ITEM_INT_LEN] =
        mission_type;
    mavlink_finalize_message(&msg, kGcsSys, kGcsComp, MAVLINK_MSG_ID_MISSION_ITEM_INT_LEN,
                             static_cast<uint8_t>(MAVLINK_MSG_ID_MISSION_ITEM_INT_LEN + 1),
                             MAVLINK_MSG_ID_MISSION_ITEM_INT_CRC);
  }
  sendMsg(msg);
}

void MavlinkBridge::sendDistance() {
  const bool front = range_front_next_;
  range_front_next_ = !range_front_next_;
  const int mm = front ? front_mm_ : rear_mm_;
  const uint16_t max_mm = front ? 8000 : 2000;
  if (mm <= 0 || mm > max_mm) return;  // 无回波/超量程不发送
  mavlink_message_t msg;
  mavlink_msg_distance_sensor_pack(kGcsSys, kGcsComp, &msg, clock_->millis(), 30,
                                   max_mm, static_cast<uint16_t>(mm),
                                   MAV_DISTANCE_SENSOR_LASER, 0,
                                   front ? 0 : 4,  // MAV_SENSOR_ROTATION_NONE/YAW_180
                                   100);
  sendMsg(msg);
}

void MavlinkBridge::sendFollowSetpoint() {
  mavlink_message_t msg;
  // type_mask 0x0FF8=位置有效（忽略速度/加速度/航向）；注意别用 0x0FFC——它会连带置 Z_IGNORE，
  // PX4 认为经纬高未全给而丢弃位置，offboard_control_mode.position 永假，Offboard 切换被拒。
  mavlink_msg_set_position_target_global_int_pack(
      kGcsSys, kGcsComp, &msg, clock_->millis(), kPx4Sys, kPx4Comp,
      MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, 0x0FF8,
      static_cast<int32_t>(follow_target_.lat * 1e7),
      static_cast<int32_t>(follow_target_.lon * 1e7), 0, 0, 0, 0, 0, 0, 0, 0, 0);
  sendMsg(msg);
}

void MavlinkBridge::sendRcOverride(uint16_t steer_us, uint16_t thr_us) {
  // PX4 rc_update 要求至少 4 个有效通道才认 RC 信号（channel_count<4 判 signal_lost）。
  // ch1=转向 ch3=油门，ch2/ch4 填中位 1500 凑满 4 通道（车不使用 pitch/yaw）。
  mavlink_message_t msg;
  mavlink_msg_rc_channels_override_pack(kGcsSys, kGcsComp, &msg, kPx4Sys,
                                        kPx4Comp, steer_us, 1500, thr_us,
                                        1500, UINT16_MAX, UINT16_MAX,
                                        UINT16_MAX, UINT16_MAX);
  sendMsg(msg);
}

void MavlinkBridge::sendManual(uint16_t thr_us, uint16_t steer_us) {
  if (!available()) return;
  uint32_t now = clock_->millis();
  if (now - last_manual_ms_ < 10) return;  // 100Hz，跟手；PX4 覆盖超时 500ms 内绰绰有余
  last_manual_ms_ = now;
  sendRcOverride(steer_us, thr_us);
}

bool MavlinkBridge::arm(bool force) {
  if (!available()) return false;
  sendCommandLong(kCmdArmDisarm, 1.0f, force ? 21196.0f : 0.0f);
  return true;
}

void MavlinkBridge::enterManual() {
  if (available()) setMode(kModeManual, 0);
}

bool MavlinkBridge::disarm() {
  if (!available()) return false;
  // 强制 disarm(param2=21196)：failsafe 锁存（如烧录后 RC 断触发的 AUTO/CRITICAL）下
  // 非强制 disarm 会被 TEMPORARILY_REJECTED，导致 ch3 无法停车/再解锁
  sendCommandLong(kCmdArmDisarm, 0.0f, 21196.0f);
  return true;
}

bool MavlinkBridge::setParam(const std::string& name, double value) {
  if (!available()) return false;
  uint8_t type = kParamReal32;
  auto it = params_.find(name);
  if (it != params_.end() && it->second.valid) {
    type = it->second.type;
  } else {
    for (const auto& kp : kKnownParams)
      if (name == kp.name) type = kp.type;
  }
  float raw = isIntType(type)
                  ? bitcastIntToFloat(static_cast<int32_t>(value))
                  : static_cast<float>(value);
  mavlink_message_t msg;
  mavlink_msg_param_set_pack(kGcsSys, kGcsComp, &msg, kPx4Sys, kPx4Comp,
                             name.c_str(), raw, type);
  sendMsg(msg);
  return true;
}

bool MavlinkBridge::getParam(const std::string& name, double& out) {
  auto it = params_.find(name);
  if (it != params_.end() && it->second.valid) {
    out = it->second.value;
    return true;
  }
  if (available()) {
    mavlink_message_t msg;
    mavlink_msg_param_request_read_pack(kGcsSys, kGcsComp, &msg, kPx4Sys,
                                        kPx4Comp, name.c_str(), -1);
    sendMsg(msg);
  }
  return false;
}

std::vector<std::pair<std::string, double>> MavlinkBridge::cachedParams() {
  std::vector<std::pair<std::string, double>> out;
  for (const auto& kv : params_)
    if (kv.second.valid) out.emplace_back(kv.first, kv.second.value);
  return out;
}

bool MavlinkBridge::uploadRoute(const std::vector<BridgeGeo>& wgs, bool auto_start) {
  if (!available() || wgs.size() < 2 || upload_kind_ != kUploadNone) return false;
  for (const auto& p : wgs) {
    if (!std::isfinite(p.lat) || !std::isfinite(p.lon) ||
        p.lat < -90.0 || p.lat > 90.0 || p.lon < -180.0 || p.lon > 180.0 ||
        (std::fabs(p.lat) < 1e-7 && std::fabs(p.lon) < 1e-7))
      return false;
  }
  upload_pts_ = wgs;
  upload_kind_ = 0;
  upload_seq_ = 0;
  upload_last_ms_ = clock_->millis();
  upload_auto_start_ = auto_start;
  sendMissionCount(0, static_cast<uint16_t>(wgs.size()));
  return true;
}

bool MavlinkBridge::uploadFence(const std::vector<BridgeGeo>& pts, int action) {
  if (!available() || pts.size() < 3 || upload_kind_ != kUploadNone) return false;
  // 先关围栏动作，避免 PX4 加载瞬间用旧动作校验/丢弃多边形
  setParam("GF_ACTION", 0);
  fence_action_ = action;
  fence_action_pending_ = false;
  upload_pts_ = pts;
  upload_kind_ = 2;
  upload_seq_ = 0;
  upload_last_ms_ = clock_->millis();
  upload_auto_start_ = false;
  sendMissionCount(2, static_cast<uint16_t>(pts.size()));
  return true;
}

void MavlinkBridge::setRanges(int front_mm, int rear_mm) {
  front_mm_ = front_mm;
  rear_mm_ = rear_mm;
}

bool MavlinkBridge::startRoute() {
  if (!available()) return false;
  // 上传未完成时 MISSION_START 会被 PX4 拒绝，甚至启动旧任务
  if (upload_kind_ != kUploadNone) return false;
  sendCommandLong(kCmdMissionStart, 0, 0);
  return true;
}

bool MavlinkBridge::stopRoute() {
  if (!available()) return false;
  setMode(kModeAuto, kSubLoiter);
  return true;
}

bool MavlinkBridge::startRth() {
  if (!available()) return false;
  sendCommandLong(kCmdNavRtl, 0, 0);
  return true;
}

bool MavlinkBridge::startFollow() {
  if (!available()) return false;
  // 先发一帧设定点再切 Offboard：否则 offboard_control_signal_lost 为真，切换被拒
  if (follow_target_.lat == 0 && follow_target_.lon == 0) {
    follow_target_.lat = state_.lat;
    follow_target_.lon = state_.lon;
  }
  follow_active_ = true;
  last_follow_ms_ = clock_->millis();
  sendFollowSetpoint();
  setMode(kModeOffboard, 0);
  return true;
}

bool MavlinkBridge::stopFollow() {
  if (!available()) return false;
  follow_active_ = false;
  setMode(kModeAuto, kSubLoiter);
  return true;
}

bool MavlinkBridge::followPos(double lat, double lon) {
  if (!available()) return false;
  follow_target_.lat = lat;
  follow_target_.lon = lon;
  return true;
}

}  // namespace rc