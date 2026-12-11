#include "app/bridge_app.h"

#include <cmath>
#include <cstring>
#include <vector>

#include "core/nav/coords.h"

namespace rc {
namespace {
const char* px4ModeStr(uint32_t custom) {
  uint8_t main = (custom >> 16) & 0xFF, sub = (custom >> 24) & 0xFF;
  if (main == 4) {
    if (sub == 4) return "MISSION";
    if (sub == 5) return "RTH";
    if (sub == 3) return "HOLD";
    return "AUTO";
  }
  if (main == 6) return "FOLLOW";
  return "MANUAL";
}
}  // namespace

BridgeApp::BridgeApp(const Deps& d)
    : deps_(d),
      aux_(d.params->get()),
      mixer_(d.params->get()),
      trick_(d.params->get()) {}

bool BridgeApp::px4Unavailable(JsonObject resp) {
  resp["error"] = "not_available";
  return false;
}

void BridgeApp::stopTrick(const char* reason) {
  const bool was_active = trick_active_;
  const TrickId id = trick_id_;
  trick_.stop();
  trick_active_ = false;
  trick_stop_req_ = false;
  trick_throttle_ = 0.0f;
  trick_steer_ = 0.0f;
  trick_id_ = TrickId::NONE;
  if (!was_active || !event_log_) return;
  JsonDocument ev;
  ev["event"] = "trick.done";
  JsonObject d = ev["data"].to<JsonObject>();
  d["id"] = trickName(id);
  d["reason"] = reason ? reason : "";
  std::string s;
  serializeJson(ev, s);
  event_log_(s);
}

void BridgeApp::emitParamEvent(const char* name, double value, bool px4) {
  if (!event_log_) return;
  JsonDocument ev;
  ev["event"] = "param.set";
  JsonObject d = ev["data"].to<JsonObject>();
  d["name"] = name;
  d["value"] = value;
  d["px4"] = px4;
  std::string s;
  serializeJson(ev, s);
  event_log_(s);
}

std::vector<BridgeGeo> BridgeApp::fenceAsBridge() const {
  std::vector<BridgeGeo> out;
  out.reserve(fence_.points().size());
  for (const auto& p : fence_.points()) out.push_back({p.lat, p.lon});
  return out;
}

void BridgeApp::restoreFence(const std::vector<GeoPoint>& pts, bool enabled, int action) {
  fence_.setPoints(pts);
  fence_enabled_ = enabled && fence_.valid();
  fence_action_ = action;
  fence_uploaded_ = false;  // 恢复后等 PX4 连接上自动重传
}

void BridgeApp::begin() {
  registerCommand("ping", [](JsonObject, JsonObject resp) {
    resp["pong"] = true;
    return true;
  });

  // ToF 测速标定表（只读参考）：稳定油门下的实测车速按 ESC 偏移分箱
  registerCommand("speed.cal", [this](JsonObject, JsonObject resp) {
    resp["samples"] = speed_cal_.samples();
    resp["last"] = speed_cal_.lastSpeed();
    JsonArray arr = resp["bins"].to<JsonArray>();
    for (int i = 0; i < SpeedCal::kBins; i++) {
      const SpeedCal::Bin& b = speed_cal_.bin(i);
      if (!b.n) continue;
      int off = SpeedCal::offsetAt(i);
      JsonObject o = arr.add<JsonObject>();
      o["off"] = off;
      o["esc"] = static_cast<int>(deps_.params->get().pwm_esc_mid) + off;
      o["speed"] = b.speed_mps;
      o["n"] = b.n;
    }
    return true;
  });

  registerCommand("speed.clear", [this](JsonObject, JsonObject resp) {
    speed_cal_.clear();
    if (event_log_) event_log_("{\"event\":\"spd.clear\"}");
    resp["cleared"] = true;
    return true;
  });

  registerCommand("param.get", [this](JsonObject data, JsonObject resp) {
    const char* name = data["name"] | "";
    if (name[0]) {
      double v;
      if (deps_.params->getByName(name, v)) {
        resp[name] = v;
        return true;
      }
      if (deps_.mav->available() && deps_.mav->getParam(name, v)) {
        resp[name] = v;
        return true;
      }
      return false;
    }
    size_t n = 0;
    const ParamDef* defs = ParamStore::defs(n);
    JsonObject ps = resp["params"].to<JsonObject>();
    for (size_t i = 0; i < n; i++) {
      double v;
      deps_.params->getByName(defs[i].name, v);
      ps[defs[i].name] = v;
    }
    if (deps_.mav->available()) {
      for (const auto& kv : deps_.mav->cachedParams()) ps[kv.first] = kv.second;
    }
    return true;
  });

  registerCommand("param.set", [this](JsonObject data, JsonObject resp) {
    const char* name = data["name"] | "";
    double value = data["value"] | 0.0;
    if (deps_.params->setByName(name, value)) {
      // NVS commit 会阻塞数十 ms：连续调参时延后到停止修改后统一落盘
      params_dirty_ = true;
      params_dirty_ms_ = deps_.clock->millis();
      resp["name"] = name;
      resp["value"] = value;
      emitParamEvent(name, value, false);
      return true;
    }
    if (deps_.mav->available() && deps_.mav->setParam(name, value)) {
      resp["name"] = name;
      resp["value"] = value;
      emitParamEvent(name, value, true);
      return true;
    }
    return false;
  });

  registerCommand("gimbal.set", [this](JsonObject data, JsonObject resp) {
    float pan = data["pan"] | 0.0f;
    float tilt = data["tilt"] | 0.0f;
    aux_.setGimbal(pan, tilt);
    resp["pan"] = aux_.pan();
    resp["tilt"] = aux_.tilt();
    return true;
  });
  registerCommand("gimbal.center", [this](JsonObject, JsonObject resp) {
    aux_.centerGimbal();
    resp["pan"] = 0.0f;
    resp["tilt"] = 0.0f;
    return true;
  });
  registerCommand("lights.set", [this](JsonObject data, JsonObject resp) {
    bool f = data["front"] | false;
    bool r = data["rear"] | false;
    aux_.setLights(f, r);
    resp["front"] = f;
    resp["rear"] = r;
    return true;
  });

  // 手机虚拟摇杆 → 混合器（500ms 心跳超时由 mixer 判定）；物理遥控夺权
  registerCommand("drive.manual", [this](JsonObject data, JsonObject) {
    float thr = data["throttle"] | 0.0f;
    float steer = data["steer"] | 0.0f;
    mixer_.setManual(thr, steer, deps_.clock->millis());
    return true;
  });

  // 手机接管：开启后完全屏蔽物理遥控（PPM 无信号仍出默认帧也能用），
  // 直到手机显式发 on:false；重启后默认回到物理遥控优先。
  registerCommand("rc.takeover", [this](JsonObject data, JsonObject resp) {
    if (!data["on"].is<bool>()) {
      resp["error"] = "need_on";
      return false;
    }
    const bool on = data["on"].as<bool>();
    mixer_.setPhoneTakeover(on);
    if (on && deps_.mav->available()) deps_.mav->enterManual();
    resp["on"] = on;
    return true;
  });

  // ---- PX4 命令（M1=Null → not_available；M2 经 IMavlinkBridge 实现）----
  registerCommand("route.upload", [this](JsonObject data, JsonObject resp) {
    if (!deps_.mav->available()) return px4Unavailable(resp);
    const char* coord = data["coordinate"] | "gcj02";
    JsonArray pts = data["points"].as<JsonArray>();
    if (pts.isNull() || pts.size() < 2) {
      resp["error"] = "need_2_points";
      return false;
    }
    std::vector<BridgeGeo> wgs;
    for (JsonObject p : pts) {
      GeoPoint g{p["lat"] | 0.0, p["lon"] | 0.0};
      if (strcmp(coord, "gcj02") == 0) g = gcjToWgs(g);
      if (!std::isfinite(g.lat) || !std::isfinite(g.lon) ||
          g.lat < -90.0 || g.lat > 90.0 || g.lon < -180.0 || g.lon > 180.0 ||
          (std::fabs(g.lat) < 1e-7 && std::fabs(g.lon) < 1e-7)) {
        resp["error"] = "invalid_point";
        return false;
      }
      wgs.push_back({g.lat, g.lon});
    }
    const bool auto_start = data["auto_start"] | false;
    stopTrick("route_upload");
    bool ok = deps_.mav->uploadRoute(wgs, auto_start);
    if (ok) route_ = wgs;
    resp["count"] = wgs.size();
    resp["auto_start"] = auto_start;
    return ok;
  });
  registerCommand("route.get", [this](JsonObject, JsonObject resp) {
    JsonArray arr = resp["points"].to<JsonArray>();
    for (const auto& p : route_) {
      JsonObject jp = arr.add<JsonObject>();
      jp["lat"] = p.lat;
      jp["lon"] = p.lon;
    }
    resp["count"] = route_.size();
    resp["coordinate"] = "wgs84";
    return true;
  });
  registerCommand("route.retrace", [this](JsonObject, JsonObject resp) {
    if (!deps_.mav->available()) return px4Unavailable(resp);
    std::vector<GeoPoint> rev = trail_.reversed();
    if (rev.size() < 2) {
      resp["error"] = "trail_too_short";
      return false;
    }
    std::vector<BridgeGeo> wgs;
    wgs.reserve(rev.size());
    for (const auto& g : rev) wgs.push_back({g.lat, g.lon});
    stopTrick("route_retrace");
    bool ok = deps_.mav->uploadRoute(wgs, true);  // ACK 后自动 MISSION_START
    if (ok) route_ = wgs;
    resp["count"] = wgs.size();
    resp["auto_start"] = true;
    return ok;
  });
  registerCommand("trail.clear", [this](JsonObject, JsonObject resp) {
    trail_.clear();
    resp["cleared"] = true;
    return true;
  });
  registerCommand("fence.set", [this](JsonObject data, JsonObject resp) {
    const char* coord = data["coordinate"] | "gcj02";
    JsonArray pts = data["points"].as<JsonArray>();
    std::vector<GeoPoint> wgs;
    for (JsonObject p : pts) {
      GeoPoint g{p["lat"] | 0.0, p["lon"] | 0.0};
      if (strcmp(coord, "gcj02") == 0) g = gcjToWgs(g);
      wgs.push_back(g);
    }
    if (wgs.size() < 3) {
      resp["error"] = "need_3_points";
      return false;
    }
    fence_.setPoints(wgs);
    fence_enabled_ = true;
    fence_action_ = data["action"] | 2;
    fence_uploaded_ = false;
    if (fence_saver_) fence_saver_();
    bool up = deps_.mav->available() && deps_.mav->uploadFence(fenceAsBridge(), fence_action_);
    if (up) fence_uploaded_ = true;
    resp["count"] = wgs.size();
    resp["action"] = fence_action_;
    resp["uploaded"] = up;  // false=PX4 未连接，恢复连接后自动重传
    return true;
  });
  registerCommand("fence.get", [this](JsonObject, JsonObject resp) {
    resp["enabled"] = fence_enabled_;
    resp["action"] = fence_action_;
    resp["uploaded"] = fence_uploaded_;
    resp["coordinate"] = "wgs84";
    JsonArray arr = resp["points"].to<JsonArray>();
    for (const auto& p : fence_.points()) {
      JsonObject jp = arr.add<JsonObject>();
      jp["lat"] = p.lat;
      jp["lon"] = p.lon;
    }
    return true;
  });
  registerCommand("fence.upload", [this](JsonObject, JsonObject resp) {
    if (!fence_enabled_ || !fence_.valid()) {
      resp["error"] = "no_fence";
      return false;
    }
    if (!deps_.mav->available()) return px4Unavailable(resp);
    bool ok = deps_.mav->uploadFence(fenceAsBridge(), fence_action_);
    if (ok) fence_uploaded_ = true;
    resp["uploaded"] = ok;
    resp["count"] = fence_.points().size();
    return ok;
  });
  registerCommand("fence.clear", [this](JsonObject, JsonObject resp) {
    fence_.clear();
    fence_enabled_ = false;
    fence_uploaded_ = false;
    fence_action_ = 2;
    if (fence_saver_) fence_saver_();
    if (deps_.mav->available()) deps_.mav->setParam("GF_ACTION", 0);
    resp["cleared"] = true;
    return true;
  });
  registerCommand("route.start", [this](JsonObject, JsonObject resp) {
    if (!deps_.mav->available()) return px4Unavailable(resp);
    stopTrick("route_start");
    bool ok = deps_.mav->startRoute();
    if (!ok) resp["error"] = "uploading_or_not_ready";
    return ok;
  });
  registerCommand("route.stop", [this](JsonObject, JsonObject resp) {
    if (!deps_.mav->available()) return px4Unavailable(resp);
    stopTrick("route_stop");
    return deps_.mav->stopRoute();
  });
  registerCommand("rth.start", [this](JsonObject, JsonObject resp) {
    if (!deps_.mav->available()) return px4Unavailable(resp);
    stopTrick("rth");
    return deps_.mav->startRth();
  });
  registerCommand("follow.start", [this](JsonObject, JsonObject resp) {
    if (!deps_.mav->available()) return px4Unavailable(resp);
    stopTrick("follow");
    bool ok = deps_.mav->startFollow();
    resp["follow"] = ok;
    return ok;
  });
  registerCommand("follow.stop", [this](JsonObject, JsonObject resp) {
    if (!deps_.mav->available()) return px4Unavailable(resp);
    deps_.mav->stopFollow();
    resp["follow"] = false;
    return true;
  });
  registerCommand("follow.pos", [this](JsonObject data, JsonObject resp) {
    if (!deps_.mav->available()) return px4Unavailable(resp);
    const char* coord = data["coordinate"] | "gcj02";
    GeoPoint g{data["lat"] | 0.0, data["lon"] | 0.0};
    if (strcmp(coord, "gcj02") == 0) g = gcjToWgs(g);
    bool ok = deps_.mav->followPos(g.lat, g.lon);
    resp["follow"] = ok;
    return ok;
  });
  registerCommand("trick.play", [this](JsonObject data, JsonObject resp) {
    if (!deps_.mav->available()) return px4Unavailable(resp);
    const TrickId id = trickFromName(data["id"] | "");
    if (id == TrickId::NONE) {
      resp["error"] = "unknown_trick";
      return false;
    }
    if (!deps_.mav->state().armed) {
      resp["error"] = "not_armed";
      return false;
    }
    stopTrick("restart");
    deps_.mav->enterManual();  // 玩法经手动通道下发，AUTO 下 RC override 会被忽略
    const uint32_t now = deps_.clock->millis();
    trick_.start(id, now);
    trick_id_ = id;
    trick_active_ = true;
    trick_stop_req_ = false;
    bool done = false;
    DriveCmd c = trick_.tick(now, 0.0, false, done);
    trick_throttle_ = c.throttle;
    trick_steer_ = c.steer;
    resp["id"] = trickName(id);
    return true;
  });
  registerCommand("trick.stop", [this](JsonObject, JsonObject resp) {
    stopTrick("user");
    resp["id"] = "";
    return true;
  });
  registerCommand("mag.cal.start", [this](JsonObject, JsonObject resp) {
    return px4Unavailable(resp);
  });
  registerCommand("mag.cal.stop", [this](JsonObject, JsonObject resp) {
    return px4Unavailable(resp);
  });
  registerCommand("px4.arm", [this](JsonObject data, JsonObject resp) {
    if (!deps_.mav->available()) return px4Unavailable(resp);
    bool force = data["force"] | false;
    stopTrick("arm");
    deps_.mav->enterManual();  // 先切手动：烧录/断链后锁存的 failsafe 模式会忽略手动量
    return deps_.mav->arm(force);
  });
  registerCommand("px4.disarm", [this](JsonObject, JsonObject resp) {
    if (!deps_.mav->available()) return px4Unavailable(resp);
    stopTrick("disarm");
    return deps_.mav->disarm();
  });
  registerCommand("px4.manual", [this](JsonObject, JsonObject resp) {
    if (!deps_.mav->available()) return px4Unavailable(resp);
    stopTrick("manual");
    deps_.mav->enterManual();
    resp["mode"] = "MANUAL";
    return true;
  });
  registerCommand("px4.status", [this](JsonObject, JsonObject resp) {
    if (!deps_.mav->available()) return px4Unavailable(resp);
    const Px4State& px = deps_.mav->state();
    resp["connected"] = true;
    resp["armed"] = px.armed;
    resp["mode"] = px4ModeStr(px.custom_mode);
    resp["px4_state"] = px.system_status;
    resp["gps_fix"] = px.gps_fix;
    resp["sats"] = px.sats;
    resp["sensors_health"] = px.sensors_health;
    resp["batt_v"] = px.batt_v;
    resp["batt_pct"] = px.batt_pct;
    return true;
  });
}

void BridgeApp::handle(const std::string& text) {
  JsonDocument doc;
  if (deserializeJson(doc, text)) {
    deps_.link->send(R"({"ok":false,"error":"bad json"})");
    return;
  }
  const char* cmd = doc["cmd"] | "";
  JsonDocument resp;
  resp["cmd"] = cmd;
  resp["seq"] = doc["seq"] | 0;
  JsonObject rd = resp["data"].to<JsonObject>();
  auto it = handlers_.find(cmd);
  bool ok = false;
  if (it != handlers_.end()) {
    ok = it->second(doc["data"].as<JsonObject>(), rd);
  } else {
    resp["error"] = "unknown cmd";
  }
  resp["ok"] = ok;
  std::string out;
  serializeJson(resp, out);
  deps_.link->send(out);
}

void BridgeApp::tick() {
  std::string msg;
  while (deps_.link->receive(msg)) handle(msg);
  deps_.mav->tick();

  const Px4State& px = deps_.mav->state();
  const bool avail = deps_.mav->available();
  const uint32_t now = deps_.clock->millis();

  if (trick_stop_req_) {
    trick_stop_req_ = false;
    stopTrick("rc");
  }
  if (trick_active_) {
    if (!avail || !px.armed) {
      stopTrick(!avail ? "px4_lost" : "disarmed");
    } else {
      bool done = false;
      DriveCmd c = trick_.tick(now, 0.0, false, done);
      trick_throttle_ = c.throttle;
      trick_steer_ = c.steer;
      const Params& p = deps_.params->get();
      const bool front_near =
          p.tof_enable && front_mm_ > 0 && front_mm_ <= p.tof_stop_mm;
      const bool rear_near =
          p.tof_enable && rear_mm_ > 0 && rear_mm_ <= p.tof_stop_mm;
      if ((c.throttle > 0.02f && front_near) ||
          (c.throttle < -0.02f && rear_near)) {
        stopTrick("obstacle");
      } else if (done) {
        stopTrick("done");
      }
    }
  }

  trail_.update(now, px.lat, px.lon, avail && px.armed,
                avail && px.gps_valid);

  // 围栏在 PX4 重启后会丢（dataman 默认 RAM）；本地有围栏但未上传/重连时自动重传
  if (avail && fence_enabled_ && fence_.valid() &&
      (!fence_uploaded_ || !mav_was_available_) &&
      deps_.clock->millis() - fence_retry_ms_ >= 3000) {
    fence_retry_ms_ = deps_.clock->millis();
    fence_uploaded_ = deps_.mav->uploadFence(fenceAsBridge(), fence_action_);
  }
  mav_was_available_ = avail;

  if (params_dirty_ && deps_.clock->millis() - params_dirty_ms_ >= 1200) {
    deps_.params->save();
    params_dirty_ = false;
  }
}

void BridgeApp::sendTelemetry(const MixResult& mix, const AuxController::Output& aux) {
  const Px4State& px = deps_.mav->state();
  bool pxok = deps_.mav->available();
  const uint32_t now = deps_.clock->millis();
  const bool att_ok =
      pxok && px.attitude_ms != 0 && now - px.attitude_ms <= 300;
  constexpr float kRadToDeg = 57.29578f;
  JsonDocument d;
  d["cmd"] = "telemetry";
  JsonObject t = d["data"].to<JsonObject>();
  t["t_ms"] = now;
  t["mode"] = mix.failsafe ? "FAILSAFE" : (pxok ? px4ModeStr(px.custom_mode) : "MANUAL");
  t["lat"] = pxok ? px.lat : 0.0;
  t["lon"] = pxok ? px.lon : 0.0;
  t["heading_deg"] = pxok ? px.heading_deg : 0.0;
  t["speed"] = pxok ? px.speed_mps : 0.0;
  t["esc_us"] = mix.esc_us;
  t["steer_us"] = mix.steer_us;
  t["steer_cmd_us"] = mix.steer_cmd_us;
  t["steer_trim"] = static_cast<int>(mix.steer_us) - static_cast<int>(mix.steer_cmd_us);
  t["assist_on"] = deps_.params->get().assist_enable != 0;
  t["assist_active"] = mix.assist_active;
  t["assist_trim"] = mix.assist_trim_us;
  t["assist_src"] = mix.assist_src;
  t["assist_heading_deg"] = mix.assist_heading_deg;
  t["assist_rate"] = mix.assist_rate * kRadToDeg;
  t["steer_angle_deg"] = mix.steer_angle_deg;
  t["steer_angle_valid"] = mix.steer_angle_valid;
  t["steer_cal_valid"] = mix.steer_cal_valid;
  t["steer_cal_mode"] = mix.steer_cal_mode;
  t["steer_cl_enable"] = deps_.params->get().steer_cl_enable != 0;
  t["steer_cl_active"] = mix.steer_cl_active;
  t["steer_cl_trim"] = mix.steer_cl_trim_us;
  t["steer_raw"] = sensors_.steer_raw;
  t["as5600_ok"] = sensors_.as5600_ok;
  t["as5600_md"] = (sensors_.as5600_status & 0x20) != 0;
  t["as5600_ml"] = (sensors_.as5600_status & 0x10) != 0;
  t["as5600_mh"] = (sensors_.as5600_status & 0x08) != 0;
  t["as5600_err"] = sensors_.as5600_err;
  t["imu_ok"] = sensors_.imu_ok;
  t["imu_yaw_deg"] = sensors_.imu_yaw * kRadToDeg;
  t["imu_rate"] = sensors_.imu_yaw_rate * kRadToDeg;
  t["imu_cal"] = sensors_.imu_cal_state;
  t["imu_proto"] = sensors_.imu_proto;
  t["imu_rx"] = sensors_.imu_rx;
  t["imu_err"] = sensors_.imu_err;
  t["px4_att_ok"] = att_ok;
  t["px4_yaw_deg"] = att_ok ? px.yaw_rad * kRadToDeg : 0.0f;
  t["px4_yaw_rate"] = att_ok ? px.yaw_rate_rps * kRadToDeg : 0.0f;
  t["px4_roll_deg"] = att_ok ? px.roll_rad * kRadToDeg : 0.0f;
  t["px4_pitch_deg"] = att_ok ? px.pitch_rad * kRadToDeg : 0.0f;
  t["front_mm"] = front_mm_;
  t["rear_mm"] = rear_mm_;
  t["pan_us"] = aux.pan_us;
  t["tilt_us"] = aux.tilt_us;
  t["light_f"] = aux.front;
  t["light_r"] = aux.rear;
  t["turn_l"] = aux.turn_left;
  t["turn_r"] = aux.turn_right;
  t["batt"] = px.batt_pct;
  t["batt_v"] = pxok ? px.batt_v : 0.0;
  t["esc_ok"] = esc_ok_;
  t["esc_v"] = esc_ok_ ? esc_v_ : 0.0f;
  t["esc_erpm"] = esc_ok_ ? esc_erpm_ : 0;
  t["esc_temp"] = esc_ok_ ? esc_t1_ : 0.0f;
  t["esc_temp2"] = esc_ok_ ? esc_t2_ : 0.0f;
  t["esc_dir"] = esc_ok_ ? esc_dir_ : 0.0f;
  bool fence_active = fence_enabled_ && fence_.valid();
  bool fence_out = false;
  if (fence_active && pxok && px.lat != 0 && px.lon != 0) {
    fence_out = !fence_.contains(px.lat, px.lon);
  }
  t["fence"] = fence_out;
  t["fence_active"] = fence_active;
  t["fence_out"] = fence_out;
  t["trail_pts"] = trail_.size();
  t["stall"] = false;
  t["roll"] = false;
  t["home_m"] = 0.0;
  t["tilt_deg"] = 0.0;
  t["gps_valid"] = pxok ? px.gps_valid : false;
  t["sats"] = px.sats;
  t["nav_active"] = pxok && (px.custom_mode >> 16 & 0xFF) == 4;
  t["follow"] = pxok && (px.custom_mode >> 16 & 0xFF) == 6;
  t["trick"] = trick_active_ ? trickName(trick_id_) : "";
  t["rc_priority"] = mix.rc_priority;
  t["rc_takeover"] = mixer_.phoneTakeover();
  t["mag_cal"] = -1.0f;
  t["armed"] = pxok ? px.armed : !mix.failsafe;
  t["px4_state"] = px.system_status;
  t["px4_sensors"] = px.sensors_health;
  std::string s;
  serializeJson(d, s);
  deps_.link->sendLowPriority(s);
}

}  // namespace rc