#include "app/protocol.h"

#include <cmath>
#include <cstring>

#include "core/nav/coords.h"

namespace rc {

Protocol::Protocol(const Deps& deps) : deps_(deps) { registerBuiltins(); }

void Protocol::registerBuiltins() {
  registerCommand("ping", [](JsonObject, JsonObject resp) {
    resp["pong"] = true;
    return true;
  });

  registerCommand("param.get", [this](JsonObject data, JsonObject resp) {
    const char* name = data["name"] | "";
    if (name[0]) {
      double v;
      if (!deps_.params->getByName(name, v)) return false;
      resp[name] = v;
      return true;
    }
    size_t n = 0;
    const ParamDef* defs = ParamStore::defs(n);
    JsonObject ps = resp["params"].to<JsonObject>();
    for (size_t i = 0; i < n; i++) {
      double v;
      deps_.params->getByName(defs[i].name, v);
      ps[defs[i].name] = v;
    }
    return true;
  });

  registerCommand("param.set", [this](JsonObject data, JsonObject resp) {
    const char* name = data["name"] | "";
    double value = data["value"] | 0.0;
    if (!deps_.params->setByName(name, value)) return false;
    deps_.params->save();
    resp["name"] = name;
    resp["value"] = value;
    return true;
  });

  registerCommand("mag.cal.start", [this](JsonObject, JsonObject resp) {
    deps_.nav->calStart();
    resp["state"] = "running";
    return true;
  });

  registerCommand("mag.cal.stop", [this](JsonObject, JsonObject resp) {
    deps_.nav->calStop();
    resp["state"] = "idle";
    return true;
  });

  registerCommand("debug.nav", [this](JsonObject, JsonObject resp) {
    resp["active"] = deps_.nav->active();
    resp["finished"] = deps_.nav->finished();
    resp["throttle"] = deps_.nav->throttle();
    resp["steer"] = deps_.nav->steer();
    Pose p = deps_.nav->pose();
    resp["x"] = p.x;
    resp["y"] = p.y;
    resp["h"] = p.heading;
    resp["speed"] = p.speed;
    resp["path_n"] = static_cast<int>(deps_.nav->path().size());
    resp["mode"] = modeName(deps_.app->mode());
    const RcFrame& rf = deps_.app->rcFrame();
    resp["rc_valid"] = rf.valid;
    resp["rc_thr"] = rf.throttle_us;
    resp["rc_age"] = deps_.clock->millis() - rf.time_ms;
    resp["requested"] = modeName(deps_.app->requestedMode());
    return true;
  });

  registerCommand("route.get", [this](JsonObject, JsonObject resp) {
    JsonArray arr = resp["path"].to<JsonArray>();
    for (const auto& p : deps_.nav->path()) {
      JsonObject jp = arr.add<JsonObject>();
      jp["x"] = p.x;
      jp["y"] = p.y;
    }
    return true;
  });

  registerCommand("route.upload", [this](JsonObject data, JsonObject resp) {
    const char* coord = data["coordinate"] | "gcj02";
    std::vector<GeoPoint> wgs;
    JsonArray pts = data["points"].as<JsonArray>();
    for (JsonObject p : pts) {
      GeoPoint g{p["lat"] | 0.0, p["lon"] | 0.0};
      if (strcmp(coord, "gcj02") == 0) g = gcjToWgs(g);
      wgs.push_back(g);
    }
    bool ok = deps_.nav->uploadRoute(wgs);
    resp["count"] = wgs.size();
    return ok;
  });

  registerCommand("route.start", [this](JsonObject, JsonObject) {
    if (deps_.nav->path().size() < 2) return false;
    deps_.nav->start();
    deps_.app->requestMode(Mode::AUTO);
    return true;
  });

  registerCommand("route.stop", [this](JsonObject, JsonObject) {
    deps_.nav->stop();
    deps_.app->requestMode(Mode::MANUAL);
    return true;
  });

  registerCommand("rth.start", [this](JsonObject, JsonObject) {
    deps_.nav->startRth();
    deps_.app->requestMode(Mode::RTH);
    return deps_.nav->active();
  });

  registerCommand("follow.start", [this](JsonObject, JsonObject resp) {
    deps_.nav->startFollow();
    deps_.app->requestMode(Mode::AUTO);
    resp["follow"] = true;
    return true;
  });

  registerCommand("follow.stop", [this](JsonObject, JsonObject resp) {
    deps_.nav->stopFollow();
    deps_.app->requestMode(Mode::MANUAL);
    resp["follow"] = false;
    return true;
  });

  // 手机自身位置（跟随目标）；coordinate 默认 gcj02，安卓原生 GPS 传 wgs84
  registerCommand("follow.pos", [this](JsonObject data, JsonObject resp) {
    const char* coord = data["coordinate"] | "gcj02";
    GeoPoint g{data["lat"] | 0.0, data["lon"] | 0.0};
    if (strcmp(coord, "gcj02") == 0) g = gcjToWgs(g);
    deps_.nav->setFollowTarget(g.lat, g.lon);
    resp["follow"] = deps_.nav->followActive();
    return deps_.nav->frame().valid();
  });

  // 一键玩法：开环动作序列，不依赖 GPS（遥控夺权/断连/停止均取消）
  registerCommand("trick.play", [this](JsonObject data, JsonObject resp) {
    TrickId id = trickFromName(data["id"] | "");
    if (id == TrickId::NONE) return false;
    deps_.nav->startTrick(id);
    deps_.app->requestMode(Mode::AUTO);
    resp["id"] = trickName(id);
    return true;
  });
  registerCommand("trick.stop", [this](JsonObject, JsonObject) {
    deps_.nav->stopTrick();
    deps_.app->requestMode(Mode::MANUAL);
    return true;
  });

  // 摄像头云台：归一化 [-1,1]，保持位置（无心跳超时）
  registerCommand("gimbal.set", [this](JsonObject data, JsonObject resp) {
    float pan = data["pan"] | 0.0f;
    float tilt = data["tilt"] | 0.0f;
    deps_.app->aux().setGimbal(pan, tilt);
    resp["pan"] = deps_.app->aux().pan();
    resp["tilt"] = deps_.app->aux().tilt();
    return true;
  });

  registerCommand("gimbal.center", [this](JsonObject, JsonObject resp) {
    deps_.app->aux().centerGimbal();
    resp["pan"] = 0.0f;
    resp["tilt"] = 0.0f;
    return true;
  });

  registerCommand("lights.set", [this](JsonObject data, JsonObject resp) {
    bool f = data["front"] | false;
    bool r = data["rear"] | false;
    deps_.app->aux().setLights(f, r);
    resp["front"] = f;
    resp["rear"] = r;
    return true;
  });

  // 手机虚拟摇杆：500ms 心跳超时自动归零（安全）
  registerCommand("drive.manual", [this](JsonObject data, JsonObject) {
    float thr = data["throttle"] | 0.0f;
    float steer = data["steer"] | 0.0f;
    thr = std::max(-1.0f, std::min(1.0f, thr));
    steer = std::max(-1.0f, std::min(1.0f, steer));
    deps_.nav->stop();
    deps_.app->requestMode(Mode::AUTO);
    deps_.app->setInternalThrottle(thr);
    deps_.app->setInternalSteer(steer);
    manual_ = true;
    last_manual_ms_ = deps_.clock->millis();
    return true;
  });
}

void Protocol::handle(const std::string& text) {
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

void Protocol::tick() {
  std::string msg;
  while (deps_.link->receive(msg)) handle(msg);

  if (manual_ &&
      deps_.clock->millis() - last_manual_ms_ > 500) {
    deps_.app->setInternalThrottle(0);
    deps_.app->setInternalSteer(0);
    manual_ = false;
  }

  bool fin = deps_.nav->finished();
  if (fin && !finished_seen_) {
    deps_.app->buzzer().event(BuzzerController::Beep::TRIPLE);
    JsonDocument ev;
    TrickId tid = deps_.nav->trickId();
    if (tid != TrickId::NONE) {
      ev["event"] = "trick.done";
      ev["data"]["id"] = trickName(tid);
    } else {
      ev["event"] = "route.finished";
    }
    std::string out;
    serializeJson(ev, out);
    deps_.link->send(out);
  }
  finished_seen_ = fin;

  int bs = static_cast<int>(deps_.app->batteryState());
  if (bs != batt_seen_) {
    if (bs != 0) {  // UNKNOWN 不推送
      JsonDocument ev;
      ev["event"] = "batt";
      JsonObject d = ev["data"].to<JsonObject>();
      d["state"] = bs == 3 ? "crit" : bs == 2 ? "low" : "ok";
      d["volts"] = deps_.app->batteryVolts();
      std::string out;
      serializeJson(ev, out);
      deps_.link->send(out);
    }
    batt_seen_ = bs;
  }

  int ss = (deps_.app->fenceActive() ? 1 : 0) |
           (deps_.app->stallActive() ? 2 : 0) |
           (deps_.app->rollActive() ? 4 : 0);
  if (ss != safety_seen_) {
    JsonDocument ev;
    ev["event"] = "safety";
    JsonObject d = ev["data"].to<JsonObject>();
    d["fence"] = deps_.app->fenceActive();
    d["stall"] = deps_.app->stallActive();
    d["roll"] = deps_.app->rollActive();
    std::string out;
    serializeJson(ev, out);
    deps_.link->send(out);
    safety_seen_ = ss;
  }

  float off[2], sc[2];
  if (deps_.nav->takeCalEvent(off, sc)) {
    deps_.app->buzzer().event(BuzzerController::Beep::SINGLE);
    JsonDocument ev;
    ev["event"] = "mag.cal";
    JsonObject d = ev["data"].to<JsonObject>();
    d["state"] = "done";
    JsonArray o = d["off"].to<JsonArray>();
    o.add(off[0]);
    o.add(off[1]);
    JsonArray s = d["scale"].to<JsonArray>();
    s.add(sc[0]);
    s.add(sc[1]);
    std::string out;
    serializeJson(ev, out);
    deps_.link->send(out);
  }
}

void Protocol::sendTelemetry() {
  JsonDocument d;
  d["cmd"] = "telemetry";
  JsonObject t = d["data"].to<JsonObject>();
  t["t_ms"] = deps_.clock->millis();
  t["mode"] = modeName(deps_.app->mode());
  Pose pose = deps_.nav->pose();
  if (deps_.nav->frame().valid()) {
    GeoPoint g = deps_.nav->frame().toGlobal(pose.x, pose.y);
    t["lat"] = g.lat;
    t["lon"] = g.lon;
  } else {
    t["lat"] = 0.0;
    t["lon"] = 0.0;
  }
  t["heading_deg"] = deps_.nav->heading() * 180.0 / M_PI;
  t["speed"] = pose.speed;
  PwmCommand out = deps_.app->lastOutput();
  t["esc_us"] = out.esc_us;
  t["steer_us"] = out.steer_us;
  t["pan_us"] = out.pan_us;
  t["tilt_us"] = out.tilt_us;
  t["light_f"] = out.light_front;
  t["light_r"] = out.light_rear;
  t["turn_l"] = out.turn_left;
  t["turn_r"] = out.turn_right;
  int bs = static_cast<int>(deps_.app->batteryState());
  t["batt"] = bs == 0 ? -1 : bs - 1;  // -1未知 0正常 1低压 2临界
  t["batt_v"] = deps_.app->batteryVolts();
  t["fence"] = deps_.app->fenceActive();
  t["stall"] = deps_.app->stallActive();
  t["roll"] = deps_.app->rollActive();
  t["home_m"] = deps_.app->homeDist();
  t["tilt_deg"] = deps_.app->tiltDeg();
  const GpsFix& f = deps_.app->gpsFix();
  t["gps_valid"] = f.valid;
  t["sats"] = f.sats;
  t["nav_active"] = deps_.nav->active();
  t["follow"] = deps_.nav->followActive();
  t["trick"] = deps_.nav->trickActive() ? trickName(deps_.nav->trickId()) : "";
  t["mag_cal"] = deps_.nav->calRunning() ? deps_.nav->calProgress() : -1.0f;
  std::string s;
  serializeJson(d, s);
  deps_.link->send(s);
}

void Protocol::sendScan() {
  const Scan& s = deps_.nav->scan();
  if (s.time_ms == 0) return;
  JsonDocument d;
  d["event"] = "scan";
  JsonObject o = d["data"].to<JsonObject>();
  Pose p = deps_.nav->pose();
  o["x"] = p.x;
  o["y"] = p.y;
  o["h"] = p.heading;
  JsonArray bins = o["bins"].to<JsonArray>();
  for (const auto& b : s.bins) {
    JsonArray jb = bins.add<JsonArray>();
    jb.add(b.angle_rad);
    jb.add(b.dist_m);
  }
  std::string out;
  serializeJson(d, out);
  deps_.link->send(out);
}

void Protocol::sendGrid() {
  static const char* tbl =
      "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  const OccupancyGrid& g = deps_.nav->grid();
  const uint8_t* c = g.cells();
  size_t n = OccupancyGrid::N * OccupancyGrid::N;
  std::string b64;
  b64.reserve((n + 2) / 3 * 4);
  for (size_t i = 0; i < n; i += 3) {
    uint32_t v = c[i] << 16;
    if (i + 1 < n) v |= c[i + 1] << 8;
    if (i + 2 < n) v |= c[i + 2];
    b64.push_back(tbl[(v >> 18) & 63]);
    b64.push_back(tbl[(v >> 12) & 63]);
    b64.push_back(i + 1 < n ? tbl[(v >> 6) & 63] : '=');
    b64.push_back(i + 2 < n ? tbl[v & 63] : '=');
  }
  JsonDocument d;
  d["event"] = "grid";
  JsonObject o = d["data"].to<JsonObject>();
  o["n"] = OccupancyGrid::N;
  o["res"] = OccupancyGrid::RES;
  o["ox"] = OccupancyGrid::OX;
  o["oy"] = OccupancyGrid::OY;
  o["cells"] = b64;
  std::string out;
  serializeJson(d, out);
  deps_.link->send(out);
}

}  // namespace rc