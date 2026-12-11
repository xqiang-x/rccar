// M1/M2/M3 仿真验收：限速 / failsafe / 夺权 / 循迹 / 返航 / 协议
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <sys/stat.h>
#include <unistd.h>

#include <ArduinoJson.h>

#include "app/nav_controller.h"
#include "app/protocol.h"
#include "app/vehicle_app.h"
#include "core/comms/http_server.h"
#include "core/comms/dashboard.h"
#include "platform/sim/link_sim.h"
#include "platform/sim/sim_hal.h"

using namespace rc;
using namespace rc::sim;

namespace {

int g_failures = 0;

void check(bool ok, const char* msg) {
  std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", msg);
  if (!ok) g_failures++;
}

struct Harness {
  SimClock clock;
  SimStorage storage;
  ParamStore params{&storage};
  SimPwmOut pwm;
  SimRcIn rc{clock};
  BicycleModel model{params.get()};
  SimGps gps{clock, model};
  SimImu imu{clock, model};
  SimBattery batt;
  VehicleApp app{{&clock, &pwm, &rc, &gps}, params};

  void runFor(uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += 10) {
      clock.advance(10);
      gps.tick();
      imu.tick();
      ImuSample is;
      imu.read(is);
      app.onImu(is);
      app.setLocalPos(static_cast<float>(model.x), static_cast<float>(model.y),
                      gps.enabled);
      app.setBattery(batt.volts, batt.valid);
      app.controlTick();
      model.step(pwm.last, 0.01f);
    }
  }
};

// 场景 4：内部全油门指令，PWM 必须钳制在对应 GPS 状态的区间
void scenarioSpeedClamp() {
  std::printf("\n== 场景: 速度区间钳制 ==\n");
  Harness h;
  h.rc.set(1500, 1500);
  h.app.requestMode(Mode::AUTO);
  h.app.setInternalThrottle(1.0f);

  h.gps.enabled = false;  // 无定位，链路正常
  h.runFor(2000);
  std::printf("  无GPS: esc=%u us (期望<=%d)\n", h.pwm.last.esc_us,
              h.params.get().speed_nogps_pwm_max);
  check(h.pwm.last.esc_us == 1580, "无GPS全油门钳制到 1580");

  h.gps.enabled = true;
  h.runFor(2000);
  std::printf("  有GPS: esc=%u us (期望<=%d)\n", h.pwm.last.esc_us,
              h.params.get().speed_gps_pwm_max);
  check(h.pwm.last.esc_us == 1700, "有GPS全油门钳制到 1700");

  h.params.setByName("speed_gps_pwm_max", 1650);  // 模拟 WiFi 调参
  h.runFor(200);
  check(h.pwm.last.esc_us == 1650, "调参后立即生效 (1700->1650)");

  h.gps.connected = false;  // GPS 数据链路断开
  h.runFor(6000);
  std::printf("  GPS断开6s: esc=%u us (期望中位1500停车)\n", h.pwm.last.esc_us);
  check(h.pwm.last.esc_us == 1500, "GPS丢失超时后停车");
}

// 遥控信号丢失 → FAILSAFE；恢复 → 回 MANUAL
void scenarioRcFailsafe() {
  std::printf("\n== 场景: 遥控 failsafe ==\n");
  Harness h;
  h.rc.set(1700, 1600);
  h.runFor(200);
  check(h.app.mode() == Mode::MANUAL && h.pwm.last.esc_us == 1700,
        "MANUAL 遥控直通 (esc=1700)");

  h.rc.setActive(false);
  h.runFor(500);
  std::printf("  信号丢失: mode=%s esc=%u\n", modeName(h.app.mode()),
              h.pwm.last.esc_us);
  check(h.app.mode() == Mode::FAILSAFE && h.pwm.last.esc_us == 1500,
        "信号丢失 -> FAILSAFE 油门中位");

  h.rc.set(1500, 1500);
  h.rc.setActive(true);
  h.runFor(200);
  check(h.app.mode() == Mode::MANUAL, "信号恢复 -> MANUAL");
}

// AUTO 中遥控打杆 → 立即夺权
void scenarioManualOverride() {
  std::printf("\n== 场景: 人工夺权 ==\n");
  Harness h;
  h.rc.set(1500, 1500);
  h.app.requestMode(Mode::AUTO);
  h.app.setInternalThrottle(0.5f);
  h.runFor(300);
  check(h.app.mode() == Mode::AUTO, "进入 AUTO");

  h.rc.set(1800, 1500);
  h.runFor(100);
  std::printf("  打杆后: mode=%s esc=%u\n", modeName(h.app.mode()),
              h.pwm.last.esc_us);
  check(h.app.mode() == Mode::MANUAL && h.pwm.last.esc_us == 1800,
        "打杆立即夺权回 MANUAL");
}

// 手动驾驶演示：正弦转向，验证动力学模型闭环
void scenarioDriveDemo() {
  std::printf("\n== 场景: 行驶演示 (MANUAL, 正弦转向) ==\n");
  Harness h;
  h.rc.set(1650, 1500);
  double h0 = h.model.heading;
  for (int i = 0; i < 100; i++) {  // 10s
    int steer = 1500 + static_cast<int>(250 * std::sin(i * 0.1));
    h.rc.set(1650, static_cast<uint16_t>(steer));
    h.runFor(100);
    if (i % 20 == 19) {
      std::printf("  t=%4.1fs x=%6.2f y=%6.2f heading=%6.1f° v=%4.2fm/s\n",
                  h.clock.millis() / 1000.0, h.model.x, h.model.y,
                  h.model.heading * 180 / M_PI, h.model.speed);
    }
  }
  check(h.model.speed > 1.0, "车辆已加速");
  check(std::fabs(h.model.heading - h0) > 0.1, "转向改变了航向");
}

// ---------- M2: 循迹 / 返航 ----------

struct NavHarness {
  SimClock clock;
  SimStorage storage;
  ParamStore params{&storage};
  SimPwmOut pwm;
  SimRcIn rc{clock};
  BicycleModel model{params.get()};
  SimGps gps{clock, model};
  SimImu imu{clock, model};
  SimMag mag{clock, model};
  VehicleApp app{{&clock, &pwm, &rc, &gps}, params};
  NavController nav{params, clock};
  SimRange range;
  SimScan scan{clock, model};
  SimBattery batt;
  FILE* log = nullptr;

  void runFor(uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += 5) stepOnce();
  }

  void stepOnce() {
    clock.advance(5);
    step_++;
    imu.tick();
    ImuSample is;
    imu.read(is);
    nav.onImu(is);
    app.onImu(is);
    last_gyro_ = is.gyro_z_rps;
    if (step_ % 4 == 0) {
      mag.sweep = nav.calRunning();
      mag.tick();
      MagSample ms;
      mag.read(ms);
      nav.onMag(ms);
    }
    gps.tick();
    if (step_ % 20 == 0) {  // 10Hz 导航
      GpsFix f;
      gps.poll(f);
      nav.onGps(f);
      app.setBattery(batt.volts, batt.valid);
      Scan s;
      scan.read(s);
      nav.setScan(s);
      nav.tick();
      app.setTrickMode(nav.trickActive());
      Pose np = nav.pose();
      app.setLocalPos(static_cast<float>(np.x), static_cast<float>(np.y),
                      nav.frame().valid());
      if (nav.active()) {
        app.setInternalThrottle(nav.throttle());
        app.setInternalSteer(nav.steer());
      }
      if (nav.finished()) app.requestMode(Mode::MANUAL);
      if (log) {
        std::fprintf(log, "%u,%.3f,%.3f,%.2f,%.2f,%s,%u,%u\n",
                     clock.millis(), model.x, model.y,
                     model.heading * 180 / M_PI, model.speed,
                     modeName(app.mode()), pwm.last.esc_us, pwm.last.steer_us);
      }
    }
    if (step_ % 2 == 0) {  // 100Hz 控制
      RangeReading rr;
      range.read(rr);
      app.setRange(rr);
      app.setHeadingState(nav.headingValid(), nav.heading(), last_gyro_);
      app.controlTick();
      Mode cm = app.mode();
      if (cm != Mode::AUTO && cm != Mode::RTH && nav.trickActive()) nav.stopTrick();
    }
    model.step(pwm.last, 0.005f);
  }

 private:
  uint32_t step_ = 0;
  float last_gyro_ = 0;
};

std::vector<GeoPoint> uploadRect(NavHarness& h) {
  std::vector<Pt> rect{{0, 0}, {10, 0}, {10, 10}, {0, 10}, {0, 0}};
  std::vector<GeoPoint> wgs;
  for (const auto& p : rect) wgs.push_back(h.nav.frame().toGlobal(p.x, p.y));
  h.nav.uploadRoute(wgs);
  return wgs;
}

void writeRoute(const char* file, const std::vector<Pt>& path) {
  FILE* f = std::fopen(file, "w");
  if (!f) return;
  std::fprintf(f, "x,y\n");
  for (const auto& p : path) std::fprintf(f, "%.3f,%.3f\n", p.x, p.y);
  std::fclose(f);
}

// 场景 1：矩形路线循迹，横向误差 < waypoint_radius
void scenarioRouteFollow() {
  std::printf("\n== 场景: 矩形路线循迹 (10x10m) ==\n");
  mkdir("sim_out", 0755);
  NavHarness h;
  h.log = std::fopen("sim_out/traj.csv", "w");
  std::fprintf(h.log, "t_ms,x,y,heading_deg,speed,mode,esc,steer\n");
  h.rc.set(1500, 1500);
  h.runFor(1000);  // 等 GPS 定位 + 航向初始化
  check(h.nav.frame().valid(), "home 原点已建立");

  uploadRect(h);
  writeRoute("sim_out/route.csv", h.nav.path());
  h.nav.start();
  h.app.requestMode(Mode::AUTO);

  double max_err = 0;
  for (int i = 0; i < 3600 && !h.nav.finished(); i++) {
    h.runFor(50);
    double e = crossTrack({h.model.x, h.model.y}, h.nav.path());
    if (e > max_err) max_err = e;
  }
  double end_d = dist({h.model.x, h.model.y}, {0, 0});
  double h_err = wrapPi(h.nav.heading() - h.model.heading) * 180 / M_PI;
  std::printf("  用时=%.1fs 最大横向误差=%.2fm 终点距home=%.2fm 航向误差=%.1f°\n",
              h.clock.millis() / 1000.0, max_err, end_d, h_err);
  check(h.nav.finished(), "矩形路线跑完");
  check(max_err < 1.0, "横向误差 < 1m");
  check(end_d < 1.2, "终点停车精度 < 1.2m");
  check(std::fabs(h_err) < 5.0, "融合航向误差 < 5°");
  std::fclose(h.log);
}

// 场景 2：循迹中途一键返航（原路返回），回到 home ±1.2m
void scenarioRth() {
  std::printf("\n== 场景: 一键返航 (原路返回) ==\n");
  NavHarness h;
  h.log = std::fopen("sim_out/traj_rth.csv", "w");
  std::fprintf(h.log, "t_ms,x,y,heading_deg,speed,mode,esc,steer\n");
  h.rc.set(1500, 1500);
  h.runFor(1000);
  uploadRect(h);
  h.nav.start();
  h.app.requestMode(Mode::AUTO);
  for (int i = 0; i < 1200 && h.model.x < 6.0; i++) h.runFor(50);
  check(h.model.x > 6.0, "已沿第一段驶出 >6m");

  h.nav.startRth();
  h.app.requestMode(Mode::RTH);
  writeRoute("sim_out/route_rth.csv", h.nav.path());
  for (int i = 0; i < 2400 && !h.nav.finished(); i++) h.runFor(50);
  double end_d = dist({h.model.x, h.model.y}, {0, 0});
  std::printf("  返航后距home=%.2fm mode=%s\n", end_d, modeName(h.app.mode()));
  check(h.nav.finished(), "返航完成");
  check(end_d < 1.2, "回到 home ±1.2m");
  std::fclose(h.log);
}

// ---------- M3: 协议联调 ----------

// 场景: 命令注册表全命令联调（进程内回环链路）
void scenarioProtocol() {
  std::printf("\n== 场景: 协议全命令联调 ==\n");
  NavHarness h;
  QueueLink link;
  Protocol proto{{&h.params, &h.nav, &h.app, &h.clock, &link}};
  h.rc.set(1500, 1500);
  h.runFor(1000);

  auto rpc = [&](const std::string& json) {
    link.inbox.push_back(json);
    proto.tick();
    JsonDocument d;
    deserializeJson(d, link.outbox.back());
    link.outbox.clear();
    return d;
  };

  JsonDocument r = rpc(R"({"cmd":"ping","seq":1})");
  check(r["ok"] && r["seq"] == 1, "ping/seq 回显");

  r = rpc(R"({"cmd":"param.set","seq":2,"data":{"name":"speed_gps_pwm_max","value":1650}})");
  check(r["ok"], "param.set 合法值");
  r = rpc(R"({"cmd":"param.get","seq":3,"data":{"name":"speed_gps_pwm_max"}})");
  check(r["ok"] && r["data"]["speed_gps_pwm_max"] == 1650, "param.get 读回");
  r = rpc(R"({"cmd":"param.set","seq":4,"data":{"name":"speed_gps_pwm_max","value":9999}})");
  check(!r["ok"], "param.set 越界拒绝");
  r = rpc(R"({"cmd":"nosuch","seq":5})");
  check(!r["ok"], "未知命令拒绝");

  // 高德坐标(GCJ-02)上传矩形路线 → 板端转 WGS-84 → 本地路径应≈原矩形
  std::vector<Pt> rect{{0, 0}, {10, 0}, {10, 10}, {0, 10}, {0, 0}};
  JsonDocument up;
  up["cmd"] = "route.upload";
  up["seq"] = 6;
  JsonObject ud = up["data"].to<JsonObject>();
  ud["coordinate"] = "gcj02";
  JsonArray pts = ud["points"].to<JsonArray>();
  for (const auto& p : rect) {
    GeoPoint g = wgsToGcj(h.nav.frame().toGlobal(p.x, p.y));
    JsonObject jp = pts.add<JsonObject>();
    jp["lat"] = g.lat;
    jp["lon"] = g.lon;
  }
  std::string ups;
  serializeJson(up, ups);
  r = rpc(ups);
  check(r["ok"] && r["data"]["count"] == 5, "route.upload GCJ-02 转换");
  check(dist(h.nav.path()[1], {10, 0}) < 0.01, "GCJ→WGS→本地 往返精度");

  r = rpc(R"({"cmd":"route.start","seq":7})");
  h.runFor(20);  // 模式在 controlTick 仲裁生效
  check(r["ok"] && h.app.mode() == Mode::AUTO, "route.start 进入 AUTO");
  bool got_event = false;
  for (int i = 0; i < 3600 && !h.nav.finished(); i++) {
    h.runFor(50);
    proto.tick();
    for (const auto& m : link.outbox) {
      if (m.find("route.finished") != std::string::npos) got_event = true;
    }
    link.outbox.clear();
  }
  check(h.nav.finished(), "协议启动的路线跑完");
  check(got_event, "route.finished 事件推送");

  r = rpc(R"({"cmd":"route.start","seq":8})");
  h.runFor(3000);
  proto.tick();
  r = rpc(R"({"cmd":"rth.start","seq":9})");
  h.runFor(20);
  check(r["ok"] && h.app.mode() == Mode::RTH, "rth.start 进入 RTH");
  for (int i = 0; i < 2400 && !h.nav.finished(); i++) {
    h.runFor(50);
    proto.tick();
  }
  check(dist({h.model.x, h.model.y}, {0, 0}) < 1.2, "协议返航回到 home");

  r = rpc(R"({"cmd":"drive.manual","seq":10,"data":{"throttle":0.5,"steer":0}})");
  h.runFor(200);
  // 上限已被前面 param.set 改为 1650 → 0.5 映射 1575
  check(r["ok"] && h.pwm.last.esc_us == 1575, "drive.manual 摇杆生效(限速区映射)");
  h.runFor(600);  // 停发心跳
  proto.tick();
  h.runFor(20);
  check(h.pwm.last.esc_us == 1500, "摇杆心跳超时自动归零");
}

// 场景: 云台舵机 + 车灯（限速/回中/手动灯/遥测字段）
void scenarioAux() {
  std::printf("\n== 场景: 云台与车灯 ==\n");
  NavHarness h;
  QueueLink link;
  Protocol proto{{&h.params, &h.nav, &h.app, &h.clock, &link}};
  h.rc.set(1500, 1500);
  h.runFor(100);

  auto rpc = [&](const std::string& json) {
    link.inbox.push_back(json);
    proto.tick();
    JsonDocument d;
    deserializeJson(d, link.outbox.back());
    link.outbox.clear();
    return d;
  };

  JsonDocument r = rpc(R"({"cmd":"gimbal.set","seq":1,"data":{"pan":1,"tilt":-1}})");
  check(r["ok"], "gimbal.set 接受");
  h.runFor(10);
  check(h.pwm.last.pan_us > 1500 && h.pwm.last.pan_us < 1600, "云台 slew 限速(10ms<100µs)");
  h.runFor(1000);
  check(h.pwm.last.pan_us == 2000 && h.pwm.last.tilt_us == 1000, "云台到达限位");
  r = rpc(R"({"cmd":"gimbal.set","seq":2,"data":{"pan":5,"tilt":-5}})");
  h.runFor(1000);
  check(h.pwm.last.pan_us == 2000 && h.pwm.last.tilt_us == 1000, "云台超范围输入钳制");
  rpc(R"({"cmd":"gimbal.center","seq":3})");
  h.runFor(1000);
  check(h.pwm.last.pan_us == 1500 && h.pwm.last.tilt_us == 1500, "云台回中");

  rpc(R"({"cmd":"lights.set","seq":4,"data":{"front":true,"rear":false}})");
  h.runFor(20);
  check(h.pwm.last.light_front && !h.pwm.last.light_rear, "前灯手动点亮");
  rpc(R"({"cmd":"lights.set","seq":5,"data":{"front":false,"rear":true}})");
  h.runFor(20);
  check(!h.pwm.last.light_front && h.pwm.last.light_rear, "后灯手动点亮");

  proto.sendTelemetry();
  JsonDocument t;
  deserializeJson(t, link.outbox.back());
  check(t["data"]["pan_us"] == 1500 && t["data"]["light_r"] == true, "遥测含云台/车灯字段");
}

// 场景: 转向灯联动 / 电池保护 / 蜂鸣器
void scenarioSafetyExtras() {
  std::printf("\n== 场景: 转向灯/电池保护/蜂鸣器 ==\n");
  NavHarness h;
  QueueLink link;
  Protocol proto{{&h.params, &h.nav, &h.app, &h.clock, &link}};
  h.rc.set(1500, 1500);
  h.runFor(100);

  auto rpc = [&](const std::string& json) {
    link.inbox.push_back(json);
    proto.tick();
    JsonDocument d;
    deserializeJson(d, link.outbox.back());
    link.outbox.clear();
    return d;
  };

  // 右满舵 → 右转向灯闪（2s 覆盖两个相位），左不亮
  h.rc.set(1500, 1900);
  bool seen_r = false, seen_l = false;
  for (int i = 0; i < 200; i++) {
    h.runFor(10);
    seen_r |= h.pwm.last.turn_right;
    seen_l |= h.pwm.last.turn_left;
  }
  check(seen_r && !seen_l, "右舵 → 右转向灯闪烁");
  // 信号丢失 → FAILSAFE 双闪
  h.rc.setActive(false);
  seen_r = seen_l = false;
  bool buzz = false;
  for (int i = 0; i < 100; i++) {
    h.runFor(10);
    seen_r |= h.pwm.last.turn_right;
    seen_l |= h.pwm.last.turn_left;
    buzz |= h.pwm.last.buzzer;
  }
  check(h.app.mode() == Mode::FAILSAFE, "信号丢失进 FAILSAFE");
  check(seen_r && seen_l, "FAILSAFE 双闪");
 check(buzz, "进 FAILSAFE 蜂鸣器双响");
  h.rc.setActive(true);
  h.rc.set(1500, 1500);
  h.runFor(50);

  // 电池：启用采样 → 正常 → 低压 → 临界
  h.params.setByName("batt_enable", 1);
  h.batt.valid = true;
  h.batt.volts = 8.4f;
  h.runFor(100);
  check(h.app.batteryState() == BatteryGuard::State::OK, "电池正常级");
  h.batt.volts = 6.4f;  // 3.2V/单体
  h.runFor(100);
  proto.tick();
  check(h.app.batteryState() == BatteryGuard::State::LOW_VOLT, "低压判定");
  bool got_batt_ev = false;
  for (const auto& m : link.outbox)
    if (m.find("\"batt\"") != std::string::npos) got_batt_ev = true;
  check(got_batt_ev, "电池告警事件推送");
  link.outbox.clear();
  rpc(R"({"cmd":"drive.manual","seq":1,"data":{"throttle":0.5,"steer":0}})");
  h.runFor(100);
  check(h.pwm.last.esc_us == 1550, "低压自主半油门(0.5×0.5→1550)");
  h.batt.volts = 5.8f;  // 2.9V/单体
  h.runFor(100);
  check(h.app.batteryState() == BatteryGuard::State::CRIT_VOLT, "临界判定");
  h.rc.set(1800, 1500);  // 手动满油门也断
  h.runFor(50);
  check(h.pwm.last.esc_us == 1500, "临界全模式断油门");
  bool on = false, off = false;
  for (int i = 0; i < 80; i++) {
    h.runFor(10);
    on |= h.pwm.last.buzzer;
    off |= !h.pwm.last.buzzer;
  }
  check(on && off, "临界蜂鸣器循环鸣叫");
  proto.sendTelemetry();
  JsonDocument t;
  deserializeJson(t, link.outbox.back());
  check(t["data"]["batt"] == 2 && t["data"]["batt_v"] > 5.7f, "遥测电池字段");
}

// 交互模式: 真实 WebSocket 服务，供 tools/phone_sim.py 连接
int serve(uint16_t port) {
  NavHarness h;
  sim::TcpWsLink link(port);
  if (!link.ok()) {
    std::printf("bind port %u failed\n", port);
    return 1;
  }
  Protocol proto{{&h.params, &h.nav, &h.app, &h.clock, &link}};
  proto.registerCommand("sim.obstacle", [&h](JsonObject data, JsonObject resp) {
    if (data["clear"] | false) {
      h.scan.obstacles.clear();
      resp["count"] = 0;
      return true;
    }
    h.scan.obstacles.push_back({data["x"] | 0.0, data["y"] | 0.0, data["r"] | 0.5});
    resp["count"] = static_cast<int>(h.scan.obstacles.size());
    return true;
  });
  HttpServer http(8080, kDashboardHtml);
  h.rc.set(1500, 1500);
  std::printf("listening ws://0.0.0.0:%u/ws  dashboard http://0.0.0.0:8080/ (Ctrl-C quit)\n",
              port);
  uint32_t step = 0;
  for (;;) {
    auto t0 = std::chrono::steady_clock::now();
    link.poll();
    h.stepOnce();
    proto.tick();
    if (++step % 20 == 0) proto.sendTelemetry();
    if (step % 40 == 0) proto.sendScan();
    if (step % 100 == 0) proto.sendGrid();
    auto us = std::chrono::duration_cast<std::chrono::microseconds>(
                  std::chrono::steady_clock::now() - t0)
                  .count();
    if (us < 5000) usleep(5000 - us);
  }
}

// 场景: 直线保持辅助（机械中位偏差 40µs 扰动）
void scenarioStraightAssist() {
  std::printf("\n== 场景: 直线保持辅助 ==\n");
  NavHarness h;
  h.model.steer_bias_us = 40;
  h.rc.set(1650, 1500);
  h.runFor(10000);
  double hdeg = h.model.heading * 180 / M_PI;
  std::printf("  辅助开: 10s 后航向=%.2f° 横向=%.2fm\n", hdeg, h.model.x);
  check(std::fabs(hdeg) < 3.0 && std::fabs(h.model.x) < 0.8,
        "中位偏差40µs下保持直线");

  h.rc.set(1650, 1700);
  h.runFor(100);
  check(h.pwm.last.steer_us == 1700, "打杆出死区立即直通");
  h.rc.set(1650, 1500);

  h.params.setByName("assist_enable", 0);
  double h0 = h.model.heading;
  h.runFor(10000);
  double dh = std::fabs(wrapPi(h.model.heading - h0)) * 180 / M_PI;
  std::printf("  辅助关: 10s 航向漂移=%.1f°\n", dh);
  check(dh > 10.0, "关闭辅助后明显跑偏(对照)");
}

// 场景: ToF 避障（刹停 / 比例减速 / 恢复）
void scenarioObstacle() {
  std::printf("\n== 场景: ToF 避障 ==\n");
  NavHarness h;
  h.rc.set(1500, 1500);
  h.runFor(1000);
  uploadRect(h);
  h.nav.start();
  h.app.requestMode(Mode::AUTO);
  h.runFor(3000);
  uint16_t cruise = h.pwm.last.esc_us;
  check(cruise > 1500, "巡航中");

  h.range.front_mm = 300;
  h.runFor(300);
  check(h.pwm.last.esc_us == 1500, "障碍300mm 刹停");

  h.range.front_mm = 700;
  h.runFor(300);
  std::printf("  700mm: esc=%u (巡航%u)\n", h.pwm.last.esc_us, cruise);
  check(h.pwm.last.esc_us > 1500 && h.pwm.last.esc_us < cruise, "700mm 比例减速");

  h.range.front_mm = -1;
  h.runFor(500);
  check(h.pwm.last.esc_us > 1500, "障碍清除恢复巡航");
}

// 场景: 占用栅格+谷地转向动态避障（路线上放圆形障碍）
void scenarioAvoidance() {
  std::printf("\n== 场景: 动态避障 (VFH 谷地转向) ==\n");
  NavHarness h;
  h.rc.set(1500, 1500);
  h.runFor(1000);
  uploadRect(h);
  h.scan.obstacles.push_back({5.0, 0.0, 0.6});
  h.nav.start();
  h.app.requestMode(Mode::AUTO);
  double min_d = 1e9, max_dev = 0;
  for (int i = 0; i < 3600 && !h.nav.finished(); i++) {
    h.runFor(50);
    double d = std::hypot(h.model.x - 5.0, h.model.y - 0.0);
    if (d < min_d) min_d = d;
    if (h.model.x > 3 && h.model.x < 7 && std::fabs(h.model.y) < 4 &&
        std::fabs(h.model.y) > max_dev)
      max_dev = std::fabs(h.model.y);
  }
  std::printf("  距障碍最近=%.2fm 绕行横向=%.2fm\n", min_d, max_dev);
  check(h.nav.finished(), "避障后仍跑完路线");
  check(min_d > 0.75, "未碰撞障碍 (半径0.6+余量)");
  check(max_dev > 0.5, "确实绕行了");
}

// 场景: 速度感知制动 —— 高速逼近障碍必须停在碰撞前
void scenarioBraking() {
  std::printf("\n== 场景: 高速制动避撞 ==\n");
  NavHarness h;
  h.rc.set(1500, 1500);
  h.runFor(1000);
  h.params.setByName("cruise_throttle", 1.0);  // 全速区 ≈3.2m/s
  h.params.setByName("avoid_enable", 0);       // 关绕行，纯制动测试
  std::vector<GeoPoint> wgs;
  for (const auto& p : std::vector<Pt>{{0, 0}, {12, 0}})
    wgs.push_back(h.nav.frame().toGlobal(p.x, p.y));
  h.nav.uploadRoute(wgs);
  h.nav.start();
  h.app.requestMode(Mode::AUTO);
  double min_gap = 1e9;
  bool stopped = false;
  for (int i = 0; i < 1200; i++) {
    h.runFor(50);
    double gap = 8.0 - h.model.x;  // 障碍在 x=8
    h.range.front_mm = gap > 0 ? static_cast<int>(gap * 1000) : -1;
    if (gap < min_gap) min_gap = gap;
    if (i > 40 && h.model.speed < 0.05 && h.pwm.last.esc_us == 1500) {
      stopped = true;
      break;
    }
  }
  std::printf("  最近距障碍=%.2fm 停住=%d\n", min_gap, stopped);
  check(stopped, "高速逼近刹停");
  check(min_gap > 0.3, "未碰撞 (间隙>0.3m)");
  h.range.front_mm = -1;
  for (int i = 0; i < 1200 && !h.nav.finished(); i++) h.runFor(50);
  check(h.nav.finished(), "障碍清除后恢复跑完");
}

// 场景: 行程安全三件套 —— 电子围栏 / 堵转 / 翻车
void scenarioSafety2() {
  std::printf("\n== 场景: 电子围栏/堵转/翻车 ==\n");
  {
    Harness h;
    h.rc.set(1500, 1500);
    h.params.setByName("fence_enable", 1);
    h.params.setByName("fence_radius_m", 10);
    h.app.requestMode(Mode::AUTO);
    h.app.setInternalThrottle(0.5f);
    h.runFor(300);
    check(h.pwm.last.esc_us > 1500 && !h.app.fenceActive(), "围栏内正常油门");
    h.model.x = 15;  // 瞬移到围栏外
    h.runFor(100);
    check(h.app.fenceActive() && h.pwm.last.esc_us == 1500, "越界断自主油门");
    h.rc.set(1700, 1500);
    h.runFor(100);
    check(h.app.mode() == Mode::MANUAL && h.pwm.last.esc_us == 1700,
          "MANUAL 不受围栏限制(可驶回)");
    h.model.x = 5;
    h.rc.set(1500, 1500);
    h.app.requestMode(Mode::AUTO);
    h.runFor(200);
    check(!h.app.fenceActive() && h.pwm.last.esc_us > 1500, "回围栏内自动恢复");
  }
  {
    Harness h;
    h.rc.set(1500, 1500);
    h.model.blocked = true;  // 轮子卡死
    h.app.requestMode(Mode::AUTO);
    h.app.setInternalThrottle(1.0f);
    h.runFor(2500);
    check(!h.app.stallActive(), "堵转未到 3s 不误触发");
    h.runFor(1000);
    check(h.app.stallActive() && h.pwm.last.esc_us == 1500, "堵转 3s 断油门");
    h.app.setInternalThrottle(0);
    h.runFor(1200);
    check(!h.app.stallActive(), "松油门 1s 解除");
    h.app.setInternalThrottle(1.0f);
    h.runFor(100);
    check(h.pwm.last.esc_us == 1700, "解除后可再油门");
  }
  {
    Harness h;
    h.rc.set(1700, 1500);
    h.runFor(200);
    check(h.pwm.last.esc_us == 1700, "手动正常");
    h.imu.ax = 1;  // 侧翻 90°
    h.imu.az = 0;
    h.runFor(700);
    check(h.app.rollActive() && h.pwm.last.esc_us == 1500, "翻车断油门");
    h.imu.ax = 0;
    h.imu.az = 1;
    h.runFor(3500);
    check(!h.app.rollActive() && h.pwm.last.esc_us == 1700, "扶正 3s 恢复");
  }
  {
    NavHarness h;
    QueueLink link;
    Protocol proto{{&h.params, &h.nav, &h.app, &h.clock, &link}};
    h.rc.set(1500, 1500);
    h.runFor(1000);
    h.model.blocked = true;
    link.inbox.push_back(
        R"({"cmd":"drive.manual","seq":1,"data":{"throttle":1.0,"steer":0}})");
    proto.tick();
    h.runFor(3500);
    proto.tick();
    bool got_ev = false;
    for (const auto& m : link.outbox)
      if (m.find("\"safety\"") != std::string::npos &&
          m.find("\"stall\":true") != std::string::npos)
        got_ev = true;
    check(got_ev, "堵转事件推送");
    link.outbox.clear();
    proto.sendTelemetry();
    JsonDocument t;
    deserializeJson(t, link.outbox.back());
    check(t["data"]["stall"] == true && t["data"]["fence"] == false &&
              t["data"]["home_m"] >= 0,
          "遥测安全字段");
  }
}

// 场景: 跟随模式 —— 追手机目标、保持距离停住、目标移动恢复、超时停车
void scenarioFollow() {
  std::printf("\n== 场景: 跟随模式 ==\n");
  NavHarness h;
  QueueLink link;
  Protocol proto{{&h.params, &h.nav, &h.app, &h.clock, &link}};
  h.rc.set(1500, 1500);
  h.runFor(1000);
  auto rpc = [&](const std::string& json) {
    link.inbox.push_back(json);
    proto.tick();
    JsonDocument d;
    deserializeJson(d, link.outbox.back());
    link.outbox.clear();
    return d;
  };
  auto posJson = [&](double x, double y) {
    GeoPoint g = h.nav.frame().toGlobal(x, y);
    char buf[160];
    std::snprintf(buf, sizeof(buf),
                  R"({"cmd":"follow.pos","seq":9,"data":{"lat":%.7f,"lon":%.7f,"coordinate":"wgs84"}})",
                  g.lat, g.lon);
    return std::string(buf);
  };
  JsonDocument r = rpc(R"({"cmd":"follow.start","seq":1})");
  check(r["ok"] && h.nav.followActive(), "进入跟随");
  rpc(posJson(8, 0));
  for (int i = 0; i < 2000 && std::hypot(h.model.x - 8, h.model.y) > 2.05; i++) {
    if (i % 10 == 0) rpc(posJson(8, 0));  // 手机 1Hz 上报目标
    h.runFor(50);
  }
  double d1 = std::hypot(h.model.x - 8, h.model.y);
  std::printf("  距目标=%.2fm\n", d1);
  check(d1 < 2.5, "跟随到保持距离附近");
  h.runFor(500);
  check(h.pwm.last.esc_us == 1500 && h.nav.active() && h.app.mode() == Mode::AUTO,
        "停住等待且保持跟随状态");
  rpc(posJson(16, 0));
  h.runFor(500);
  check(h.pwm.last.esc_us > 1500, "目标移动恢复行驶");
  h.runFor(4000);  // 目标 3s 未刷新
  check(h.pwm.last.esc_us == 1500, "目标刷新超时停车");
  r = rpc(R"({"cmd":"follow.stop","seq":2})");
  h.runFor(100);
  check(r["ok"] && !h.nav.followActive() && h.app.mode() == Mode::MANUAL, "退出跟随");
  proto.sendTelemetry();
  JsonDocument t;
  deserializeJson(t, link.outbox.back());
  check(t["data"]["follow"] == false, "遥测跟随字段");
}

// ---------- v1.2: 一键玩法（几何时长 + 航向闭环 + 无 GPS 开环） ----------
void scenarioTrick() {
  std::printf("\n== 场景: 一键玩法 ==\n");
  auto rpc = [](Protocol& proto, QueueLink& link, const std::string& json) {
    link.inbox.push_back(json);
    proto.tick();
    JsonDocument d;
    deserializeJson(d, link.outbox.back());
    link.outbox.clear();
    return d;
  };

  // A. 前前后后：无 GPS 也能开环动作，且能倒车（绕过 SpeedMapper 倒车封锁）
  {
    NavHarness h;
    QueueLink link;
    Protocol proto{{&h.params, &h.nav, &h.app, &h.clock, &link}};
    h.rc.set(1500, 1500);
    h.gps.enabled = false;  // 无卫星定位
    h.runFor(500);
    JsonDocument r = rpc(proto, link, R"({"cmd":"trick.play","seq":1,"data":{"id":"rock"}})");
    check(r["ok"] && h.nav.trickActive(), "进入玩法 rock");
    h.runFor(60);  // 模式仲裁在 controlTick 生效
    check(h.app.mode() == Mode::AUTO, "玩法请求 AUTO");
    proto.sendTelemetry();
    JsonDocument t;
    deserializeJson(t, link.outbox.back());
    link.outbox.clear();
    check(std::string(t["data"]["trick"] | "") == "rock", "遥测玩法字段");
    int esc_min = 9999, esc_max = 0;
    double spd_max = 0;
    bool done_evt = false;
    for (int i = 0; i < 400 && h.nav.trickActive(); i++) {
      h.runFor(20);
      int e = h.pwm.last.esc_us;
      if (e < esc_min) esc_min = e;
      if (e > esc_max) esc_max = e;
      if (h.model.speed > spd_max) spd_max = h.model.speed;
      proto.tick();
      for (const auto& s : link.outbox)
        if (s.find("\"trick.done\"") != std::string::npos) done_evt = true;
      link.outbox.clear();
    }
    std::printf("  无GPS rock: esc=[%d,%d]us vmax=%.2fm/s\n", esc_min, esc_max, spd_max);
    check(esc_max > 1600, "无GPS玩法前进油门(开环绕过限速)");
    check(esc_min < 1400, "玩法倒车油门<中位(绕过倒车封锁)");
    check(spd_max > 0.2, "无GPS玩法车辆实际移动");
    check(done_evt, "玩法完成推送 trick.done");
    check(!h.nav.trickActive(), "玩法结束后退出激活");
  }

  // B. 扭一扭：左右满舵交替
  {
    NavHarness h;
    QueueLink link;
    Protocol proto{{&h.params, &h.nav, &h.app, &h.clock, &link}};
    h.rc.set(1500, 1500);
    h.runFor(300);
    rpc(proto, link, R"({"cmd":"trick.play","seq":1,"data":{"id":"wiggle"}})");
    int steer_min = 9999, steer_max = 0;
    for (int i = 0; i < 300 && h.nav.trickActive(); i++) {
      h.runFor(20);
      int s = h.pwm.last.steer_us;
      if (s < steer_min) steer_min = s;
      if (s > steer_max) steer_max = s;
      proto.tick();
      link.outbox.clear();
    }
    std::printf("  wiggle: steer=[%d,%d]us\n", steer_min, steer_max);
    check(steer_min < 1200 && steer_max > 1800, "扭一扭左右满舵交替");
  }

  // C. 掉头：航向闭环转到约 180°（几何时长兼作超时保护）
  {
    NavHarness h;
    QueueLink link;
    Protocol proto{{&h.params, &h.nav, &h.app, &h.clock, &link}};
    h.rc.set(1500, 1500);
    h.runFor(500);
    double h0 = h.model.heading;
    rpc(proto, link, R"({"cmd":"trick.play","seq":1,"data":{"id":"uturn"}})");
    for (int i = 0; i < 400 && h.nav.trickActive(); i++) {
      h.runFor(20);
      proto.tick();
      link.outbox.clear();
    }
    double dh = std::remainder(h.model.heading - h0, 2 * M_PI);
    std::printf("  uturn: 航向变化=%.1f°\n", dh * 180 / M_PI);
    check(std::fabs(dh) > 2.6, "掉头闭环转到约180°");
    check(!h.nav.trickActive(), "掉头完成退出");
  }

  // D. 安全：遥控夺权取消玩法 + trick.stop 主动退出
  {
    NavHarness h;
    QueueLink link;
    Protocol proto{{&h.params, &h.nav, &h.app, &h.clock, &link}};
    h.rc.set(1500, 1500);
    h.runFor(300);
    rpc(proto, link, R"({"cmd":"trick.play","seq":1,"data":{"id":"uturn"}})");
    h.runFor(200);
    check(h.nav.trickActive(), "玩法进行中");
    h.rc.set(1800, 1500);  // 油门打杆 >80us → 夺权
    h.runFor(100);
    check(h.app.mode() == Mode::MANUAL && !h.nav.trickActive(), "遥控夺权取消玩法");
    h.rc.set(1500, 1500);
    h.runFor(100);
    rpc(proto, link, R"({"cmd":"trick.play","seq":2,"data":{"id":"wiggle"}})");
    check(h.nav.trickActive(), "再次进入玩法");
    JsonDocument r2 = rpc(proto, link, R"({"cmd":"trick.stop","seq":3})");
    h.runFor(50);
    check(r2["ok"] && !h.nav.trickActive() && h.app.mode() == Mode::MANUAL,
          "trick.stop 退出玩法回 MANUAL");
  }
}

}  // namespace

int main(int argc, char** argv) {
  if (argc > 1 && std::string(argv[1]) == "serve") {
    uint16_t port = argc > 2 ? static_cast<uint16_t>(std::atoi(argv[2])) : 8765;
    return serve(port);
  }
  scenarioSpeedClamp();
  scenarioRcFailsafe();
  scenarioManualOverride();
  scenarioDriveDemo();
  scenarioRouteFollow();
  scenarioRth();
  scenarioProtocol();
  scenarioAux();
  scenarioSafetyExtras();
  scenarioSafety2();
  scenarioFollow();
  scenarioTrick();
  scenarioStraightAssist();
  scenarioObstacle();
  scenarioAvoidance();
  scenarioBraking();
  std::printf("\n%s (%d failures)\n", g_failures ? "FAILED" : "ALL PASS",
              g_failures);
  return g_failures ? 1 : 0;
}