// ESP32-S3 桥接固件（PX4 主控架构）：
//   手机 JSON ⇄ WiFi/WS ⇄ BridgeApp ⇄ MAVLink(UART1 GPIO18/15) ⇄ PX4 USART2
//   遥控：物理接收机 PWM(GPIO4/5) 夺权 > 手机摇杆 > 双丢失中位；经 RC_CHANNELS_OVERRIDE 下发
//   本地 IO：云台/车灯/转向灯/蜂鸣器；ESC/转向舵机由 PX4 直接驱动
//   调试走原生 USB CDC(Serial)，UART0 空闲
#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>

#include <cstdlib>

#include "core/comms/dashboard.h"
#include "core/comms/logging_link.h"
#include "core/comms/mavlink_bridge.h"
#include "core/calib/steer_cal.h"
#include "core/control/drive_assist.h"
#include "core/safety/obstacle_guard.h"
#include "core/safety/range_cap.h"
#include "core/sensor/sensor_snapshot.h"
#include "platform/esp32/link_esp32.h"
#include "app/bridge_app.h"
#include "platform/s3bridge/blackbox.h"
#include "platform/s3bridge/esc_ble.h"
#include "platform/s3bridge/hal_s3.h"
#include "platform/s3bridge/sensor_hub.h"

using namespace rc;
using namespace rc::s3hal;
using namespace rc::esp32hal;

// UART1(GPIO18 TX/15 RX) → PX4 USART2，MAVLink v2 115200
class S3MavPort : public IMavlinkPort {
 public:
  void begin() { Serial1.begin(115200, SERIAL_8N1, PIN_MAV_RX, PIN_MAV_TX); }
  void write(const uint8_t* d, size_t n) override { Serial1.write(d, n); }
  int read(uint8_t* buf, size_t max) override {
    int n = 0;
    while (n < static_cast<int>(max) && Serial1.available())
      buf[n++] = static_cast<uint8_t>(Serial1.read());
    return n;
  }
};

static S3Clock clk;
static S3Storage sto;
static ParamStore params(&sto);
static S3PwmOut pwm(params.get());
static S3RcIn rcinPwm;
static S3PpmIn rcinPpm(params.get().rc_ppm_thr_ch, params.get().rc_ppm_str_ch);
static IRcIn* rcin = &rcinPwm;
static S3ToF tof;
static S3RearToF rear;
static S3MavPort mavport;
static EscBle escBle;  // 电调 BLE 遥测，独立任务，不碰控制环
static Esp32Link wslink(kDashboardHtml);
static BlackBox blackbox;
static LoggingLink logLink(&wslink, [](const std::string& s) {
  blackbox.appendEvent(s, millis());
});
static MavlinkBridge mav(&mavport, &clk, &logLink);
static BridgeApp app({&params, &clk, &logLink, &mav});
static rc::ObstacleGuard guard(params.get());
static SensorHub sensorHub(params.get());
static DriveAssist driveAssist(params.get());
static SteerCal steerCalSaved;   // 控制任务只读，命令处理写
static SteerCal steerCalDraft;   // 仅 loop 任务读写
static portMUX_TYPE steerCalMux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool steerCalMode = false;
static Preferences wifiPrefs;
static Preferences calPrefs;  // 测速标定表（spdcal/tab），与参数/黑匣子分开
static Preferences fencePrefs;  // 围栏（fence/pts 二进制、en、act）
static Preferences blePrefs;    // 电调 BLE 开关（escble/en），手机端可关以让给 ESC App
static Preferences steerPrefs;  // 转向角标定（steercal/blob）
static volatile uint8_t armPending = 0;  // 1=ch3 arm 2=ch3 disarm，控制任务置位、loop 落盘

// 控制任务与控制环共享的最近输出快照（仅拷贝几条标量，临界区极短）
static MixResult lastMix;
static AuxController::Output lastAux;
static portMUX_TYPE lastMux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool ctrlRun = true;
static volatile uint32_t ctrlMaxGapMs = 0;  // 控制环相邻周期最大间隔（诊断，读取即清零）

// 辅助前转向指令：标定捕获时用它记录实际下发 us（角度环/直线辅助均未叠加）
static uint16_t latestSteerCmd() {
  MixResult m;
  portENTER_CRITICAL(&lastMux);
  m = lastMix;
  portEXIT_CRITICAL(&lastMux);
  return m.steer_cmd_us;
}

static SteerCal savedSteerCal() {
  SteerCal c;
  portENTER_CRITICAL(&steerCalMux);
  c = steerCalSaved;
  portEXIT_CRITICAL(&steerCalMux);
  return c;
}

static void applyWifi(int md, const String& ss, const String& pw) {
  wifiPrefs.putInt("mode", md);
  wifiPrefs.putString("ssid", ss);
  wifiPrefs.putString("pass", pw);
  char line[96];
  snprintf(line, sizeof(line), "{\"event\":\"wifi.set\",\"data\":{\"mode\":%d}}", md);
  blackbox.appendEvent(line, millis());
  if (md == 1 && ss.length()) {
    WiFi.mode(WIFI_AP_STA);
    WiFi.begin(ss.c_str(), pw.c_str());
  } else {
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP);
  }
}

// 串口配网（USB CDC）：wifi <ssid> <pass> | wifi off | wifi? | px4?
static void serialCmd(String line) {
  line.trim();
  if (line == "wifi?") {
    bool sta = WiFi.status() == WL_CONNECTED;
    Serial.printf("[wifi] mode=%d ssid=%s sta=%d ip=%s rssi=%d\n",
                  static_cast<int>(wifiPrefs.getInt("mode", 0)),
                  wifiPrefs.getString("ssid", "").c_str(),
                  sta, (sta ? WiFi.localIP() : WiFi.softAPIP()).toString().c_str(),
                  sta ? WiFi.RSSI() : 0);
  } else if (line == "wifi off") {
    applyWifi(0, "", "");
    Serial.println("[wifi] STA off, AP only");
  } else if (line == "px4?") {
    const Px4State& px = mav.state();
    Serial.printf("[px4] conn=%d armed=%d mode=%08x fix=%d sats=%d batt=%.2fV heap=%u\n",
                  mav.available(), px.armed, static_cast<unsigned>(px.custom_mode),
                  px.gps_fix, px.sats, px.batt_v,
                  static_cast<unsigned>(ESP.getFreeHeap()));
  } else if (line == "ppm?") {
    const volatile uint16_t* c = S3PpmIn::channels();
    Serial.printf("[ppm] ch1=%u ch2=%u ch3=%u ch4=%u ch5=%u ch6=%u ch7=%u ch8=%u\n",
                  c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7]);
  } else if (line == "tof?") {
    Serial.printf("[tof] front=%dmm rear=%dmm present=%d rx=%u\n", tof.frontMm(),
                  rear.rearMm(), rear.present(), static_cast<unsigned>(tof.rxBytes()));
  } else if (line == "esc?") {
    EscTelemetry e = escBle.latest();
    Serial.printf("[esc] conn=%d valid=%d proto=%s V=%.2f eRPM=%d dir=%.1f T=%.1f/%.1f frames=%u fail=%u\n",
                  e.connected, e.valid, e.proto ? "new" : "old",
                  static_cast<double>(e.volts), e.erpm,
                  static_cast<double>(e.duty), static_cast<double>(e.temp1),
                  static_cast<double>(e.temp2), static_cast<unsigned>(e.frames),
                  static_cast<unsigned>(e.fail));
  } else if (line == "ble?" || line == "ble on" || line == "ble off") {
    if (line != "ble?") {
      bool on = line == "ble on";
      escBle.setEnabled(on);
      blePrefs.putBool("en", on);
      char ev[80];
      snprintf(ev, sizeof(ev),
               "{\"event\":\"esc.ble\",\"data\":{\"enabled\":%d}}", on ? 1 : 0);
      blackbox.appendEvent(ev, millis());
    }
    EscTelemetry e = escBle.latest();
    Serial.printf("[ble] enabled=%d conn=%d valid=%d V=%.2f eRPM=%d frames=%u\n",
                  escBle.enabled(), e.connected, e.valid,
                  static_cast<double>(e.volts), e.erpm,
                  static_cast<unsigned>(e.frames));
  } else if (line == "rear init") {
    rear.begin();
    Serial.printf("[rear] reinit present=%d rear=%dmm\n", rear.present(), rear.rearMm());
  } else if (line == "sensor?") {
    SensorSnapshot s = sensorHub.snapshot();
    Serial.printf("[sensor] as5600 ok=%d raw=%u st=0x%02X err=%u | imu ok=%d proto=%u rx=%u err=%u yaw=%.2f rate=%.2f\n",
                  s.as5600_ok, s.steer_raw, s.as5600_status,
                  static_cast<unsigned>(s.as5600_err), s.imu_ok, s.imu_proto,
                  static_cast<unsigned>(s.imu_rx), static_cast<unsigned>(s.imu_err),
                  static_cast<double>(s.imu_yaw), static_cast<double>(s.imu_yaw_rate));
  } else if (line == "steer?") {
    SteerCal c = savedSteerCal();
    SensorSnapshot s = sensorHub.snapshot();
    Serial.printf("[steer] cal=%d dir=%d us c/l/r=%u/%u/%u raw c/l/r=%u/%u/%u mode=%d raw=%u ok=%d angle=%.1f\n",
                  c.valid, c.dir, c.us_center, c.us_left, c.us_right,
                  c.raw_center, c.raw_left, c.raw_right, steerCalMode ? 1 : 0,
                  s.steer_raw, s.as5600_ok,
                  static_cast<double>(c.rawToDeg(s.steer_raw, params.get().max_steer_deg)));
  } else if (line == "imu probe") {
    Sgpm61::ProbeResult r[4];
    int n = sensorHub.probeImu(r);
    for (int i = 0; i < n; i++) {
      Serial.printf("[imu] baud=%u bytes=%u head=", static_cast<unsigned>(r[i].baud),
                    static_cast<unsigned>(r[i].bytes));
      for (uint8_t j = 0; j < r[i].first_len; j++) Serial.printf("%02X", r[i].first[j]);
      Serial.println();
    }
  } else if (line == "imu hex") {
    String hex = sensorHub.imuCaptureHex();
    Serial.printf("[imu] %s\n", hex.c_str());
  } else if (line == "cal?") {
    const SpeedCal& c = app.speedCal();
    Serial.printf("[cal] samples=%d last=%.2fm/s mid=%d\n", c.samples(),
                  static_cast<double>(c.lastSpeed()), params.get().pwm_esc_mid);
    for (int i = 0; i < SpeedCal::kBins; i++) {
      const SpeedCal::Bin& b = c.bin(i);
      if (!b.n) continue;
      int off = SpeedCal::offsetAt(i);
      Serial.printf("  %s %dus %.2fm/s x%u\n", off > 0 ? "fwd" : "rev",
                    params.get().pwm_esc_mid + off,
                    static_cast<double>(b.speed_mps),
                    static_cast<unsigned>(b.n));
    }
  } else if (line == "cal clear") {
    app.speedCal().clear();
    Serial.println("[cal] cleared");
  } else if (line == "log?") {
    Serial.printf("[bb] en=%d mounted=%d boot=%u size=%u/%u\n", blackbox.enabled(),
                  blackbox.mounted(), static_cast<unsigned>(blackbox.bootCount()),
                  static_cast<unsigned>(blackbox.fileSize(0)),
                  static_cast<unsigned>(blackbox.fileSize(1)));
  } else if (line == "log on" || line == "log off") {
    bool on = line == "log on";
    bool ok = blackbox.setEnabled(on, millis());
    Serial.printf("[bb] %s -> en=%d mounted=%d ok=%d\n", on ? "on" : "off",
                  blackbox.enabled(), blackbox.mounted(), ok);
  } else if (line.startsWith("wifi ")) {
    String rest = line.substring(5);
    rest.trim();
    int sp = rest.indexOf(' ');
    if (sp <= 0) {
      Serial.println("[wifi] usage: wifi <ssid> <pass> | wifi off | wifi? | px4? | ppm? | tof? | rear init | sensor? | steer? | imu probe/hex | esc? | ble on/off/? | cal? | cal clear | log on/off/?");
      return;
    }
    String ss = rest.substring(0, sp), pw = rest.substring(sp + 1);
    ss.trim();
    pw.trim();
    applyWifi(1, ss, pw);
    Serial.print("[wifi] saved, connecting ");
    Serial.println(ss);
  }
}

// 100Hz 控制任务（core1 高优先级）：WiFi/JSON/MAVLink 解析/OTA 再卡也不影响 RC 下发。
// 跨任务共享量只有 32 位标量（Params 字段、mixer/aux 输入、Px4State），读写在 Xtensa 上天然原子；
// MavlinkBridge 的容器只在 loopTask 内使用，控制任务仅调用 sendManual/arm/disarm。
static void controlTask(void*) {
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(10));
    if (!ctrlRun) continue;
    uint32_t now = millis();
    static uint32_t prevNow = 0;
    if (prevNow) {
      uint32_t gap = now - prevNow;
      if (gap > ctrlMaxGapMs) ctrlMaxGapMs = gap;
    }
    prevNow = now;
    const Params& p = params.get();
    RcFrame rc = rcin->read();
    MixResult mix = app.mixer().mix(rc, now, wslink.hasClients());

    // 一键玩法：由 loop 任务推进相位，控制任务只读取缓存输出并统一走 sendManual。
    // 物理遥控打杆/链路真断时立刻放弃玩法，避免和手机抢控制。
    if (app.trickActive()) {
      const bool rc_moved =
          mix.rc_priority &&
          (std::abs(static_cast<int>(rc.throttle_us) - p.pwm_esc_mid) > 80 ||
           std::abs(static_cast<int>(rc.steer_us) - p.pwm_steer_mid) > 80);
      if (mix.failsafe || rc_moved) {
        app.requestTrickStop();
      } else {
        mix = app.mixer().mixTrick(app.trickThrottle(), app.trickSteer());
      }
    }

    // 直线保持 + AS5600 角度闭环：failsafe/trick/标定模式内部直通；
    // 100Hz 只拷贝传感器快照，不碰 I2C/UART。
    {
      const Px4State& px = mav.state();
      const bool px4_ok = mav.available();
      DriveInputs din;
      din.steer_us = mix.steer_us;
      din.esc_us = mix.esc_us;
      din.failsafe = mix.failsafe;
      din.trick_active = app.trickActive();
      din.cal_mode = steerCalMode;
      din.px4_att_valid =
          px4_ok && px.attitude_ms != 0 && (now - px.attitude_ms) <= 300;
      din.px4_yaw = px.yaw_rad;
      din.px4_yaw_rate = px.yaw_rate_rps;
      din.speed = px.speed_mps;
      din.speed_valid = px4_ok && px.gps_valid;
      din.sensors = sensorHub.snapshot();
      SteerCal cal;
      portENTER_CRITICAL(&steerCalMux);
      cal = steerCalSaved;
      portEXIT_CRITICAL(&steerCalMux);
      DriveOutputs dout = driveAssist.apply(now, din, cal);
      mix.steer_cmd_us = dout.steer_cmd_us;
      mix.steer_us = dout.steer_us;
      mix.assist_active = dout.assist_active;
      mix.assist_src = dout.assist_src;
      mix.assist_trim_us = dout.assist_trim_us;
      mix.heading_valid = dout.heading_valid;
      mix.assist_heading_deg = dout.assist_heading_deg;
      mix.assist_rate = dout.assist_rate;
      mix.steer_angle_valid = dout.steer_angle_valid;
      mix.steer_angle_deg = dout.steer_angle_deg;
      mix.steer_cl_active = dout.steer_cl_active;
      mix.steer_cl_trim_us = dout.steer_cl_trim_us;
      mix.steer_cal_valid = dout.steer_cal_valid;
      mix.steer_cal_mode = dout.steer_cal_mode;
    }

    // 前后避障：按行驶方向选测距（前进看前 ToF，倒车看后 VL53L0X），比例限幅
    if (p.tof_enable) {
      uint16_t mid = static_cast<uint16_t>(p.pwm_esc_mid);
      int mm = mix.esc_us > mid ? tof.frontMm() : rear.rearMm();
      mix.esc_us = capEscTowardRange(mix.esc_us, mm, mid, guard);
    }

    // 混合结果经 MAVLink RC_CHANNELS_OVERRIDE 下发（内部限频 50Hz）
    // 双丢失时 mixer 输出中位 → 车停住，持续发送避免 PX4 手动量超时
    mav.sendManual(mix.esc_us, mix.steer_us);

    // ch3 自复位按钮：松开→按下 边沿切换解锁/锁定（需先见有效松开，杜绝误触发）
    if (p.rc_ppm_enable) {
      static bool canTrigger = true;
      uint16_t c3 = S3PpmIn::channels()[2];
      bool pressed = rc.valid && c3 < 1200;
      bool released = rc.valid && c3 > 1400;
      if (released) canTrigger = true;  // 必须先松开才允许下一次触发
      if (pressed && canTrigger && mav.available()) {
        canTrigger = false;
        if (mav.state().armed) {
          mav.disarm();
          armPending = 2;
          Serial.println("[arm] ch3 -> disarm");
          app.buzzer().event(BuzzerController::Beep::SINGLE);
        } else {
          mav.enterManual();  // 先切手动，避免烧录后锁存 AUTO failsafe 导致解锁被拒
          mav.arm(false);
          armPending = 1;
          Serial.println("[arm] ch3 -> arm");
          app.buzzer().event(BuzzerController::Beep::DOUBLE);
        }
      }
    }

    AuxController::Output aux = app.aux().update(now, mix.esc_us, 0.0f, mix.steer_cmd_us,
                                                 mix.failsafe);
    PwmCommand cmd;
    cmd.pan_us = aux.pan_us;
    cmd.tilt_us = aux.tilt_us;
    cmd.light_front = aux.front;
    cmd.light_rear = aux.rear;
    cmd.turn_left = aux.turn_left;
    cmd.turn_right = aux.turn_right;
    cmd.buzzer = app.buzzer().update(now);
    pwm.write(cmd);

    portENTER_CRITICAL(&lastMux);
    lastMix = mix;
    lastAux = aux;
    portEXIT_CRITICAL(&lastMux);
  }
}

void setup() {
  Serial.begin(115200);  // 原生 USB CDC 调试
  // CDC 无主机读取时 TX 缓冲会满；设 0 超时让打印缓冲满即丢弃，绝不阻塞控制 loop
  // （否则每 5s 调试打印阻塞约 2s，打断 50Hz RC override → PX4 手动量丢失进 failsafe）
  Serial.setTxTimeoutMs(0);
  delay(300);
  Serial.println("\n[s3boot] setup start");
  params.load();
  calPrefs.begin("spdcal", false);
  {
    uint8_t blob[SpeedCal::kBlobSize];
    size_t len = calPrefs.getBytesLength("tab");
    if (len == SpeedCal::kBlobSize &&
        calPrefs.getBytes("tab", blob, len) == len) {
      app.speedCal().deserialize(blob, len);
      Serial.printf("[cal] restored %d samples\n", app.speedCal().samples());
    }
  }
  fencePrefs.begin("fence", false);
  steerPrefs.begin("steercal", false);
  {
    SteerCalBlob blob;
    size_t len = steerPrefs.getBytesLength("blob");
    if (len == sizeof(blob) &&
        steerPrefs.getBytes("blob", &blob, len) == len &&
        blob.magic == SteerCal::kMagic && blob.version == SteerCal::kVersion &&
        blob.cal.build()) {
      steerCalSaved = blob.cal;
      steerCalDraft = blob.cal;
      Serial.printf("[steer] cal restored us=%u/%u/%u raw=%u/%u/%u dir=%d\n",
                    steerCalSaved.us_center, steerCalSaved.us_left,
                    steerCalSaved.us_right, steerCalSaved.raw_center,
                    steerCalSaved.raw_left, steerCalSaved.raw_right,
                    steerCalSaved.dir);
    } else if (len) {
      Serial.printf("[steer] cal blob invalid len=%u\n", static_cast<unsigned>(len));
    }
  }
  {
    size_t len = fencePrefs.getBytesLength("pts");
    if (len > 0 && len % sizeof(GeoPoint) == 0) {
      std::vector<GeoPoint> pts(len / sizeof(GeoPoint));
      if (fencePrefs.getBytes("pts", pts.data(), len) == len) {
        app.restoreFence(pts, fencePrefs.getBool("en", false),
                         fencePrefs.getInt("act", 2));
        Serial.printf("[fence] restored %u pts en=%d\n",
                      static_cast<unsigned>(pts.size()), app.fenceEnabled());
      }
    }
  }
  app.setFenceSaver([]() {
    const auto& pts = app.fence().points();
    fencePrefs.putBool("en", app.fenceEnabled());
    fencePrefs.putInt("act", app.fenceAction());
    if (pts.empty()) fencePrefs.remove("pts");
    else fencePrefs.putBytes("pts", pts.data(), pts.size() * sizeof(GeoPoint));
  });
  pwm.begin();
  if (params.get().rc_ppm_enable) {
    rcinPpm.setChannels(params.get().rc_ppm_thr_ch, params.get().rc_ppm_str_ch);
    rcin = &rcinPpm;
    rcinPpm.begin();
    Serial.printf("[s3] RC=PPM GPIO4 thr_ch=%d str_ch=%d\n",
                  params.get().rc_ppm_thr_ch, params.get().rc_ppm_str_ch);
  } else {
    rcinPwm.begin();
    Serial.println("[s3] RC=PWM GPIO4(thr)/5(str)");
  }
  mavport.begin();
  tof.begin();
  rear.begin();
  sensorHub.begin();
  blackbox.begin(millis());

  String ssid = "RCCAR-S3-" + String(static_cast<uint32_t>(ESP.getEfuseMac() & 0xFFFF), HEX);
  wifiPrefs.begin("wifi", false);
  int wmode = wifiPrefs.getInt("mode", 0);
  String staSsid = wifiPrefs.getString("ssid", "");
  String staPass = wifiPrefs.getString("pass", "");
  bool trySta = wmode == 1 && staSsid.length() > 0;
  if (trySta) WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(ssid.c_str());
  WiFi.setSleep(false);  // 关 STA 省电，降低无线 RTT 抖动
  if (trySta) {
    WiFi.begin(staSsid.c_str(), staPass.c_str());
    Serial.print("[s3] STA connecting ");
    Serial.println(staSsid);
  }
  wslink.begin();
  app.begin();
  app.setEventLogger([](const std::string& s) { blackbox.appendEvent(s, millis()); });
  wslink.setGetHandler("/log.txt", [](WiFiClient& c) { return blackbox.streamHttp(c); });
  wslink.setHttpEventListener([](const char* ev) {
    char line[96];
    snprintf(line, sizeof(line), "{\"event\":\"%s\"}", ev);
    blackbox.appendEvent(line, millis());
  });

  app.registerCommand("log.set", [](JsonObject data, JsonObject resp) {
    bool on = data["enabled"] | false;
    bool ok = blackbox.setEnabled(on, millis());
    resp["enabled"] = on;
    resp["mounted"] = blackbox.mounted();
    return ok;
  });
  app.registerCommand("log.info", [](JsonObject, JsonObject resp) {
    resp["enabled"] = blackbox.enabled();
    resp["mounted"] = blackbox.mounted();
    resp["boot"] = blackbox.bootCount();
    resp["size0"] = static_cast<uint32_t>(blackbox.fileSize(0));
    resp["size1"] = static_cast<uint32_t>(blackbox.fileSize(1));
    resp["total"] = static_cast<uint32_t>(blackbox.totalBytes());
    return true;
  });
  app.registerCommand("log.clear", [](JsonObject, JsonObject resp) {
    bool ok = blackbox.clear();
    resp["cleared"] = ok;
    return ok;
  });

  app.registerCommand("wifi.set", [](JsonObject data, JsonObject resp) {
    String ss = data["ssid"] | "";
    String pw = data["pass"] | "";
    int md = data["mode"] | 0;
    applyWifi(md, ss, pw);
    resp["mode"] = md;
    resp["ssid"] = ss;
    return true;
  });
  app.registerCommand("wifi.get", [](JsonObject, JsonObject resp) {
    resp["mode"] = wifiPrefs.getInt("mode", 0);
    resp["ssid"] = wifiPrefs.getString("ssid", "");
    bool sta = WiFi.status() == WL_CONNECTED;
    resp["sta"] = sta;
    resp["ip"] = sta ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
    resp["rssi"] = sta ? WiFi.RSSI() : 0;
    return true;
  });

  // 电调 BLE 开关：关闭后断开电调并停止扫描（NimBLE 栈保留），把 ESC 让给手机 SNAIL ESC App
  app.registerCommand("ble.get", [](JsonObject, JsonObject resp) {
    EscTelemetry e = escBle.latest();
    resp["enabled"] = escBle.enabled();
    resp["connected"] = e.connected;
    resp["valid"] = e.valid;
    resp["proto"] = e.proto;
    resp["v"] = e.volts;
    resp["erpm"] = e.erpm;
    resp["frames"] = e.frames;
    resp["fail"] = e.fail;
    return true;
  });
  app.registerCommand("ble.set", [](JsonObject data, JsonObject resp) {
    bool on = data["enabled"] | true;
    escBle.setEnabled(on);
    blePrefs.putBool("en", on);
    char ev[80];
    snprintf(ev, sizeof(ev),
             "{\"event\":\"esc.ble\",\"data\":{\"enabled\":%d}}", on ? 1 : 0);
    blackbox.appendEvent(ev, millis());
    resp["enabled"] = on;
    return true;
  });

  // 链路/实时性诊断：读取即清零控制环最大间隔，便于重复测量
  app.registerCommand("diag", [](JsonObject, JsonObject resp) {
    resp["heap"] = static_cast<uint32_t>(ESP.getFreeHeap());
    resp["clients"] = wslink.clientCount();
    resp["txq_bytes"] = wslink.txBytes();
    resp["txq_depth"] = wslink.txDepth();
    resp["px4"] = mav.available();
    resp["ctrl_max_gap_ms"] = ctrlMaxGapMs;
    ctrlMaxGapMs = 0;
    EscTelemetry e = escBle.latest();
    resp["esc_ok"] = e.valid;
    resp["esc_conn"] = e.connected;
    resp["esc_enabled"] = escBle.enabled();
    resp["esc_v"] = e.volts;
    resp["esc_erpm"] = e.erpm;
    resp["esc_frames"] = e.frames;
    resp["esc_fail"] = e.fail;
    SensorSnapshot ss = sensorHub.snapshot();
    resp["as5600_ok"] = ss.as5600_ok;
    resp["as5600_err"] = ss.as5600_err;
    resp["imu_proto"] = ss.imu_proto;
    resp["imu_rx"] = ss.imu_rx;
    resp["imu_err"] = ss.imu_err;
    return true;
  });

  // ---- AS5600 转向角标定（NVS: steercal/blob；绝不写 AS5600 OTP）----
  app.registerCommand("steer.cal.get", [](JsonObject, JsonObject resp) {
    SteerCal c = savedSteerCal();
    resp["valid"] = c.valid;
    resp["mode"] = steerCalMode;
    resp["dir"] = c.dir;
    resp["center_us"] = c.us_center;
    resp["left_us"] = c.us_left;
    resp["right_us"] = c.us_right;
    resp["center_raw"] = c.raw_center;
    resp["left_raw"] = c.raw_left;
    resp["right_raw"] = c.raw_right;
    resp["draft_have_center"] = steerCalDraft.have_center;
    resp["draft_have_left"] = steerCalDraft.have_left;
    resp["draft_have_right"] = steerCalDraft.have_right;
    SensorSnapshot s = sensorHub.snapshot();
    resp["raw"] = s.steer_raw;
    resp["as5600_ok"] = s.as5600_ok;
    resp["angle_deg"] = c.valid
                            ? c.rawToDeg(s.steer_raw, params.get().max_steer_deg)
                            : 0.0f;
    return true;
  });
  app.registerCommand("steer.cal.start", [](JsonObject, JsonObject resp) {
    SensorSnapshot s = sensorHub.snapshot();
    if (!s.as5600_ok) {
      resp["error"] = "as5600_invalid";
      return false;
    }
    app.requestTrickStop();  // 标定必须完全手动，防玩法继续驱动车辆
    steerCalDraft.clear();
    steerCalMode = true;
    SteerCal c = savedSteerCal();
    resp["raw"] = s.steer_raw;
    resp["us"] = latestSteerCmd();
    resp["status"] = s.as5600_status;
    resp["angle_deg"] = c.valid
                            ? c.rawToDeg(s.steer_raw, params.get().max_steer_deg)
                            : 0.0f;
    return true;
  });
  app.registerCommand("steer.cal.capture", [](JsonObject data, JsonObject resp) {
    if (!steerCalMode) {
      resp["error"] = "not_calibrating";
      return false;
    }
    SensorSnapshot s = sensorHub.snapshot();
    if (!s.as5600_ok) {
      resp["error"] = "as5600_invalid";
      return false;
    }
    String point = data["point"] | "";
    const uint16_t us = latestSteerCmd();
    if (point == "center") {
      steerCalDraft.setCenter(s.steer_raw, us);
    } else if (point == "left") {
      steerCalDraft.setLeft(s.steer_raw, us);
    } else if (point == "right") {
      steerCalDraft.setRight(s.steer_raw, us);
    } else {
      resp["error"] = "bad_point";
      return false;
    }
    resp["point"] = point;
    resp["raw"] = s.steer_raw;
    resp["us"] = us;
    resp["status"] = s.as5600_status;
    return true;
  });
  app.registerCommand("steer.cal.save", [](JsonObject, JsonObject resp) {
    if (!steerCalMode) {
      resp["error"] = "not_calibrating";
      return false;
    }
    if (!steerCalDraft.build()) {
      resp["error"] = "invalid_points";
      return false;
    }
    SteerCalBlob blob;
    blob.cal = steerCalDraft;
    if (steerPrefs.putBytes("blob", &blob, sizeof(blob)) != sizeof(blob)) {
      resp["error"] = "nvs_failed";
      return false;
    }
    portENTER_CRITICAL(&steerCalMux);
    steerCalSaved = steerCalDraft;
    portEXIT_CRITICAL(&steerCalMux);
    steerCalMode = false;
    params.setByName("steer_cl_enable", 1);
    params.save();
    blackbox.appendEvent("{\"event\":\"steer.cal.save\"}", millis());
    resp["valid"] = true;
    resp["dir"] = steerCalDraft.dir;
    resp["center_us"] = steerCalDraft.us_center;
    resp["left_us"] = steerCalDraft.us_left;
    resp["right_us"] = steerCalDraft.us_right;
    resp["center_raw"] = steerCalDraft.raw_center;
    resp["left_raw"] = steerCalDraft.raw_left;
    resp["right_raw"] = steerCalDraft.raw_right;
    return true;
  });
  app.registerCommand("steer.cal.cancel", [](JsonObject, JsonObject resp) {
    steerCalMode = false;
    resp["mode"] = false;
    return true;
  });
  app.registerCommand("steer.cal.clear", [](JsonObject, JsonObject resp) {
    steerCalDraft.clear();
    portENTER_CRITICAL(&steerCalMux);
    steerCalSaved.clear();
    portEXIT_CRITICAL(&steerCalMux);
    steerPrefs.remove("blob");
    params.setByName("steer_cl_enable", 0);
    params.save();
    steerCalMode = false;
    blackbox.appendEvent("{\"event\":\"steer.cal.clear\"}", millis());
    resp["cleared"] = true;
    return true;
  });

  // ---- SGPM61 协议发现/健康（协议未确认前只抓包，不解析）----
  app.registerCommand("imu.probe", [](JsonObject, JsonObject resp) {
    Sgpm61::ProbeResult r[4];
    const int n = sensorHub.probeImu(r);
    JsonArray arr = resp["results"].to<JsonArray>();
    for (int i = 0; i < n; i++) {
      JsonObject o = arr.add<JsonObject>();
      o["baud"] = r[i].baud;
      o["bytes"] = r[i].bytes;
      String head;
      char hex[3];
      for (uint8_t j = 0; j < r[i].first_len; j++) {
        snprintf(hex, sizeof(hex), "%02X", r[i].first[j]);
        head += hex;
      }
      o["head"] = head;
    }
    SensorSnapshot s = sensorHub.snapshot();
    resp["proto"] = s.imu_proto;
    resp["rx"] = s.imu_rx;
    return true;
  });
  app.registerCommand("imu.capture", [](JsonObject, JsonObject resp) {
    resp["hex"] = sensorHub.imuCaptureHex();
    return true;
  });
  app.registerCommand("imu.cal.start", [](JsonObject, JsonObject resp) {
    bool ok = sensorHub.startImuCal();
    SensorSnapshot s = sensorHub.snapshot();
    resp["state"] = s.imu_cal_state;
    resp["proto"] = s.imu_proto;
    if (!ok) resp["error"] = "protocol_unknown";
    return ok;
  });
  app.registerCommand("imu.cal.cancel", [](JsonObject, JsonObject resp) {
    sensorHub.cancelImuCal();
    resp["state"] = sensorHub.imuCalState();
    return true;
  });
  app.registerCommand("imu.cal.get", [](JsonObject, JsonObject resp) {
    SensorSnapshot s = sensorHub.snapshot();
    resp["state"] = s.imu_cal_state;
    resp["calibrated"] = s.imu_calibrated;
    resp["proto"] = s.imu_proto;
    resp["rx"] = s.imu_rx;
    resp["err"] = s.imu_err;
    return true;
  });
  app.registerCommand("sensor.status", [](JsonObject, JsonObject resp) {
    SensorSnapshot s = sensorHub.snapshot();
    const uint32_t now = millis();
    resp["as5600_ok"] = s.as5600_ok;
    resp["steer_raw"] = s.steer_raw;
    resp["as5600_status"] = s.as5600_status;
    resp["as5600_age"] = s.as5600_ms ? now - s.as5600_ms : 0;
    resp["as5600_err"] = s.as5600_err;
    resp["imu_ok"] = s.imu_ok;
    resp["imu_yaw"] = s.imu_yaw;
    resp["imu_rate"] = s.imu_yaw_rate;
    resp["imu_roll"] = s.imu_roll;
    resp["imu_pitch"] = s.imu_pitch;
    resp["imu_proto"] = s.imu_proto;
    resp["imu_rx"] = s.imu_rx;
    resp["imu_err"] = s.imu_err;
    resp["imu_cal"] = s.imu_cal_state;
    resp["imu_calibrated"] = s.imu_calibrated;
    resp["imu_age"] = s.imu_ms ? now - s.imu_ms : 0;
    SteerCal c = savedSteerCal();
    resp["steer_cal_valid"] = c.valid;
    resp["steer_cal_mode"] = steerCalMode;
    resp["steer_cl_enable"] = params.get().steer_cl_enable != 0;
    return true;
  });

  app.buzzer().event(BuzzerController::Beep::SINGLE);
  Serial.print("[s3] AP ");
  Serial.print(ssid);
  Serial.print(" ip ");
  Serial.println(WiFi.softAPIP());
  Serial.println("[s3] ws://192.168.4.1/ws  MAVLink@GPIO18(TX)/15(RX) 115200");

  xTaskCreatePinnedToCore(controlTask, "ctrl", 4096, nullptr, 10, nullptr, 1);
  sensorHub.startTask();
  blePrefs.begin("escble", false);
  bool bleOn = blePrefs.getBool("en", true);
  escBle.begin(bleOn);  // WiFi 起好后再初始化 BLE，NimBLE 后台任务自行处理扫描/重连
  Serial.printf("[esc] BLE %s\n", bleOn ? "enabled" : "disabled (via ble on)");
}

void loop() {
  uint32_t now = millis();
  static uint32_t nextTele = 0, nextDbg = 0, nextSnap = 0;

  uint8_t ap = armPending;
  if (ap) {
    armPending = 0;
    char line[112];
    snprintf(line, sizeof(line),
             "{\"event\":\"arm.request\",\"data\":{\"src\":\"ch3\",\"arm\":%d}}",
             ap == 1 ? 1 : 0);
    blackbox.appendEvent(line, now);
  }

  tof.poll(now);  // 控制环只读 frontMm()/rearMm()，I2C/UART 解析留在本任务
  if (!wslink.otaActive()) rear.poll(now);

  if (static_cast<int32_t>(now - nextTele) >= 0) {
    nextTele = now + 100;  // 10Hz
    app.setFrontMm(tof.frontMm());
    app.setRearMm(rear.rearMm());
    mav.setRanges(tof.frontMm(), rear.rearMm());  // 转发给 PX4 自主模式避障
    MixResult mix;
    AuxController::Output aux;
    portENTER_CRITICAL(&lastMux);
    mix = lastMix;
    aux = lastAux;
    portEXIT_CRITICAL(&lastMux);
    app.setSensors(sensorHub.snapshot());
    // ToF 测速标定：10Hz 取样，内部再按 90ms 节流；无有效距离时自行跳过
    app.speedCal().update(mix.esc_us, tof.frontMm(), rear.rearMm(),
                          static_cast<uint16_t>(params.get().pwm_esc_mid), now);
    EscTelemetry esc = escBle.latest();
    app.setEscTelemetry(esc.valid, esc.volts, esc.erpm, esc.temp1, esc.temp2, esc.duty);
    if (wslink.hasClients()) app.sendTelemetry(mix, aux);

    if (static_cast<int32_t>(now - nextSnap) >= 0) {
      nextSnap = now + 1000;
      if (blackbox.enabled()) {
        const Px4State& px = mav.state();
        char f[400];
        snprintf(f, sizeof(f),
                 "\"esc\":%u,\"steer\":%u,\"front\":%d,\"rear\":%d,\"fs\":%d,"
                 "\"armed\":%d,\"px4_mode\":%u,\"batt\":%.2f,\"heap\":%u,\"gap\":%u,"
                 "\"esc_v\":%.2f,\"esc_erpm\":%d,\"esc_ok\":%d",
                 mix.esc_us, mix.steer_us, tof.frontMm(), rear.rearMm(),
                 mix.failsafe ? 1 : 0,
                 (mav.available() && px.armed) ? 1 : 0,
                 static_cast<unsigned>(px.custom_mode),
                 static_cast<double>(mav.available() ? px.batt_v : -1.0),
                 static_cast<unsigned>(ESP.getFreeHeap()),
                 static_cast<unsigned>(ctrlMaxGapMs),
                 static_cast<double>(esc.valid ? esc.volts : -1.0),
                 esc.erpm, esc.valid ? 1 : 0);
        blackbox.appendSnapshot(f, now);
      }

      static bool staValid = false, staUp = false;
      bool up = WiFi.status() == WL_CONNECTED;
      if (!staValid || up != staUp) {
        staValid = true;
        staUp = up;
        char line[80];
        snprintf(line, sizeof(line),
                 "{\"event\":\"wifi.sta\",\"data\":{\"up\":%d}}", up ? 1 : 0);
        blackbox.appendEvent(line, now);
      }

      static bool frontNear = false, rearNear = false;
      int thr = params.get().tof_stop_mm;
      int fm = tof.frontMm(), rm = rear.rearMm();
      bool fn = fm > 0 && fm <= thr;
      bool rn = rm > 0 && rm <= thr;
      if (fn != frontNear) {
        frontNear = fn;
        char line[128];
        snprintf(line, sizeof(line),
                 "{\"event\":\"tof.near\",\"data\":{\"side\":\"front\",\"mm\":%d,\"near\":%d}}",
                 fm, fn ? 1 : 0);
        blackbox.appendEvent(line, now);
      }
      if (rn != rearNear) {
        rearNear = rn;
        char line[128];
        snprintf(line, sizeof(line),
                 "{\"event\":\"tof.near\",\"data\":{\"side\":\"rear\",\"mm\":%d,\"near\":%d}}",
                 rm, rn ? 1 : 0);
        blackbox.appendEvent(line, now);
      }
    }
  }

  app.tick();
  if (!wslink.otaActive()) blackbox.tick(now);
  wslink.poll();

  // 标定表 dirty 后 30s 落盘一次（NVS 磨损折中）
  static uint32_t nextCalSave = 0;
  if (app.speedCal().dirty() && static_cast<int32_t>(now - nextCalSave) >= 0) {
    uint8_t blob[SpeedCal::kBlobSize];
    size_t cn = app.speedCal().serialize(blob, sizeof(blob));
    if (cn) calPrefs.putBytes("tab", blob, cn);
    app.speedCal().clean();
    nextCalSave = now + 30000;
  }

  static String serLine;
  while (Serial.available()) {
    char c = static_cast<char>(Serial.read());
    if (c == '\n' || c == '\r') {
      if (serLine.length()) {
        serialCmd(serLine);
        serLine = "";
      }
    } else if (serLine.length() < 128) {
      serLine += c;
    }
  }

  if (static_cast<int32_t>(now - nextDbg) >= 0) {
    nextDbg = now + 5000;
    MixResult mix;
    portENTER_CRITICAL(&lastMux);
    mix = lastMix;
    portEXIT_CRITICAL(&lastMux);
    EscTelemetry e = escBle.latest();
    Serial.printf("[s3] t=%u px4=%d mix(esc=%u steer=%u fs=%d) tof=%d/%dmm esc=%d %.2fV %deRPM bb=%d heap=%u\n",
                  static_cast<unsigned>(now), mav.available(),
                  mix.esc_us, mix.steer_us, mix.failsafe,
                  tof.frontMm(), rear.rearMm(),
                  static_cast<int>(e.connected),
                  static_cast<double>(e.volts),
                  e.erpm, blackbox.enabled(),
                  static_cast<unsigned>(ESP.getFreeHeap()));
  }

  if (wslink.takeReboot()) {
    ctrlRun = false;
    vTaskDelay(pdMS_TO_TICKS(50));  // 等在途控制周期收尾，避免 safe() 之后又被写回
    pwm.safe();
    blackbox.flush();
    if (app.speedCal().dirty()) {
      uint8_t blob[SpeedCal::kBlobSize];
      size_t cn = app.speedCal().serialize(blob, sizeof(blob));
      if (cn) calPrefs.putBytes("tab", blob, cn);
      app.speedCal().clean();
    }
    Serial.println("[ota] firmware ok, rebooting");
    Serial.flush();
    delay(200);
    ESP.restart();
  }
}