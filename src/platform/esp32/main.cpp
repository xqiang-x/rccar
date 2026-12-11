// M4 真机固件：ESP32-S3-DevKitC-1 N16R8
// 核1 = Arduino loop(控制/IMU)，核0 = WiFi 栈 + 看门狗任务
#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>

#include "app/nav_controller.h"
#include "app/protocol.h"
#include "app/vehicle_app.h"
#include "core/comms/dashboard.h"
#include "core/sensors/icm20948.h"
#include "core/sensors/mpu9250.h"
#include "platform/esp32/hal_esp32.h"
#include "platform/esp32/link_esp32.h"

using namespace rc;
using namespace rc::esp32hal;

static Esp32Clock clk;
static Esp32Storage sto;
static ParamStore params(&sto);
static Esp32PwmOut pwm(params.get());
static Esp32RcIn rcin;
static Esp32Gps gps;
static Esp32Battery batt(params.get());
static Esp32WireBus i2cbus;
static Mpu9250 m9250(i2cbus, clk);
static Icm20948 i20948(i2cbus, clk);
static Esp32Imu legacyImu(i2cbus);
static Esp32Mag legacyMag(i2cbus);
static IImu* imuP = nullptr;
static IMag* magP = nullptr;
static VehicleApp app({&clk, &pwm, &rcin, &gps}, params);
static NavController nav(params, clk);
static Esp32Link wslink(kDashboardHtml);
static Protocol proto({&params, &nav, &app, &clk, &wslink});
static Preferences wifiPrefs;

static uint32_t lastCtrl = 0;
static bool started = false;
static uint32_t step = 0;
static float lastGyro = 0;
static uint32_t nextTick = 0;

static void wdTask(void*) {
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(50));
    if (started && millis() - lastCtrl > 300) {
      pwm.safe();
      Serial.println("[watchdog] control stalled, PWM safe");
    }
  }
}

// 偶发 glitch 卡死总线时自愈：复位总线后重新初始化传感器
static void recoverImuBus() {
  i2cbus.recover();
  delay(20);
  int t = params.get().imu_type;
  if (t == 2)
    i20948.ensureAwake();  // 轻量保活，避免完整 begin 阻塞触发看门狗
  else if (t == 1)
    m9250.begin();
}

static void applyWifi(int md, const String& ss, const String& pw) {
  wifiPrefs.putInt("mode", md);
  wifiPrefs.putString("ssid", ss);
  wifiPrefs.putString("pass", pw);
  if (md == 1 && ss.length()) {
    WiFi.mode(WIFI_AP_STA);
    WiFi.begin(ss.c_str(), pw.c_str());
  } else {
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP);
  }
}

// 串口配网（无需手机/无线网卡）：wifi <ssid> <pass> | wifi off | wifi?
static void serialCmd(String line) {
  line.trim();
  if (line == "wifi?") {
    bool sta = WiFi.status() == WL_CONNECTED;
    Serial.printf("[wifi] mode=%d ssid=%s sta=%d ip=%s rssi=%d\n",
                  wifiPrefs.getInt("mode", 0), wifiPrefs.getString("ssid", "").c_str(),
                  sta, (sta ? WiFi.localIP() : WiFi.softAPIP()).toString().c_str(),
                  sta ? WiFi.RSSI() : 0);
  } else if (line == "wifi off") {
    applyWifi(0, "", "");
    Serial.println("[wifi] STA off, AP only");
  } else if (line.startsWith("wifi ")) {
    String rest = line.substring(5);
    rest.trim();
    int sp = rest.indexOf(' ');
    if (sp <= 0) {
      Serial.println("[wifi] usage: wifi <ssid> <pass> | wifi off | wifi?");
      return;
    }
    String ss = rest.substring(0, sp), pw = rest.substring(sp + 1);
    ss.trim();
    pw.trim();
    applyWifi(1, ss, pw);
    Serial.print("[wifi] saved, connecting ");
    Serial.println(ss);
  } else if (line == "i2cscan") {
    Serial.println("[i2c0] scan SDA=8 SCL=9 ...");
    int found = 0;
    for (uint8_t a = 0x08; a <= 0x77; a++) {
      if (i2cbus.probe(a)) {
        Serial.printf("[i2c0] ACK 0x%02X\n", a);
        found++;
      }
    }
    if (!found) Serial.println("[i2c0] no device: check SDA/SCL/power/CS/pullups");
    uint8_t addrs[2] = {0x68, 0x69};
    for (int i = 0; i < 2; i++) {
      uint8_t a = addrs[i];
      i2cbus.writeReg(a, 0x7F, 0x00);  // bank0
      uint8_t who = 0;
      if (i2cbus.readRegs(a, 0x00, &who, 1))
        Serial.printf("[i2c0] 0x%02X WHO_AM_I=0x%02X (ICM20948=0xEA)\n", a, who);
    }
  } else if (line == "imu") {
    ImuSample is;
    MagSample ms;
    bool iok = imuP && imuP->read(is);
    bool mok = magP && magP->read(ms);
    Serial.printf("[imu] imuP=%d magP=%d imu_read=%d mag_read=%d headingValid=%d h=%.1f\n",
                  imuP != nullptr, magP != nullptr, iok, mok,
                  nav.headingValid(), nav.heading() * 180.0 / M_PI);
    if (iok)
      Serial.printf("[imu] ax=%.3f ay=%.3f az=%.3f gz=%.3f\n",
                    is.ax, is.ay, is.az, is.gyro_z_rps);
    if (mok)
      Serial.printf("[imu] mx=%.3f my=%.3f mz=%.3f\n", ms.mx, ms.my, ms.mz);
    uint8_t raw[9];
    if (i2cbus.readRegs(0x68, 0x3B, raw, 9)) {
      Serial.print("[imu] ext_slv(0x10..0x18)=");
      for (int i = 0; i < 9; i++) Serial.printf("%02X ", raw[i]);
      Serial.println();
    } else {
      Serial.println("[imu] ext_slv read fail");
    }
    uint8_t pm1 = 0, pm2 = 0, bk = 0, acc[14];
    i2cbus.readRegs(0x68, 0x06, &pm1, 1);
    i2cbus.readRegs(0x68, 0x07, &pm2, 1);
    i2cbus.readRegs(0x68, 0x7F, &bk, 1);
    Serial.printf("[imu] PWR1=0x%02X PWR2=0x%02X BANK=0x%02X\n", pm1, pm2, bk);
    if (i2cbus.readRegs(0x68, 0x2D, acc, 14)) {
      Serial.print("[imu] raw2D=");
      for (int i = 0; i < 14; i++) Serial.printf("%02X ", acc[i]);
      Serial.println();
    }
  } else if (line == "wake") {
    for (int i = 0; i < 5; i++) {
      bool wok = i2cbus.writeReg(0x68, 0x06, 0x01);
      delay(10);
      uint8_t pm = 0;
      bool rok = i2cbus.readRegs(0x68, 0x06, &pm, 1);
      Serial.printf("[wake] wr ok=%d rd ok=%d PWR1=0x%02X\n", wok, rok, pm);
      Serial.flush();
    }
  } else if (line == "i2ctest") {
    int p0 = 0, p6 = 0, p2d = 0, wok = 0, rok = 0;
    uint8_t last6 = 0;
    for (int i = 0; i < 30; i++) {
      uint8_t who = 0;
      if (i2cbus.readRegs(0x68, 0x00, &who, 1) && who == 0xEA) p0++;
      delay(15);
      uint8_t pm = 0;
      if (i2cbus.readRegs(0x68, 0x06, &pm, 1)) { p6++; last6 = pm; }
      delay(15);
      uint8_t b[14];
      if (i2cbus.readRegs(0x68, 0x2D, b, 14)) p2d++;
      delay(15);
    }
    for (int i = 0; i < 10; i++) {
      if (i2cbus.writeReg(0x68, 0x06, 0x01)) wok++;
      delay(10);
      uint8_t pm = 0;
      if (i2cbus.readRegs(0x68, 0x06, &pm, 1) && !(pm & 0x40)) rok++;
      delay(10);
    }
    Serial.printf("[i2ctest] reg00=%d/30 reg06=%d/30(last=%02X) reg2D=%d/30 wr06=%d/10 wake=%d/10\n",
                  p0, p6, last6, p2d, wok, rok);
    Serial.flush();
  } else if (line == "wtest") {
    uint8_t r = 0;
    i2cbus.readRegs(0x68, 0x7F, &r, 1);
    Serial.printf("[wtest] bank before=%02X\n", r);
    bool w1 = i2cbus.writeReg(0x68, 0x7F, 0x20);
    delay(5);
    i2cbus.readRegs(0x68, 0x7F, &r, 1);
    Serial.printf("[wtest] wr bank20 ok=%d readback=%02X\n", w1, r);
    bool w2 = i2cbus.writeReg(0x68, 0x7F, 0x00);
    delay(5);
    i2cbus.readRegs(0x68, 0x7F, &r, 1);
    Serial.printf("[wtest] wr bank00 ok=%d readback=%02X\n", w2, r);
    bool w3 = i2cbus.writeReg(0x68, 0x06, 0x80);
    delay(120);
    i2cbus.readRegs(0x68, 0x06, &r, 1);
    Serial.printf("[wtest] wr reset80 ok=%d PWR1=%02X\n", w3, r);
    bool w4 = i2cbus.writeReg(0x68, 0x06, 0x01);
    delay(10);
    i2cbus.readRegs(0x68, 0x06, &r, 1);
    Serial.printf("[wtest] wr wake01 ok=%d PWR1=%02X\n", w4, r);
    for (int i = 0; i < 4; i++) {
      uint8_t bk = 0;
      i2cbus.readRegs(0x68, 0x7F, &bk, 1);
      bool w = i2cbus.writeReg(0x68, 0x06, 0x01);
      delay(20);
      uint8_t p1 = 0;
      i2cbus.readRegs(0x68, 0x06, &p1, 1);
      Serial.printf("[wtest] wake try%d bank=%02X wr=%d PWR1=%02X\n", i, bk, w, p1);
    }
    bool w5 = i2cbus.writeReg(0x68, 0x07, 0x00);
    delay(5);
    uint8_t p2 = 0;
    i2cbus.readRegs(0x68, 0x07, &p2, 1);
    Serial.printf("[wtest] wr PWR2(07)=00 ok=%d readback=%02X\n", w5, p2);
    bool w6 = i2cbus.writeReg(0x68, 0x06, 0x00);
    delay(20);
    i2cbus.readRegs(0x68, 0x06, &r, 1);
    Serial.printf("[wtest] wr wake00 ok=%d PWR1=%02X\n", w6, r);
    Serial.flush();
  } else if (line == "wake2") {
    for (int i = 0; i < 20; i++) {
      bool w = i2cbus.writeReg(0x68, 0x06, 0x01);
      delay(10);
      uint8_t p1 = 0, b[14] = {0};
      bool r1 = i2cbus.readRegs(0x68, 0x06, &p1, 1);
      bool r2 = i2cbus.readRegs(0x68, 0x2D, b, 14);
      int16_t az = (b[4] << 8) | b[5];
      Serial.printf("[wake2] %d wr=%d rd1=%d PWR1=%02X rd2=%d az=%d\n", i, w, r1, p1, r2, az);
      Serial.flush();
      if (r1 && !(p1 & 0x40) && az != 0) break;
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n[boot] setup start");
  params.load();
  pwm.begin();
  rcin.begin();
  gps.begin();
  i2cbus.begin(PIN_I2C0_SDA, PIN_I2C0_SCL, 100000);
  delay(500);  // ICM20948 上电稳定后再探测，否则 WHO_AM_I 读不到
  int t = params.get().imu_type;
  if (t == 1 && m9250.begin()) {
    imuP = &m9250;
    magP = &m9250;
  } else if (t == 2) {
    bool ok = false;
    for (int i = 0; i < 6 && !ok; i++) {
      ok = i20948.begin();
      if (!ok) delay(50);
    }
    if (ok) {
      imuP = &i20948;
      magP = &i20948;
    }
  } else {
    if (legacyImu.begin()) imuP = &legacyImu;
    if (legacyMag.begin()) magP = &legacyMag;
  }
  Serial.print("[rccar] imu_type=");
  Serial.print(t);
  Serial.print(" imu=");
  Serial.println(imuP ? "ok" : "NONE");

  String ssid = "RCCAR-" + String(static_cast<uint32_t>(ESP.getEfuseMac() & 0xFFFF), HEX);
  // STA 模式：热点常开 + 同时连家里路由器（连不上也不影响热点）
  wifiPrefs.begin("wifi", false);
  int wmode = wifiPrefs.getInt("mode", 0);
  String staSsid = wifiPrefs.getString("ssid", "");
  String staPass = wifiPrefs.getString("pass", "");
  bool trySta = wmode == 1 && staSsid.length() > 0;
  if (trySta) WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(ssid.c_str());
  if (trySta) {
    WiFi.begin(staSsid.c_str(), staPass.c_str());
    Serial.print("[rccar] STA connecting ");
    Serial.println(staSsid);
  }
  wslink.begin();
  Serial.print("[rccar] AP ");
  Serial.print(ssid);
  Serial.print(" ip ");
  Serial.println(WiFi.softAPIP());
  Serial.println("[rccar] ws://192.168.4.1/ws  dashboard http://192.168.4.1/");

  proto.registerCommand("wifi.set", [](JsonObject data, JsonObject resp) {
    String ss = data["ssid"] | "";
    String pw = data["pass"] | "";
    int md = data["mode"] | 0;
    applyWifi(md, ss, pw);
    resp["mode"] = md;
    resp["ssid"] = ss;
    return true;
  });
  proto.registerCommand("wifi.get", [](JsonObject, JsonObject resp) {
    resp["mode"] = wifiPrefs.getInt("mode", 0);
    resp["ssid"] = wifiPrefs.getString("ssid", "");
    bool sta = WiFi.status() == WL_CONNECTED;
    resp["sta"] = sta;
    resp["ip"] = sta ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
    resp["rssi"] = sta ? WiFi.RSSI() : 0;
    return true;
  });

  xTaskCreatePinnedToCore(wdTask, "wd", 2048, nullptr, 2, nullptr, 0);
  nextTick = micros();
}

void loop() {
  if (static_cast<int32_t>(micros() - nextTick) < 0) return;
  nextTick += 5000;
  step++;

  // I2C 读取限速 ≤100Hz：legacy 驱动在背靠背事务下会卡死总线，≥10ms 间隔才稳
  static uint8_t imuFail = 0;
  static uint16_t imuZero = 0;
  if (step % 4 == 0 && imuP) {  // 50Hz
    ImuSample is;
    if (imuP->read(is)) {
      imuFail = 0;
      bool allzero = is.ax == 0 && is.ay == 0 && is.az == 0 && is.gyro_z_rps == 0;
      if (allzero) {
        // 芯片仍在睡眠：后台周期性重试唤醒，成功一次即永久清醒
        if (++imuZero >= 10 && params.get().imu_type == 2) {
          i20948.ensureAwake();
          imuZero = 0;
        }
      } else {
        imuZero = 0;
        nav.onImu(is);
        app.onImu(is);
        lastGyro = is.gyro_z_rps;
      }
    } else if (++imuFail >= 3) {
      recoverImuBus();
      imuFail = 0;
    }
  }
  if (step % 8 == 2 && magP) {  // 25Hz，与 IMU 错开 ≥10ms
    MagSample ms;
    if (magP->read(ms)) nav.onMag(ms);
  }
  if (step % 20 == 0) {
    GpsFix f;
    gps.poll(f);
    nav.onGps(f);
    nav.tick();
    app.setTrickMode(nav.trickActive());
    Pose np = nav.pose();
    app.setLocalPos(static_cast<float>(np.x), static_cast<float>(np.y),
                    nav.frame().valid());
    float bv;
    if (batt.read(bv)) app.setBattery(bv, true);
    if (nav.active()) {
      app.setInternalThrottle(nav.throttle());
      app.setInternalSteer(nav.steer());
    }
    if (nav.finished()) app.requestMode(Mode::MANUAL);
    proto.sendTelemetry();
  }
  if (step % 200 == 0) {
    const GpsFix& f = app.gpsFix();
    const PwmCommand& o = app.lastOutput();
    Serial.printf("[st] %s gps=%d/%d h=%.1f esc=%u str=%u imu=%d pan=%u tilt=%u lf=%d lr=%d bat=%.1f\n",
                  modeName(app.mode()), f.valid, f.sats,
                  nav.heading() * 180.0 / M_PI, o.esc_us, o.steer_us,
                  imuP != nullptr, o.pan_us, o.tilt_us, o.light_front, o.light_rear,
                  app.batteryVolts());
  }
  if (step % 2 == 0) {
    RangeReading rr;  // ToF 未接(M6)：-1 → 避障安全层不介入
    app.setRange(rr);
    app.setHeadingState(nav.headingValid(), nav.heading(), lastGyro);
    app.controlTick();
    Mode cm = app.mode();
    if (cm != Mode::AUTO && cm != Mode::RTH && nav.trickActive()) nav.stopTrick();
    lastCtrl = millis();
    started = true;
  }
  wslink.poll();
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
  if (wslink.takeReboot()) {
    pwm.safe();
    Serial.println("[ota] firmware ok, rebooting");
    Serial.flush();
    delay(200);
    ESP.restart();
  }
  proto.tick();
}