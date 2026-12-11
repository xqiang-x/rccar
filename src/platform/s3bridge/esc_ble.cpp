#include "platform/s3bridge/esc_ble.h"

#include <Arduino.h>
#include <NimBLEDevice.h>

#include <algorithm>
#include <cstring>
#include <string>

namespace rc {
namespace s3hal {
namespace {

constexpr uint32_t kPollMs = 120;
constexpr uint32_t kFreshMs = 2000;
constexpr uint32_t kHsIntervalMs = 200;
constexpr int kHsCount = 20;

// 广播标记：AD type 0xFF + "mjx..."
const uint8_t kMjx[] = {0x6D, 0x6A, 0x78};                            // "mjx"
const uint8_t kMjxFoc[] = {0x6D, 0x6A, 0x78, 0x46, 0x4F, 0x43};        // "mjxFOC" 旧协议
const uint8_t kMjxEsc[] = {0x6D, 0x6A, 0x78, 0x5F, 0x65, 0x73, 0x63};  // "mjx_esc" 新协议

// 旧协议（STX + CRC-16/XMODEM）
const uint8_t kHsOld[] = {0x02, 0x01, 0x00, 0x00, 0x00, 0x03};
const uint8_t kInfoOld[] = {0x02, 0x01, 0x1F, 0xE3, 0xDE, 0x03};
const uint8_t kPollOld[] = {0x02, 0x01, 0x04, 0x40, 0x84, 0x03};
// 新协议（'E' + 累加和）
const uint8_t kHsNew[] = {0x45, 0x05, 0x04, 0x01};
const uint8_t kPollNew[] = {0x45, 0x04, 0x04, 0x00};

const NimBLEUUID kSvcUuid("0000ae3a-0000-1000-8000-00805f9b34fb");
const NimBLEUUID kWrUuid("0000ae3b-0000-1000-8000-00805f9b34fb");
const NimBLEUUID kNtUuid("0000ae3c-0000-1000-8000-00805f9b34fb");

portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
EscTelemetry g_telem;  // g_mux 保护

volatile bool g_enabled = true;  // 手机端可关：置 false 后任务断开并停止扫描
volatile bool g_haveTarget = false;
bool g_oldProto = false;
NimBLEAddress g_target;
char g_devName[32] = {0};
bool g_loggedFrame = false;
bool g_loggedInfo = false;
uint32_t g_pollFailRun = 0;

NimBLEClient* g_cli = nullptr;
NimBLERemoteCharacteristic* g_wr = nullptr;
NimBLERemoteCharacteristic* g_nt = nullptr;
bool g_writeNr = true;  // ae3b 仅支持无响应写；带响应写在对方不回时永久阻塞

bool contains(const std::string& hay, const uint8_t* needle, size_t n) {
  return std::search(hay.begin(), hay.end(), needle, needle + n) != hay.end();
}

const char* classify(const std::string& name, const std::string& mfg) {
  if (contains(mfg, kMjxFoc, sizeof(kMjxFoc))) return "OLD(mjxFOC)";
  const bool nameE = !name.empty() && name[0] == 'E';
  if (nameE && contains(mfg, kMjx, sizeof(kMjx))) {
    return contains(mfg, kMjxEsc, sizeof(kMjxEsc)) ? "NEW(mjx_esc)" : "NEW(nameE+mjx)";
  }
  return nullptr;
}

uint16_t crc16Xmodem(const uint8_t* d, size_t n) {
  uint16_t crc = 0;
  for (size_t i = 0; i < n; i++) {
    crc ^= static_cast<uint16_t>(d[i]) << 8;
    for (int b = 0; b < 8; b++)
      crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                           : static_cast<uint16_t>(crc << 1);
  }
  return crc;
}

uint16_t be16(const uint8_t* p) { return static_cast<uint16_t>((p[0] << 8) | p[1]); }
uint32_t be32(const uint8_t* p) {
  return (static_cast<uint32_t>(p[0]) << 24) | (static_cast<uint32_t>(p[1]) << 16) |
         (static_cast<uint32_t>(p[2]) << 8) | p[3];
}

void countFail() {
  portENTER_CRITICAL(&g_mux);
  ++g_telem.fail;
  portEXIT_CRITICAL(&g_mux);
}

// 旧协议遥测（[2]==4）：温度 [3..6]、方向 [23..24]、eRPM [25..28]、电压 [29..30]
void parseOld(const uint8_t* f, size_t n) {
  if (n < 6 || f[n - 1] != 0x03) return;
  if (f[2] == 0x04 && n >= 31) {
    const uint16_t want = static_cast<uint16_t>((f[n - 3] << 8) | f[n - 2]);
    if (crc16Xmodem(f + 2, n - 5) != want) {
      countFail();
      return;
    }
    const float t1 = be16(f + 3) / 10.0f, t2 = be16(f + 5) / 10.0f;
    const float dir = static_cast<int16_t>(be16(f + 23)) / 10.0f;
    const int32_t erpm = static_cast<int32_t>(be32(f + 25));
    const float v = be16(f + 29) / 10.0f;
    portENTER_CRITICAL(&g_mux);
    g_telem.temp1 = t1;
    g_telem.temp2 = t2;
    g_telem.duty = dir;
    g_telem.erpm = erpm;
    g_telem.volts = v;
    g_telem.last_ms = millis();
    ++g_telem.frames;
    portEXIT_CRITICAL(&g_mux);
    if (!g_loggedFrame) {
      g_loggedFrame = true;
      Serial.printf("[esc] telemetry up: %.1f/%.1fC dir=%.1f eRPM=%d %.1fV\n", t1, t2, dir,
                    erpm, v);
    }
  } else if (f[2] == 0x00 && f[3] == 0x06) {
    char name[40] = {0};
    size_t k = 0;
    for (size_t i = 5; i < n && k < sizeof(name) - 1; i++) {
      if (f[i] == 0x2F || f[i] < 0x20 || f[i] > 0x7E) break;
      name[k++] = static_cast<char>(f[i]);
    }
    if (!g_loggedInfo) {
      g_loggedInfo = true;
      Serial.printf("[esc] info \"%s\"\n", name);
    }
  }
}

// 新协议遥测（cmd=0）：状态 [4]、油门 [5]、eRPM [6..7]LE、电压 [8..9]LE 0.01V
void parseNew(const uint8_t* f, size_t n) {
  if (n < 4) return;
  uint8_t sum = 0;
  for (size_t i = 2; i < n; i++) sum += f[i];
  if (sum != f[1]) {
    countFail();
    return;
  }
  if (f[3] == 0x00 && n >= 15) {
    const int32_t erpm = static_cast<uint16_t>(f[6] | (f[7] << 8)) * 10;
    const float v = static_cast<uint16_t>(f[8] | (f[9] << 8)) * 0.01f;
    const float t1 = static_cast<float>(f[10] - 30);
    const float t2 = static_cast<float>(f[11] - 30);
    portENTER_CRITICAL(&g_mux);
    g_telem.temp1 = t1;
    g_telem.temp2 = t2;
    g_telem.duty = 0;
    g_telem.erpm = erpm;
    g_telem.volts = v;
    g_telem.last_ms = millis();
    ++g_telem.frames;
    portEXIT_CRITICAL(&g_mux);
    if (!g_loggedFrame) {
      g_loggedFrame = true;
      Serial.printf("[esc] telemetry up: %.0f/%.0fC eRPM=%d %.2fV\n", t1, t2, erpm, v);
    }
  } else if (f[3] == 0x01 && n >= 19) {
    char name[14] = {0};
    std::memcpy(name, f + 6, 13);
    Serial.printf("[esc] info \"%s\"\n", name);
  }
}

void onNotify(NimBLERemoteCharacteristic*, uint8_t* data, size_t len, bool) {
  if (!len) return;
  if (data[0] == 0x02) parseOld(data, len);
  else if (data[0] == 0x45) parseNew(data, len);
}

bool writeEsc(const uint8_t* d, size_t n) {
  return g_wr && g_wr->writeValue(d, n, !g_writeNr);  // 参数 response：需要应答才为 true
}

void dropClient() {
  if (g_cli) {
    g_cli->disconnect();
    NimBLEDevice::deleteClient(g_cli);
    g_cli = nullptr;
  }
  g_wr = nullptr;
  g_nt = nullptr;
  portENTER_CRITICAL(&g_mux);
  g_telem.connected = false;
  portEXIT_CRITICAL(&g_mux);
}

bool connectEsc() {
  g_cli = NimBLEDevice::createClient();
  if (!g_cli) return false;
  g_cli->setConnectTimeout(8000);
  Serial.printf("[esc] connecting %s (%s)...\n", g_target.toString().c_str(), g_devName);
  if (!g_cli->connect(g_target)) {
    Serial.println("[esc] connect failed");
    dropClient();
    return false;
  }
  if (g_cli->getMTU() < 34) g_cli->exchangeMTU();
  NimBLERemoteService* svc = g_cli->getService(kSvcUuid);
  if (!svc) {
    Serial.println("[esc] service ae3a not found");
    dropClient();
    return false;
  }
  g_wr = svc->getCharacteristic(kWrUuid);
  g_nt = svc->getCharacteristic(kNtUuid);
  if (!g_wr || !g_nt) {
    Serial.println("[esc] characteristic ae3b/ae3c not found");
    dropClient();
    return false;
  }
  g_writeNr = g_wr->canWriteNoResponse();
  if (!g_nt->subscribe(true, onNotify)) {
    Serial.println("[esc] subscribe ae3c failed");
    dropClient();
    return false;
  }
  portENTER_CRITICAL(&g_mux);
  g_telem.connected = true;
  g_telem.proto = g_oldProto ? 0 : 1;
  g_telem.volts = 0;
  g_telem.erpm = 0;
  g_telem.duty = 0;
  g_telem.temp1 = 0;
  g_telem.temp2 = 0;
  g_telem.frames = 0;
  g_telem.fail = 0;
  portEXIT_CRITICAL(&g_mux);
  g_loggedFrame = false;
  g_loggedInfo = false;
  g_pollFailRun = 0;
  Serial.printf("[esc] connected mtu=%u wr=%s\n", g_cli->getMTU(),
                g_writeNr ? "no-rsp" : "rsp");
  return true;
}

class EscScanCb : public NimBLEScanCallbacks {
 public:
  void onResult(const NimBLEAdvertisedDevice* dev) override {
    if (g_haveTarget) return;
    const std::string name = dev->haveName() ? dev->getName() : std::string();
    std::string mfg;
    if (dev->haveManufacturerData()) mfg = dev->getManufacturerData();
    const char* proto = classify(name, mfg);
    if (!proto) return;
    g_target = dev->getAddress();
    g_oldProto = std::strstr(proto, "OLD") != nullptr;
    std::strncpy(g_devName, name.c_str(), sizeof(g_devName) - 1);
    g_haveTarget = true;
    Serial.printf("[esc] found %s rssi=%d proto=%s\n", g_target.toString().c_str(),
                  dev->getRSSI(), proto);
  }
};

// 状态机：SCAN -> CONNECT -> HANDSHAKE -> POLL，断线回到 SCAN；仅本任务用 NimBLE 客户端
void escTask(void*) {
  enum State { SCAN, CONNECT, HANDSHAKE, POLL };
  State state = SCAN;
  uint32_t nextPoll = 0;
  for (;;) {
    if (!g_enabled) {
      if (g_cli) {
        Serial.println("[esc] BLE disabled by user, disconnect");
        dropClient();
      }
      if (NimBLEDevice::getScan()->isScanning()) NimBLEDevice::getScan()->stop();
      g_haveTarget = false;
      state = SCAN;
      vTaskDelay(pdMS_TO_TICKS(200));
      continue;
    }
    if (state == SCAN) {
      if (g_haveTarget) {
        NimBLEDevice::getScan()->stop();
        state = CONNECT;
        continue;
      }
      if (!NimBLEDevice::getScan()->isScanning()) NimBLEDevice::getScan()->start(0, true);
      vTaskDelay(pdMS_TO_TICKS(200));
      continue;
    }
    if (state == CONNECT) {
      if (!connectEsc()) {
        g_haveTarget = false;
        vTaskDelay(pdMS_TO_TICKS(2000));
        state = SCAN;
        continue;
      }
      state = HANDSHAKE;
      continue;
    }
    if (state == HANDSHAKE) {
      const uint8_t* hs = g_oldProto ? kHsOld : kHsNew;
      const size_t hsl = g_oldProto ? sizeof(kHsOld) : sizeof(kHsNew);
      bool ok = true;
      for (int i = 0; i < kHsCount; i++) {  // 协议要求连接后 20 次 × 200ms 握手
        if (!g_enabled || !g_cli || !g_cli->isConnected()) {
          ok = false;
          break;
        }
        writeEsc(hs, hsl);
        vTaskDelay(pdMS_TO_TICKS(kHsIntervalMs));
      }
      if (ok && g_oldProto) {
        writeEsc(kInfoOld, sizeof(kInfoOld));
        vTaskDelay(pdMS_TO_TICKS(300));
        writeEsc(kInfoOld, sizeof(kInfoOld));
        vTaskDelay(pdMS_TO_TICKS(300));
      }
      if (!ok || !g_cli || !g_cli->isConnected()) {
        dropClient();
        g_haveTarget = false;
        state = SCAN;
        continue;
      }
      state = POLL;
      nextPoll = millis();
      Serial.println("[esc] handshake done, polling 120ms");
      continue;
    }
    // POLL
    if (!g_cli || !g_cli->isConnected()) {
      Serial.println("[esc] link lost, rescan");
      dropClient();
      g_haveTarget = false;
      state = SCAN;
      continue;
    }
    const uint32_t now = millis();
    if (static_cast<int32_t>(now - nextPoll) >= 0) {
      nextPoll = now + kPollMs;
      const uint8_t* poll = g_oldProto ? kPollOld : kPollNew;
      const size_t plen = g_oldProto ? sizeof(kPollOld) : sizeof(kPollNew);
      if (writeEsc(poll, plen)) {
        g_pollFailRun = 0;
      } else {
        ++g_pollFailRun;
        countFail();
        if (g_pollFailRun == 20 || g_pollFailRun % 200 == 0)
          Serial.printf("[esc] poll write fail x%u\n", static_cast<unsigned>(g_pollFailRun));
        if (g_pollFailRun > 500) {  // ~60s 连续写失败，重建连接
          Serial.println("[esc] too many write failures, reconnect");
          dropClient();
          g_haveTarget = false;
          state = SCAN;
          continue;
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

}  // namespace

void EscBle::begin(bool enabled) {
  g_enabled = enabled;
  if (!NimBLEDevice::init("rccar-bridge")) Serial.println("[esc] BLE init failed");
  NimBLEDevice::setMTU(517);  // 旧协议遥测帧最长 31B，默认 MTU 23 会被截断
  NimBLEScan* scan = NimBLEDevice::getScan();
  static EscScanCb cb;
  scan->setScanCallbacks(&cb, false);
  scan->setActiveScan(true);
  scan->setInterval(100);
  scan->setWindow(60);  // 与 WiFi AP+STA 共存，扫描占空比 60%
  xTaskCreatePinnedToCore(escTask, "escble", 8192, nullptr, 2, nullptr, 0);
}

EscTelemetry EscBle::latest() const {
  portENTER_CRITICAL(&g_mux);
  EscTelemetry e = g_telem;
  portEXIT_CRITICAL(&g_mux);
  e.valid = e.connected && e.frames > 0 &&
            static_cast<uint32_t>(millis() - e.last_ms) < kFreshMs;
  return e;
}

void EscBle::setEnabled(bool on) { g_enabled = on; }

bool EscBle::enabled() const { return g_enabled; }

}  // namespace s3hal
}  // namespace rc