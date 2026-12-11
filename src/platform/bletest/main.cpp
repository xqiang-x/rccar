// 独立 BLE 电调测试：扫描 → 连接 ae3a → 订阅 ae3c → 握手 → 120ms 轮询遥测
// 烧录：pio run -e esp32s3_bletest -t upload
// 看输出：pio device monitor -e esp32s3_bletest（/dev/ttyACM1 @115200）
#include <Arduino.h>
#include <NimBLEDevice.h>

#include <algorithm>
#include <cstring>
#include <string>

namespace {

// 广播标记：AD type 0xFF + "mjx..."
const uint8_t kMjx[] = {0x6D, 0x6A, 0x78};                            // "mjx"
const uint8_t kMjxFoc[] = {0x6D, 0x6A, 0x78, 0x46, 0x4F, 0x43};        // "mjxFOC" 旧协议
const uint8_t kMjxEsc[] = {0x6D, 0x6A, 0x78, 0x5F, 0x65, 0x73, 0x63};  // "mjx_esc" 新协议

// 旧协议（STX + CRC-16/XMODEM）
const uint8_t kHsOld[] = {0x02, 0x01, 0x00, 0x00, 0x00, 0x03};    // 握手
const uint8_t kInfoOld[] = {0x02, 0x01, 0x1F, 0xE3, 0xDE, 0x03};  // 读设备信息
const uint8_t kPollOld[] = {0x02, 0x01, 0x04, 0x40, 0x84, 0x03};  // 读遥测
// 新协议（'E' + 累加和）
const uint8_t kHsNew[] = {0x45, 0x05, 0x04, 0x01};
const uint8_t kPollNew[] = {0x45, 0x04, 0x04, 0x00};

float g_last_v = -1;
uint32_t g_last_erpm = 0;
float g_last_dir = 0;
float g_last_t1 = 0, g_last_t2 = 0;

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

void hex(const uint8_t* d, size_t n) {
  for (size_t i = 0; i < n; i++) Serial.printf("%02X ", d[i]);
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

// 旧协议遥测（[2]==4）：温度 [3..6]、方向 [23..24]、eRPM [25..28]、电压 [29..30]
void parseOld(const uint8_t* f, size_t n) {
  if (n < 6 || f[n - 1] != 0x03) {
    Serial.println("  ! 帧尾异常");
    return;
  }
  const uint16_t want = static_cast<uint16_t>((f[n - 3] << 8) | f[n - 2]);
  const uint16_t got = crc16Xmodem(f + 2, n - 5);
  Serial.printf("  crc=%04X %s\n", got, got == want ? "OK" : "BAD");

  if (f[2] == 0x04 && n >= 31) {
    const float t1 = be16(f + 3) / 10.0f, t2 = be16(f + 5) / 10.0f;
    const float dir = static_cast<int16_t>(be16(f + 23)) / 10.0f;
    const uint32_t erpm = be32(f + 25);
    const float v = be16(f + 29) / 10.0f;
    g_last_t1 = t1;
    g_last_t2 = t2;
    g_last_dir = dir;
    g_last_erpm = erpm;
    g_last_v = v;
    Serial.printf("[遥测] 温度=%.1f/%.1f C 方向=%.1f eRPM=%u 电压=%.1f V (机械RPM≈%.0f @4极)\n",
                  t1, t2, dir, static_cast<unsigned>(erpm), v, erpm * 2.0f / 4.0f);
  } else if (f[2] == 0x00 && f[3] == 0x06) {
    char name[40] = {0};
    size_t k = 0;
    for (size_t i = 5; i < n && k < sizeof(name) - 1; i++) {
      if (f[i] == 0x2F || f[i] < 0x20 || f[i] > 0x7E) break;
      name[k++] = static_cast<char>(f[i]);
    }
    Serial.printf("[设备信息] len=%u name=\"%s\"\n", static_cast<unsigned>(n), name);
  }
}

// 新协议遥测（cmd=0）：状态 [4]、油门 [5]、eRPM [6..7]LE、电压 [8..9]LE 0.01V
void parseNew(const uint8_t* f, size_t n) {
  if (n < 4) return;
  uint8_t sum = 0;
  for (size_t i = 2; i < n; i++) sum += f[i];
  Serial.printf("  sum=%02X %s\n", sum, sum == f[1] ? "OK" : "BAD");

  if (f[3] == 0x00 && n >= 15) {
    const uint16_t erpm = static_cast<uint16_t>((f[6] | (f[7] << 8))) * 10;
    const float v = static_cast<uint16_t>(f[8] | (f[9] << 8)) * 0.01f;
    g_last_t1 = f[10] - 30;
    g_last_t2 = f[11] - 30;
    g_last_erpm = erpm;
    g_last_v = v;
    Serial.printf("[遥测] 状态=%u 油门=%u%% eRPM=%u 电压=%.2f V 温度=%d/%d C\n", f[4] & 3,
                  f[5] * 100 / 250, erpm, v, f[10] - 30, f[11] - 30);
  } else if (f[3] == 0x01 && n >= 19) {
    char name[14] = {0};
    std::memcpy(name, f + 6, 13);
    Serial.printf("[设备信息] name=\"%s\"\n", name);
  }
}

uint32_t g_frames = 0;

void onNotify(NimBLERemoteCharacteristic*, uint8_t* data, size_t len, bool) {
  ++g_frames;
  if (g_frames <= 3) {  // 前 3 帧打印原始字节，之后只看解析结果
    Serial.printf("[ntf#%u] ", static_cast<unsigned>(g_frames));
    hex(data, len);
    Serial.println();
  }
  if (len && data[0] == 0x02) parseOld(data, len);
  else if (len && data[0] == 0x45) parseNew(data, len);
}

// ---------------- 扫描 ----------------
bool g_haveTarget = false;
bool g_oldProto = false;
NimBLEAddress g_target;
std::string g_name;
uint32_t g_devices = 0;

class ScanCb : public NimBLEScanCallbacks {
 public:
  void onResult(const NimBLEAdvertisedDevice* dev) override {
    ++g_devices;
    const std::string name = dev->haveName() ? dev->getName() : std::string();
    std::string mfg;
    if (dev->haveManufacturerData()) mfg = dev->getManufacturerData();
    const char* proto = classify(name, mfg);
    if (!proto) return;

    Serial.printf("[esc] %s rssi=%d name=\"%s\" mfg=", dev->getAddress().toString().c_str(),
                  dev->getRSSI(), name.c_str());
    hex(reinterpret_cast<const uint8_t*>(mfg.data()), mfg.size());
    Serial.printf(" => %s\n", proto);
    if (!g_haveTarget) {
      g_target = dev->getAddress();
      g_oldProto = std::strstr(proto, "OLD") != nullptr;
      g_name = name;
      g_haveTarget = true;
      Serial.println("=> 选中，准备连接");
    }
  }
};

// ---------------- 连接与轮询 ----------------
NimBLEClient* g_cli = nullptr;
NimBLERemoteCharacteristic* g_wr = nullptr;
NimBLERemoteCharacteristic* g_nt = nullptr;
bool g_writeNr = true;  // ae3b 仅支持无响应写；带响应写在对方不回时永久阻塞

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
}

bool connectEsc() {
  NimBLEDevice::setMTU(517);  // 电调遥测帧最长 31B，默认 MTU 23 会被截断
  g_cli = NimBLEDevice::createClient();
  if (!g_cli) return false;
  Serial.printf("连接 %s (%s)...\n", g_target.toString().c_str(), g_name.c_str());
  if (!g_cli->connect(g_target)) {
    Serial.println("连接失败");
    dropClient();
    return false;
  }
  Serial.println("已连接");
  if (g_cli->getMTU() < 34) g_cli->exchangeMTU();
  Serial.printf("MTU=%u\n", g_cli->getMTU());

  NimBLERemoteService* svc = g_cli->getService(NimBLEUUID("0000ae3a-0000-1000-8000-00805f9b34fb"));
  if (!svc) {
    Serial.println("服务 ae3a 未找到");
    dropClient();
    return false;
  }
  g_wr = svc->getCharacteristic(NimBLEUUID("0000ae3b-0000-1000-8000-00805f9b34fb"));
  g_nt = svc->getCharacteristic(NimBLEUUID("0000ae3c-0000-1000-8000-00805f9b34fb"));
  if (!g_wr || !g_nt) {
    Serial.println("特征 ae3b/ae3c 未找到");
    dropClient();
    return false;
  }
  g_writeNr = g_wr->canWriteNoResponse();
  Serial.printf("ae3b write=%d writeNR=%d | ae3c notify=%d indicate=%d | 写方式=%s\n",
                g_wr->canWrite(), g_writeNr, g_nt->canNotify(), g_nt->canIndicate(),
                g_writeNr ? "无响应" : "带响应");
  Serial.printf("handle wr=%u nt=%u conn=%u\n", g_wr->getHandle(), g_nt->getHandle(),
                g_cli->getConnHandle());
  if (!g_nt->subscribe(true, onNotify)) {
    Serial.println("订阅 ae3c 通知失败");
    dropClient();
    return false;
  }
  Serial.println("ae3c 通知已订阅");
  return true;
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(800);
  Serial.println("\n=== SNAIL ESC BLE TEST ===");
  Serial.println("扫描 -> 连接 -> 握手 -> 120ms 轮询遥测");

  NimBLEDevice::init("rccar-bletest");
  NimBLEScan* scan = NimBLEDevice::getScan();
  static ScanCb cb;
  scan->setScanCallbacks(&cb, false);
  scan->setActiveScan(true);
  scan->setInterval(100);
  scan->setWindow(99);
  scan->start(0, true);
}

void loop() {
  enum State { SCAN, CONNECT, POLL };
  static State state = SCAN;
  static uint32_t next_poll = 0, retry_at = 0;

  if (state == SCAN) {
    if (g_haveTarget) {
      NimBLEDevice::getScan()->stop();
      state = CONNECT;
      return;
    }
    if (millis() >= retry_at) {
      if (!NimBLEDevice::getScan()->isScanning()) NimBLEDevice::getScan()->start(0, true);
      retry_at = millis() + 5000;
    }
    delay(10);
    return;
  }

  if (state == CONNECT) {
    if (!connectEsc()) {
      delay(2000);
      state = SCAN;
      retry_at = 0;
      return;
    }
    const uint8_t* hs = g_oldProto ? kHsOld : kHsNew;
    const size_t hsl = g_oldProto ? sizeof(kHsOld) : sizeof(kHsNew);
    for (int i = 0; i < 20; i++) {  // 协议要求连接后 20 次 × 200ms 握手
      writeEsc(hs, hsl);
      delay(200);
    }
    if (g_oldProto) {
      writeEsc(kInfoOld, sizeof(kInfoOld));
      delay(300);
      writeEsc(kInfoOld, sizeof(kInfoOld));
      delay(300);
    }
    state = POLL;
    next_poll = millis();
    Serial.println("握手完成，开始轮询遥测");
    return;
  }

  // POLL
  static uint32_t status_at = 0, poll_fail = 0;
  if (!g_cli || !g_cli->isConnected()) {
    Serial.println("连接断开，重新扫描");
    dropClient();
    g_haveTarget = false;
    state = SCAN;
    retry_at = 0;
    return;
  }
  const uint32_t now = millis();
  if (static_cast<int32_t>(now - next_poll) >= 0) {
    next_poll = now + 120;
    const uint8_t* poll = g_oldProto ? kPollOld : kPollNew;
    const size_t plen = g_oldProto ? sizeof(kPollOld) : sizeof(kPollNew);
    if (!writeEsc(poll, plen) && (++poll_fail % 16 == 1)) {
      Serial.printf("! 轮询写失败 x%u\n", static_cast<unsigned>(poll_fail));
    }
  }
  if (now - status_at >= 2000) {
    status_at = now;
    Serial.printf("[status] conn=%d mtu=%u nr=%d frames=%u fail=%u V=%.1f eRPM=%u dir=%.1f T=%.1f/%.1f\n",
                  g_cli->isConnected(), g_cli->getMTU(), g_writeNr, static_cast<unsigned>(g_frames),
                  static_cast<unsigned>(poll_fail), g_last_v, static_cast<unsigned>(g_last_erpm),
                  g_last_dir, g_last_t1, g_last_t2);
  }
  delay(2);
}