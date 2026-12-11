#pragma once
#include <WiFi.h>
#include <WiFiUdp.h>
#include <deque>
#include <functional>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "core/comms/tx_queue.h"
#include "hal/interfaces.h"

namespace rc {
namespace esp32hal {

// 80 端口复用：GET /ws → WebSocket 升级；PUT /ota → 流式刷固件；其余 GET → 仪表盘页面
// UDP 8899：收到 "RCCAR_DISCOVER" 回 {name,ip,port}，供 App 自动探测
// 下行发送由独立低优先级任务执行：socket 写慢时只积压/丢帧，绝不阻塞控制环
class Esp32Link : public ILink {
 public:
  explicit Esp32Link(const std::string& dashboard) : dashboard_(dashboard) {}
  void begin();
  void poll();
  void send(const std::string& text) override;
  void sendLowPriority(const std::string& text) override;
  bool hasClients() override;
  bool receive(std::string& out) override;
  size_t txBytes();      // 待发队列字节数（诊断）
  size_t txDepth();      // 待发帧数（诊断）
  size_t clientCount();  // 已握手且在线的 WS 客户端数（诊断）
  bool otaActive();      // OTA 传输中（loop 任务据此暂停 I2C/flash 轮询）

  using GetHandler = std::function<bool(WiFiClient&)>;
  void setGetHandler(const std::string& path, GetHandler h) {
    get_handlers_[path] = std::move(h);
  }
  void setHttpEventListener(std::function<void(const char*)> h) {
    http_event_ = std::move(h);
  }
  bool takeReboot() {
    bool r = reboot_;
    reboot_ = false;
    return r;
  }

 private:
  struct Client {
    WiFiClient c;
    std::string buf;
    bool ws = false;
    bool ota = false;
    size_t ota_total = 0, ota_done = 0;
    uint32_t ota_ms = 0;
  };
  void discoverPoll();
  void httpReply(Client& cl, int code, const std::string& body);
  void otaFinish(Client& cl);
  void enqueue(std::string data, bool low);
  static void txTask(void* arg);
  void txLoop();
  WiFiServer server_{80};
  WiFiUDP udp_;
  std::vector<Client> clients_;
  std::deque<std::string> inbox_;
  std::string dashboard_;
  bool reboot_ = false;
  bool ota_run_ = false;
  TxQueue txq_{8192};
  std::map<std::string, GetHandler> get_handlers_;
  std::function<void(const char*)> http_event_;
  SemaphoreHandle_t txq_mu_ = nullptr;    // 保护 txq_
  SemaphoreHandle_t tx_wake_ = nullptr;   // 有新帧时唤醒发送任务
  SemaphoreHandle_t clients_mu_ = nullptr;  // 保护 clients_（发送任务快照/主循环增删）
};

}  // namespace esp32hal
}  // namespace rc