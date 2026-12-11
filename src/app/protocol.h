#pragma once
#include <ArduinoJson.h>

#include <deque>
#include <functional>
#include <map>
#include <string>

#include "app/nav_controller.h"
#include "app/vehicle_app.h"
#include "core/param/params.h"
#include "hal/interfaces.h"

namespace rc {

// JSON 协议：信封 {cmd, seq, data} → 响应 {cmd, seq, ok, data}；事件 {event, data}。
// 新增命令 = registerCommand 加一个 handler（扩展点②）。
class Protocol {
 public:
  struct Deps {
    ParamStore* params;
    NavController* nav;
    VehicleApp* app;
    IClock* clock;
    ILink* link;
  };

  explicit Protocol(const Deps& deps);

  void tick();           // 收消息分发 + 手机摇杆心跳超时 + 事件推送
  void sendTelemetry();  // 10Hz
  void sendScan();       // 5Hz 极坐标扫描（仪表盘）
  void sendGrid();       // 2Hz 占用栅格 base64（仪表盘）

  using Handler = std::function<bool(JsonObject data, JsonObject resp)>;
  void registerCommand(const std::string& cmd, Handler h) { handlers_[cmd] = h; }

 private:
  void handle(const std::string& text);
  void registerBuiltins();

  Deps deps_;
  std::map<std::string, Handler> handlers_;
  bool manual_ = false;
  uint32_t last_manual_ms_ = 0;
  bool finished_seen_ = false;
  int batt_seen_ = 0;
  int safety_seen_ = 0;
};

// 进程内回环链路：单元测试/自动验收用
class QueueLink : public ILink {
 public:
  std::deque<std::string> inbox, outbox;
  void send(const std::string& t) override { outbox.push_back(t); }
  bool receive(std::string& out) override {
    if (inbox.empty()) return false;
    out = inbox.front();
    inbox.pop_front();
    return true;
  }
};

}  // namespace rc