// 主机 SITL 测试桩：PX4 SIH ⇄ UDP MAVLink(本地 14540 → 127.0.0.1:14580) ⇄ MavlinkBridge ⇄ BridgeApp
// stdin 输入 JSON 命令行，stdout 输出 JSON 响应/事件/遥测行，stderr 打运行日志。
// 控制任务行为对齐 S3 固件：100Hz 混合器 → RC_CHANNELS_OVERRIDE；10Hz 遥测。
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <deque>
#include <string>

#include "app/bridge_app.h"
#include "core/comms/mavlink_bridge.h"
#include "core/safety/obstacle_guard.h"
#include "core/safety/range_cap.h"
#include "hal/interfaces.h"

using namespace rc;

namespace {

class HostClock : public IClock {
 public:
  uint32_t millis() override {
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                  std::chrono::steady_clock::now() - t0_).count();
    return static_cast<uint32_t>(ms);
  }

 private:
  std::chrono::steady_clock::time_point t0_ = std::chrono::steady_clock::now();
};

class HostStorage : public IStorage {
 public:
  bool load(const char*, void*, size_t) override { return false; }
  bool save(const char*, const void*, size_t) override { return false; }
};

// stdin 行 → JSON 命令；stdout 行 ← JSON 响应/事件/遥测
class StdioLink : public ILink {
 public:
  StdioLink() {
    int fl = fcntl(STDIN_FILENO, F_GETFL, 0);
    if (fl >= 0) fcntl(STDIN_FILENO, F_SETFL, fl | O_NONBLOCK);
  }

  void send(const std::string& text) override {
    std::fwrite(text.data(), 1, text.size(), stdout);
    std::fputc('\n', stdout);
    std::fflush(stdout);
  }
  bool hasClients() override { return true; }
  bool receive(std::string& out) override {
    if (lines_.empty() && !eof_) pump();
    if (lines_.empty()) return false;
    out = std::move(lines_.front());
    lines_.pop_front();
    return true;
  }

 private:
  void pump() {
    char buf[512];
    for (;;) {
      ssize_t n = ::read(STDIN_FILENO, buf, sizeof(buf));
      if (n > 0) {
        pending_.append(buf, static_cast<size_t>(n));
        continue;
      }
      if (n == 0) eof_ = true;
      break;
    }
    size_t p;
    while ((p = pending_.find('\n')) != std::string::npos) {
      std::string line = pending_.substr(0, p);
      pending_.erase(0, p + 1);
      if (!line.empty() && line.back() == '\r') line.pop_back();
      if (!line.empty()) lines_.push_back(std::move(line));
    }
  }

  std::string pending_;
  std::deque<std::string> lines_;
  bool eof_ = false;
};

// PX4 SITL offboard 实例：本地绑 14580，回发 14540（px4-rc.mavlink）
class UdpMavPort : public IMavlinkPort {
 public:
  bool begin(uint16_t local_port, uint16_t remote_port) {
    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) return false;
    int one = 1;
    ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    local.sin_port = htons(local_port);
    if (::bind(fd_, reinterpret_cast<sockaddr*>(&local), sizeof(local)) != 0)
      return false;
    remote_ = {};
    remote_.sin_family = AF_INET;
    remote_.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    remote_.sin_port = htons(remote_port);
    return true;
  }

  void write(const uint8_t* data, size_t len) override {
    ::sendto(fd_, data, len, 0, reinterpret_cast<const sockaddr*>(&remote_),
             sizeof(remote_));
  }
  int read(uint8_t* buf, size_t max) override {
    ssize_t n = ::recv(fd_, buf, max, MSG_DONTWAIT);
    return n > 0 ? static_cast<int>(n) : 0;
  }

 private:
  int fd_ = -1;
  sockaddr_in remote_{};
};

}  // namespace

int main() {
  HostClock clk;
  HostStorage sto;
  ParamStore params(&sto);
  params.load();
  StdioLink link;
  UdpMavPort port;
  if (!port.begin(14540, 14580)) {
    std::fprintf(stderr, "[sitl] udp bind 14540 failed\n");
    return 1;
  }
  MavlinkBridge mav(&port, &clk, &link);
  BridgeApp app({&params, &clk, &link, &mav});
  app.begin();
  ObstacleGuard guard(params.get());
  int mock_front = -1, mock_rear = -1;
  float mock_front_f = -1, mock_rear_f = -1;
  float mock_front_ramp = 0, mock_rear_ramp = 0;  // mm/s，模拟车辆匀速驶近/远离
  app.registerCommand("mock.range", [&](JsonObject data, JsonObject resp) {
    mock_front = data["front_mm"] | -1;
    mock_rear = data["rear_mm"] | -1;
    mock_front_f = static_cast<float>(mock_front);
    mock_rear_f = static_cast<float>(mock_rear);
    mock_front_ramp = data["front_ramp_mmps"] | 0.0f;
    mock_rear_ramp = data["rear_ramp_mmps"] | 0.0f;
    resp["front_mm"] = mock_front;
    resp["rear_mm"] = mock_rear;
    resp["front_ramp_mmps"] = mock_front_ramp;
    resp["rear_ramp_mmps"] = mock_rear_ramp;
    return true;
  });
  std::fprintf(stderr, "[sitl] harness ready (udp 14540 <-> 127.0.0.1:14580)\n");

  uint32_t next_manual = 0, next_tele = 0;
  MixResult mix;
  AuxController::Output aux;
  for (;;) {
    uint32_t now = clk.millis();

    if (now - next_manual >= 10) {  // 100Hz：模拟控制任务下发 RC override
      next_manual = now;
      if (mock_front_ramp != 0.0f) {
        mock_front_f += mock_front_ramp * 0.01f;
        if (mock_front_f < 30) mock_front_f = 30;
        if (mock_front_f > 8000) mock_front_f = 8000;
        mock_front = static_cast<int>(mock_front_f);
      }
      if (mock_rear_ramp != 0.0f) {
        mock_rear_f += mock_rear_ramp * 0.01f;
        if (mock_rear_f < 30) mock_rear_f = 30;
        if (mock_rear_f > 8000) mock_rear_f = 8000;
        mock_rear = static_cast<int>(mock_rear_f);
      }
      RcFrame rc;                   // 无物理遥控，走手机摇杆/中位+failsafe
      mix = app.mixer().mix(rc, now, link.hasClients());
      if (params.get().tof_enable) {
        uint16_t mid = static_cast<uint16_t>(params.get().pwm_esc_mid);
        int mm = mix.esc_us > mid ? mock_front : mock_rear;
        mix.esc_us = capEscTowardRange(mix.esc_us, mm, mid, guard);
      }
      app.speedCal().update(mix.esc_us, mock_front, mock_rear,
                            static_cast<uint16_t>(params.get().pwm_esc_mid), now);
      mav.sendManual(mix.esc_us, mix.steer_us);
    }

    if (now - next_tele >= 100) {  // 10Hz 遥测
      next_tele = now;
      app.setFrontMm(mock_front);
      app.setRearMm(mock_rear);
      mav.setRanges(mock_front, mock_rear);  // ToF → PX4 DISTANCE_SENSOR（避障模块）
      aux = app.aux().update(now, mix.esc_us, 0.0f, mix.steer_us, mix.failsafe);
      app.sendTelemetry(mix, aux);
    }

    app.tick();
    ::usleep(1000);
  }
  return 0;
}