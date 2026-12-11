#include "platform/esp32/link_esp32.h"

#include <Update.h>
#include <sys/select.h>
#include <sys/socket.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cstdlib>
#include <cstring>

#include "core/comms/ws_codec.h"

namespace rc {
namespace esp32hal {
namespace {

// NetworkClient::write() 只要有一次部分成功就重置重试计数（10 次×1s），
// 对不读数据的客户端可无限期阻塞发送任务。这里统一走带硬截止的非阻塞 send，
// 超时即判定该客户端卡死并断开（由 poll 清理，客户端自行重连）。
bool writeAll(WiFiClient& c, const void* data, size_t n, uint32_t budget_ms) {
  int fd = c.fd();
  if (fd < 0) return false;
  const uint8_t* p = static_cast<const uint8_t*>(data);
  uint32_t start = millis();
  while (n) {
    ssize_t w = ::send(fd, p, n, MSG_DONTWAIT);
    if (w > 0) {
      p += w;
      n -= static_cast<size_t>(w);
      continue;
    }
    if (w < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      if (millis() - start >= budget_ms) return false;
      fd_set set;
      FD_ZERO(&set);
      FD_SET(fd, &set);
      timeval tv{0, 10000};
      ::select(fd + 1, nullptr, &set, nullptr, &tv);
      continue;
    }
    return false;
  }
  return true;
}

}  // namespace

void Esp32Link::begin() {
  txq_mu_ = xSemaphoreCreateMutex();
  tx_wake_ = xSemaphoreCreateBinary();
  clients_mu_ = xSemaphoreCreateMutex();
  xTaskCreatePinnedToCore(txTask, "wsTx", 4096, this, 2, nullptr, 0);
  server_.begin();
  udp_.begin(8899);
}

void Esp32Link::enqueue(std::string data, bool low) {
  if (!txq_mu_) return;
  xSemaphoreTake(txq_mu_, portMAX_DELAY);
  txq_.push(std::move(data), low);
  xSemaphoreGive(txq_mu_);
  xSemaphoreGive(tx_wake_);
}

void Esp32Link::txTask(void* arg) { static_cast<Esp32Link*>(arg)->txLoop(); }

// 只有本任务写 WS socket：慢客户端只会拖住它自己，控制环和其他链路不受影响
void Esp32Link::txLoop() {
  for (;;) {
    xSemaphoreTake(tx_wake_, portMAX_DELAY);
    std::string frame;
    for (;;) {
      bool have = false;
      if (xSemaphoreTake(txq_mu_, portMAX_DELAY) == pdPASS) {
        have = txq_.pop(frame);
        xSemaphoreGive(txq_mu_);
      }
      if (!have) break;
      std::vector<WiFiClient> ws;
      if (xSemaphoreTake(clients_mu_, portMAX_DELAY) == pdPASS) {
        for (auto& cl : clients_)
          if (cl.ws && cl.c.connected()) ws.push_back(cl.c);
        xSemaphoreGive(clients_mu_);
      }
      for (auto& c : ws) {
        // 单帧单客户端 30ms 发不完 → 客户端卡死，断开让其重连，绝不拖住后续帧
        if (!writeAll(c, frame.data(), frame.size(), 30)) {
          Serial.printf("[ws] drop stalled client (%u B)\n", static_cast<unsigned>(frame.size()));
          c.stop();
        }
      }
    }
  }
}

static size_t contentLength(const std::string& hdr) {
  std::string low = hdr;
  for (auto& ch : low) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
  size_t p = low.find("content-length:");
  if (p == std::string::npos) return 0;
  return static_cast<size_t>(std::strtoul(hdr.c_str() + p + 15, nullptr, 10));
}

void Esp32Link::httpReply(Client& cl, int code, const std::string& body) {
  const char* st = code == 200 ? "OK"
                   : code == 400 ? "Bad Request"
                   : code == 408 ? "Request Timeout"
                                 : "Internal Server Error";
  std::string resp = "HTTP/1.1 " + std::to_string(code) + " " + st +
                     "\r\nContent-Type: application/json\r\nContent-Length: " +
                     std::to_string(body.size()) + "\r\nConnection: close\r\n\r\n" + body;
  if (!writeAll(cl.c, resp.data(), resp.size(), 1000)) cl.c.stop();
}

void Esp32Link::otaFinish(Client& cl) {
  ota_run_ = false;
  if (Update.end(true)) {
    if (http_event_) http_event_("ota.ok");
    httpReply(cl, 200, "{\"ok\":true}");
    reboot_ = true;
  } else {
    if (http_event_) http_event_("ota.fail");
    httpReply(cl, 500, "{\"ok\":false,\"error\":\"verify\"}");
  }
}

void Esp32Link::discoverPoll() {
  int n = udp_.parsePacket();
  if (n <= 0) return;
  char buf[64];
  int len = udp_.read(buf, sizeof(buf) - 1);
  if (len <= 0) return;
  buf[len] = '\0';
  if (std::strncmp(buf, "RCCAR_DISCOVER", 14) != 0) return;
  bool sta = (WiFi.getMode() & WIFI_STA) && WiFi.status() == WL_CONNECTED;
  IPAddress ip = sta ? WiFi.localIP() : WiFi.softAPIP();
  String resp = "{\"name\":\"rccar\",\"ip\":\"" + ip.toString() +
                "\",\"ap_ip\":\"" + WiFi.softAPIP().toString() + "\",\"port\":80}";
  udp_.beginPacket(udp_.remoteIP(), udp_.remotePort());
  udp_.write(reinterpret_cast<const uint8_t*>(resp.c_str()), resp.length());
  udp_.endPacket();
}

void Esp32Link::poll() {
  discoverPoll();
  WiFiClient nc = server_.available();
  if (nc && xSemaphoreTake(clients_mu_, portMAX_DELAY) == pdPASS) {
    clients_.push_back({nc, "", false});
    xSemaphoreGive(clients_mu_);
  }

  for (size_t i = 0; i < clients_.size();) {
    Client& cl = clients_[i];
    if (!cl.c.connected()) {
      if (cl.ota) {
        if (cl.ota_done >= cl.ota_total) {
          otaFinish(cl);
        } else {
          Update.abort();
          ota_run_ = false;
          if (http_event_) http_event_("ota.fail");
        }
      }
      if (xSemaphoreTake(clients_mu_, portMAX_DELAY) == pdPASS) {
        clients_.erase(clients_.begin() + i);
        xSemaphoreGive(clients_mu_);
      }
      continue;
    }
    if (!cl.ota) {
      while (cl.c.available() && cl.buf.size() < 8192) {
        char b[256];
        int n = cl.c.read(reinterpret_cast<uint8_t*>(b), sizeof(b));
        if (n <= 0) break;
        cl.buf.append(b, n);
      }
    }
    bool dead = false;
    if (cl.ota) {
      // 固件体直接流式写 flash，不进内存缓冲
      while (cl.c.available() && cl.ota_done < cl.ota_total) {
        uint8_t b[512];
        size_t want = std::min<size_t>(sizeof(b), cl.ota_total - cl.ota_done);
        int n = cl.c.read(b, want);
        if (n <= 0) break;
        cl.ota_ms = millis();
        if (Update.write(b, n) != static_cast<size_t>(n)) {
          Update.abort();
          ota_run_ = false;
          if (http_event_) http_event_("ota.fail");
          httpReply(cl, 500, "{\"ok\":false,\"error\":\"flash write\"}");
          dead = true;
          break;
        }
        cl.ota_done += n;
      }
      if (!dead) {
        if (cl.ota_done >= cl.ota_total) {
          otaFinish(cl);
          dead = true;
        } else if (millis() - cl.ota_ms > 10000) {
          Update.abort();
          ota_run_ = false;
          if (http_event_) http_event_("ota.fail");
          httpReply(cl, 408, "{\"ok\":false,\"error\":\"timeout\"}");
          dead = true;
        }
      }
    } else if (!cl.ws) {
      std::string key;
      if (ws::parseHandshakeKey(cl.buf, key)) {
        std::string resp = ws::handshakeResponse(key);
        if (!writeAll(cl.c, resp.data(), resp.size(), 300)) dead = true;
        cl.buf.erase(0, cl.buf.find("\r\n\r\n") + 4);
        cl.ws = true;
      } else {
        size_t hdr = cl.buf.find("\r\n\r\n");
        if (hdr != std::string::npos) {
          if (cl.buf.compare(0, 9, "PUT /ota ") == 0) {
            size_t len = contentLength(cl.buf.substr(0, hdr));
            if (len == 0 || !Update.begin(len)) {
              httpReply(cl, 400, "{\"ok\":false,\"error\":\"begin\"}");
              dead = true;
            } else {
              cl.ota = true;
              cl.ota_total = len;
              cl.ota_ms = millis();
              ota_run_ = true;
              if (http_event_) http_event_("ota.start");
              size_t body = hdr + 4;
              size_t n = std::min(cl.buf.size() - body, len);
              if (n && Update.write(reinterpret_cast<uint8_t*>(const_cast<char*>(cl.buf.data()) + body), n) != n) {
                Update.abort();
                ota_run_ = false;
                if (http_event_) http_event_("ota.fail");
                httpReply(cl, 500, "{\"ok\":false,\"error\":\"flash write\"}");
                cl.ota = false;
                dead = true;
              } else {
                cl.ota_done = n;
              }
              cl.buf.clear();
            }
          } else {
            std::string req = cl.buf.substr(0, hdr);
            std::string path;
            if (req.compare(0, 4, "GET ") == 0) {
              size_t e = req.find(' ', 4);
              path = req.substr(4, e == std::string::npos ? std::string::npos : e - 4);
              size_t q = path.find('?');
              if (q != std::string::npos) path.erase(q);
            }
            auto it = get_handlers_.find(path);
            if (it != get_handlers_.end()) {
              it->second(cl.c);
            } else {
              std::string resp =
                  "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n"
                  "Content-Length: " +
                  std::to_string(dashboard_.size()) + "\r\nConnection: close\r\n\r\n" +
                  dashboard_;
              writeAll(cl.c, resp.data(), resp.size(), 1500);
            }
            dead = true;  // HTTP 短连接
          }
        } else if (cl.buf.size() >= 8192) {
          dead = true;
        }
      }
    }
    while (!dead && cl.ws) {
      ws::FrameType type;
      std::string payload;
      int used = ws::decodeFrame(cl.buf, type, payload);
      if (used <= 0) {
        if (used < 0) dead = true;
        break;
      }
      cl.buf.erase(0, used);
      if (type == ws::FrameType::TEXT) {
        if (inbox_.size() < 64) inbox_.push_back(std::move(payload));  // 防刷命令积压
      } else if (type == ws::FrameType::PING) {
        std::string pong = ws::encodeFrame(ws::FrameType::PONG, payload);
        if (!writeAll(cl.c, pong.data(), pong.size(), 20)) dead = true;
      } else if (type == ws::FrameType::CLOSE) {
        dead = true;
      }
    }
    if (dead) {
      cl.c.stop();
      if (xSemaphoreTake(clients_mu_, portMAX_DELAY) == pdPASS) {
        clients_.erase(clients_.begin() + i);
        xSemaphoreGive(clients_mu_);
      }
    } else {
      i++;
    }
  }
}

void Esp32Link::send(const std::string& text) { enqueue(ws::encodeText(text), false); }

void Esp32Link::sendLowPriority(const std::string& text) {
  enqueue(ws::encodeText(text), true);
}

bool Esp32Link::hasClients() {
  bool any = false;
  if (clients_mu_ && xSemaphoreTake(clients_mu_, pdMS_TO_TICKS(5)) == pdPASS) {
    for (auto& cl : clients_)
      if (cl.ws && cl.c.connected()) {
        any = true;
        break;
      }
    xSemaphoreGive(clients_mu_);
  }
  return any;
}

bool Esp32Link::receive(std::string& out) {
  if (inbox_.empty()) return false;
  out = inbox_.front();
  inbox_.pop_front();
  return true;
}

size_t Esp32Link::txBytes() {
  size_t v = 0;
  if (txq_mu_ && xSemaphoreTake(txq_mu_, pdMS_TO_TICKS(5)) == pdPASS) {
    v = txq_.bytes();
    xSemaphoreGive(txq_mu_);
  }
  return v;
}

size_t Esp32Link::txDepth() {
  size_t v = 0;
  if (txq_mu_ && xSemaphoreTake(txq_mu_, pdMS_TO_TICKS(5)) == pdPASS) {
    v = txq_.size();
    xSemaphoreGive(txq_mu_);
  }
  return v;
}

size_t Esp32Link::clientCount() {
  size_t v = 0;
  if (clients_mu_ && xSemaphoreTake(clients_mu_, pdMS_TO_TICKS(5)) == pdPASS) {
    for (auto& cl : clients_)
      if (cl.ws && cl.c.connected()) v++;
    xSemaphoreGive(clients_mu_);
  }
  return v;
}

bool Esp32Link::otaActive() { return ota_run_; }

}  // namespace esp32hal
}  // namespace rc