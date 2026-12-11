#pragma once
#include <deque>
#include <string>
#include <vector>

#include "hal/interfaces.h"

namespace rc {
namespace sim {

// POSIX TCP + WebSocket 服务端（与真机共用 core/comms/ws_codec）
class TcpWsLink : public ILink {
 public:
  explicit TcpWsLink(uint16_t port);
  ~TcpWsLink() override;
  bool ok() const { return listen_fd_ >= 0; }

  void poll();  // accept / 握手 / 收帧
  void send(const std::string& text) override;
  bool receive(std::string& out) override;

 private:
  struct Client {
    int fd = -1;
    std::string buf;
    bool handshaked = false;
  };
  void drop(size_t i);

  int listen_fd_ = -1;
  std::vector<Client> clients_;
  std::deque<std::string> inbox_;
};

}  // namespace sim
}  // namespace rc