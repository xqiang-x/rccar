#include "platform/sim/link_sim.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>

#include "core/comms/ws_codec.h"

namespace rc {
namespace sim {

TcpWsLink::TcpWsLink(uint16_t port) {
  listen_fd_ = socket(AF_INET, SOCK_STREAM, 0);
  if (listen_fd_ < 0) return;
  int one = 1;
  setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_ANY);
  addr.sin_port = htons(port);
  if (bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0 ||
      listen(listen_fd_, 4) < 0) {
    close(listen_fd_);
    listen_fd_ = -1;
    return;
  }
  fcntl(listen_fd_, F_SETFL, O_NONBLOCK);
}

TcpWsLink::~TcpWsLink() {
  for (auto& c : clients_) close(c.fd);
  if (listen_fd_ >= 0) close(listen_fd_);
}

void TcpWsLink::drop(size_t i) {
  close(clients_[i].fd);
  clients_.erase(clients_.begin() + i);
}

void TcpWsLink::poll() {
  if (listen_fd_ < 0) return;
  for (;;) {
    int fd = accept(listen_fd_, nullptr, nullptr);
    if (fd < 0) break;
    fcntl(fd, F_SETFL, O_NONBLOCK);
    clients_.push_back({fd, "", false});
  }
  char tmp[4096];
  for (size_t i = 0; i < clients_.size();) {
    Client& c = clients_[i];
    ssize_t n = recv(c.fd, tmp, sizeof(tmp), 0);
    if (n > 0) c.buf.append(tmp, n);
    bool dead = (n == 0) || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK);

    if (!c.handshaked) {
      std::string key;
      if (ws::parseHandshakeKey(c.buf, key)) {
        std::string resp = ws::handshakeResponse(key);
        if (write(c.fd, resp.data(), resp.size()) < 0) dead = true;
        c.buf.erase(0, c.buf.find("\r\n\r\n") + 4);
        c.handshaked = true;
      } else if (c.buf.size() > 8192) {
        dead = true;
      }
    }
    while (!dead && c.handshaked) {
      ws::FrameType type;
      std::string payload;
      int used = ws::decodeFrame(c.buf, type, payload);
      if (used <= 0) {
        if (used < 0) dead = true;
        break;
      }
      c.buf.erase(0, used);
      if (type == ws::FrameType::TEXT) {
        inbox_.push_back(payload);
      } else if (type == ws::FrameType::PING) {
        std::string pong = ws::encodeFrame(ws::FrameType::PONG, payload);
        if (write(c.fd, pong.data(), pong.size()) < 0) dead = true;
      } else if (type == ws::FrameType::CLOSE) {
        dead = true;
      }
    }
    if (dead) {
      drop(i);
    } else {
      i++;
    }
  }
}

void TcpWsLink::send(const std::string& text) {
  std::string frame = ws::encodeText(text);
  for (auto& c : clients_) {
    if (c.handshaked) {
      ssize_t n = write(c.fd, frame.data(), frame.size());
      (void)n;
    }
  }
}

bool TcpWsLink::receive(std::string& out) {
  if (inbox_.empty()) return false;
  out = inbox_.front();
  inbox_.pop_front();
  return true;
}

}  // namespace sim
}  // namespace rc