#include "core/comms/http_server.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstring>

namespace rc {

HttpServer::HttpServer(int port, const std::string& body) : body_(body) {
  listen_fd_ = socket(AF_INET, SOCK_STREAM, 0);
  if (listen_fd_ < 0) return;
  int one = 1;
  setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_ANY);
  addr.sin_port = htons(static_cast<uint16_t>(port));
  if (bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0 ||
      listen(listen_fd_, 8) < 0) {
    close(listen_fd_);
    listen_fd_ = -1;
    return;
  }
  th_ = std::thread(&HttpServer::loop, this);
}

void HttpServer::loop() {
  while (run_) {
    pollfd p{listen_fd_, POLLIN, 0};
    if (poll(&p, 1, 200) <= 0) continue;
    int fd = accept(listen_fd_, nullptr, nullptr);
    if (fd < 0) continue;
    char buf[4096];
    std::string req;
    while (req.find("\r\n\r\n") == std::string::npos && req.size() < 8192) {
      ssize_t n = recv(fd, buf, sizeof(buf), 0);
      if (n <= 0) break;
      req.append(buf, n);
    }
    bool root = req.compare(0, 5, "GET /") == 0 || req.compare(0, 10, "GET /index") == 0;
    std::string resp;
    if (root) {
      resp = "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n"
             "Content-Length: " +
             std::to_string(body_.size()) + "\r\nConnection: close\r\n\r\n" + body_;
    } else {
      resp = "HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
    }
    ssize_t off = 0;
    while (off < static_cast<ssize_t>(resp.size())) {
      ssize_t n = send(fd, resp.data() + off, resp.size() - off, MSG_NOSIGNAL);
      if (n <= 0) break;
      off += n;
    }
    close(fd);
  }
}

HttpServer::~HttpServer() {
  run_ = false;
  if (th_.joinable()) th_.join();
  if (listen_fd_ >= 0) close(listen_fd_);
}

}  // namespace rc