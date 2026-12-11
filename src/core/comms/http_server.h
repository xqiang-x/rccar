#pragma once
#include <atomic>
#include <string>
#include <thread>

namespace rc {

// 极简 POSIX HTTP 服务：只服务一个内嵌页面（仪表盘），其余 404
class HttpServer {
 public:
  HttpServer(int port, const std::string& body);
  ~HttpServer();
  bool ok() const { return listen_fd_ >= 0; }

 private:
  void loop();
  int listen_fd_ = -1;
  std::string body_;
  std::thread th_;
  std::atomic<bool> run_{true};
};

}  // namespace rc