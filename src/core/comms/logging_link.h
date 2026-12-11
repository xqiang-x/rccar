#pragma once
#include <functional>
#include <string>
#include <utility>

#include "hal/interfaces.h"

namespace rc {

// ILink 装饰器：消息照常转发；含 "event" 的 JSON 旁路给日志 sink（黑匣子）。
// sink 只做内存缓冲，不回调 link，无递归。
class LoggingLink : public ILink {
 public:
  using Sink = std::function<void(const std::string&)>;

  LoggingLink(ILink* inner, Sink sink)
      : inner_(inner), sink_(std::move(sink)) {}

  void send(const std::string& text) override {
    inner_->send(text);
    tap(text);
  }
  void sendLowPriority(const std::string& text) override {
    inner_->sendLowPriority(text);
    tap(text);
  }
  bool hasClients() override { return inner_->hasClients(); }
  bool receive(std::string& out) override { return inner_->receive(out); }

 private:
  void tap(const std::string& text) {
    if (sink_ && text.find("\"event\"") != std::string::npos) sink_(text);
  }

  ILink* inner_;
  Sink sink_;
};

}  // namespace rc