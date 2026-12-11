#pragma once
#include <cstddef>
#include <deque>
#include <string>
#include <utility>

namespace rc {

// 有界文本发送队列（纯逻辑，可移植/可单测）：超容量时优先丢弃最旧的低优先级帧，
// 保证遥测积压不会挤掉命令应答；单帧超大且只有高优先级时按最旧丢弃，容量始终有界。
// 非线程安全，调用方自行加锁。
class TxQueue {
 public:
  explicit TxQueue(size_t max_bytes) : max_bytes_(max_bytes) {}

  void push(std::string data, bool low_priority) {
    bytes_ += data.size();
    q_.push_back({std::move(data), low_priority});
    while (bytes_ > max_bytes_ && !q_.empty()) {
      auto it = q_.begin();
      while (it != q_.end() && !it->low) ++it;
      if (it == q_.end()) it = q_.begin();
      bytes_ -= it->data.size();
      q_.erase(it);
    }
  }

  bool pop(std::string& out) {
    if (q_.empty()) return false;
    bytes_ -= q_.front().data.size();  // 必须在 move 前统计，move 后源串已为空
    out = std::move(q_.front().data);
    q_.pop_front();
    return true;
  }

  bool empty() const { return q_.empty(); }
  size_t bytes() const { return bytes_; }
  size_t size() const { return q_.size(); }

 private:
  struct Item {
    std::string data;
    bool low;
  };
  std::deque<Item> q_;
  size_t bytes_ = 0;
  size_t max_bytes_;
};

}  // namespace rc