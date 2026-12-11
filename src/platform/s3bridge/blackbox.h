#pragma once
#include <Arduino.h>
#include <LittleFS.h>
#include <WiFi.h>

#include <string>

namespace rc {

// 黑匣子：JSONL 日志写 LittleFS（spiffs 分区 1.5MB），默认关闭。
// 手机经 Web 仪表盘或 WS log.set 开启；开关存 NVS，重启沿用。
// 只在 loop 任务调用，100Hz 控制任务不接触 flash。
class BlackBox {
 public:
  void begin(uint32_t now_ms);  // 读开关；关闭时不动 flash，仅累加 boot 计数
  bool setEnabled(bool on, uint32_t now_ms);
  bool enabled() const { return enabled_; }
  bool mounted() const { return mounted_; }
  uint32_t bootCount() const { return boot_; }

  void appendEvent(const std::string& event_json, uint32_t now_ms);
  void appendSnapshot(const std::string& fields_json, uint32_t now_ms);
  void tick(uint32_t now_ms);
  void flush();

  bool streamHttp(WiFiClient& c);
  bool clear();
  size_t fileSize(int idx) const;
  size_t totalBytes() const { return fileSize(0) + fileSize(1); }

 private:
  bool mount_();
  bool startLogging_(uint32_t now_ms);
  bool reopen_();
  void closeFile_();
  void writeLine_(const std::string& line);
  void rotate_();
  void writeBoot_();
  static const char* path(int idx) { return idx ? "/bb1.log" : "/bb0.log"; }

  bool enabled_ = false;
  bool mounted_ = false;
  bool file_ok_ = false;
  bool boot_logged_ = false;
  uint32_t boot_ = 0;
  File file_;
  char buf_[2048];
  size_t len_ = 0;
  uint32_t last_flush_ms_ = 0;
  uint32_t last_open_try_ms_ = 0;
};

}  // namespace rc