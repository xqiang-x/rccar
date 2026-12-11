#include "platform/s3bridge/blackbox.h"

#include <Preferences.h>
#include <esp_system.h>
#include <sys/select.h>
#include <sys/socket.h>

#include <cerrno>
#include <cstdio>
#include <cstring>

namespace rc {
namespace {

constexpr size_t kMaxFileBytes = 512 * 1024;
constexpr uint32_t kFlushMs = 5000;
constexpr uint32_t kMountRetryMs = 30000;
constexpr uint32_t kOpenRetryMs = 10000;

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

void BlackBox::begin(uint32_t now_ms) {
  Preferences prefs;
  prefs.begin("bb", false);
  boot_ = prefs.getUInt("boot", 0) + 1;
  prefs.putUInt("boot", boot_);
  enabled_ = prefs.getBool("en", false);
  prefs.end();
  last_flush_ms_ = now_ms;
  if (enabled_) {
    startLogging_(now_ms);
  } else {
    Serial.println("[bb] disabled (enable from dashboard / log.set)");
  }
}

bool BlackBox::mount_() {
  if (mounted_) return true;
  if (!LittleFS.begin(false)) {
    Preferences prefs;
    prefs.begin("bb", true);
    bool formatted_once = prefs.getBool("fsinit", false);
    prefs.end();
    if (formatted_once) {
      Serial.println("[bb] mount failed (not formatting again)");
      return false;
    }
    Serial.println("[bb] first use: formatting spiffs partition");
    if (!LittleFS.begin(true)) {
      Serial.println("[bb] format/mount failed");
      return false;
    }
    prefs.begin("bb", false);
    prefs.putBool("fsinit", true);
    prefs.end();
  }
  mounted_ = true;
  return true;
}

bool BlackBox::reopen_() {
  if (!mounted_) return false;
  last_open_try_ms_ = millis();
  file_ = LittleFS.open(path(1), "a", true);
  file_ok_ = static_cast<bool>(file_);
  if (!file_ok_) Serial.println("[bb] open bb1 failed");
  return file_ok_;
}

void BlackBox::closeFile_() {
  if (file_) {
    file_.flush();
    file_.close();
  }
  file_ok_ = false;
}

bool BlackBox::startLogging_(uint32_t now_ms) {
  last_flush_ms_ = now_ms;
  if (!mount_()) return false;
  if (!file_ok_ && !reopen_()) return false;
  writeBoot_();
  return true;
}

void BlackBox::writeBoot_() {
  if (!mounted_ || !file_ok_ || boot_logged_) return;
  char line[320];
  int n = snprintf(line, sizeof(line),
                   "{\"t\":%lu,\"k\":\"e\",\"ev\":{\"event\":\"bb.boot\",\"data\":"
                   "{\"boot\":%u,\"reset\":%d,\"heap\":%u,\"build\":\"%s %s\"}}}\n",
                   static_cast<unsigned long>(millis()), boot_,
                   static_cast<int>(esp_reset_reason()),
                   static_cast<unsigned>(ESP.getFreeHeap()), __DATE__, __TIME__);
  if (n <= 0) return;
  size_t w = file_.write(reinterpret_cast<const uint8_t*>(line),
                         static_cast<size_t>(n));
  file_.flush();
  boot_logged_ = (w == static_cast<size_t>(n));
}

void BlackBox::writeLine_(const std::string& line) {
  if (!enabled_ || !mounted_ || line.empty()) return;
  if (line.size() + 1 > sizeof(buf_)) return;  // 超长单行直接丢弃
  if (len_ + line.size() + 1 > sizeof(buf_)) flush();
  if (!file_ok_ && !reopen_()) return;
  if (len_ + line.size() + 1 > sizeof(buf_)) return;
  memcpy(buf_ + len_, line.data(), line.size());
  len_ += line.size();
  buf_[len_++] = '\n';
  if (len_ >= 1800) flush();
}

void BlackBox::flush() {
  last_flush_ms_ = millis();
  if (len_ == 0) return;
  if (!enabled_ || !mounted_) {
    len_ = 0;
    return;
  }
  if (!file_ok_ && !reopen_()) {
    len_ = 0;  // 写不进去就丢，避免缓冲无限增长阻塞控制 loop
    return;
  }
  size_t w = file_.write(reinterpret_cast<const uint8_t*>(buf_), len_);
  file_.flush();
  len_ = 0;
  if (w == 0) {
    closeFile_();
    return;
  }
  if (file_.size() > kMaxFileBytes) rotate_();
}

void BlackBox::rotate_() {
  closeFile_();
  bool ok = true;
  if (LittleFS.exists(path(0))) ok = LittleFS.remove(path(0));
  if (ok && LittleFS.exists(path(1))) ok = LittleFS.rename(path(1), path(0));
  if (!ok) {
    Serial.println("[bb] rotate failed, truncating bb1");
    file_ = LittleFS.open(path(1), "w", true);
    if (file_) file_.close();
  }
  if (!reopen_()) return;
  char line[96];
  int n = snprintf(line, sizeof(line),
                   "{\"t\":%lu,\"k\":\"e\",\"ev\":{\"event\":\"%s\"}}\n",
                   static_cast<unsigned long>(millis()),
                   ok ? "bb.rotate" : "bb.rotate_fail");
  if (n > 0) file_.write(reinterpret_cast<const uint8_t*>(line), static_cast<size_t>(n));
  file_.flush();
}

void BlackBox::appendEvent(const std::string& event_json, uint32_t now_ms) {
  if (!enabled_) return;
  writeLine_("{\"t\":" + std::to_string(now_ms) + ",\"k\":\"e\",\"ev\":" +
             event_json + "}");
}

void BlackBox::appendSnapshot(const std::string& fields_json, uint32_t now_ms) {
  if (!enabled_) return;
  writeLine_("{\"t\":" + std::to_string(now_ms) + ",\"k\":\"s\"," + fields_json + "}");
}

void BlackBox::tick(uint32_t now_ms) {
  if (!enabled_) return;
  if (!mounted_) {
    if (now_ms - last_open_try_ms_ >= kMountRetryMs) {
      last_open_try_ms_ = now_ms;
      if (!startLogging_(now_ms)) return;
    } else {
      return;
    }
  }
  if (!file_ok_) {
    if (now_ms - last_open_try_ms_ >= kOpenRetryMs) reopen_();
    return;
  }
  if (now_ms - last_flush_ms_ >= kFlushMs) flush();
}

bool BlackBox::setEnabled(bool on, uint32_t now_ms) {
  Preferences prefs;
  prefs.begin("bb", false);
  prefs.putBool("en", on);
  prefs.end();
  if (on) {
    enabled_ = true;
    bool ok = startLogging_(now_ms);
    if (ok) {
      writeLine_("{\"t\":" + std::to_string(now_ms) +
                 ",\"k\":\"e\",\"ev\":{\"event\":\"bb.on\"}}");
      flush();
    } else {
      Serial.println("[bb] enable failed");
    }
    return ok;
  }
  writeLine_("{\"t\":" + std::to_string(now_ms) +
             ",\"k\":\"e\",\"ev\":{\"event\":\"bb.off\"}}");
  flush();
  closeFile_();
  enabled_ = false;
  Serial.println("[bb] disabled");
  return true;
}

bool BlackBox::streamHttp(WiFiClient& c) {
  flush();
  File f0, f1;
  size_t s0 = 0, s1 = 0;
  if (mounted_) {
    f0 = LittleFS.open(path(0), "r");
    f1 = LittleFS.open(path(1), "r");
    if (f0) s0 = f0.size();
    if (f1) s1 = f1.size();
  }
  std::string hdr =
      "HTTP/1.1 200 OK\r\nContent-Type: text/plain; charset=utf-8\r\n"
      "Content-Disposition: attachment; filename=\"rccar-log.txt\"\r\n"
      "Content-Length: " +
      std::to_string(s0 + s1) + "\r\nConnection: close\r\n\r\n";
  bool ok = writeAll(c, hdr.data(), hdr.size(), 1000);
  auto pump = [&](File& f) {
    if (!ok || !f) return;
    uint8_t b[2048];
    while (f.available()) {
      int n = f.read(b, sizeof(b));
      if (n <= 0) break;
      if (!writeAll(c, b, static_cast<size_t>(n), 2000)) {
        ok = false;
        break;
      }
    }
    f.close();
  };
  pump(f0);
  pump(f1);
  return ok;
}

bool BlackBox::clear() {
  if (!mount_()) return false;
  flush();
  closeFile_();
  bool ok = true;
  if (LittleFS.exists(path(0))) ok = LittleFS.remove(path(0)) && ok;
  if (LittleFS.exists(path(1))) ok = LittleFS.remove(path(1)) && ok;
  boot_logged_ = false;
  if (enabled_) {
    if (reopen_()) {
      writeBoot_();
      flush();
    } else {
      ok = false;
    }
  }
  return ok;
}

size_t BlackBox::fileSize(int idx) const {
  if (!mounted_) return 0;
  File f = LittleFS.open(path(idx), "r");
  if (!f) return 0;
  size_t s = f.size();
  f.close();
  return s;
}

}  // namespace rc