#include "platform/s3bridge/sgpm61.h"

#include <cstdio>
#include <cstring>

#include "platform/s3bridge/hal_s3.h"

namespace rc {
namespace s3hal {

void Sgpm61::begin(uint32_t baud) {
  cap_len_ = 0;
  cap_head_ = 0;
  rx_bytes_ = 0;
  errors_ = 0;
  proto_ = 0;
  valid_ = false;
  restart(baud);
}

void Sgpm61::restart(uint32_t baud) {
  Serial0.end();
  Serial0.setRxBufferSize(1024);
  Serial0.begin(baud, SERIAL_8N1, PIN_IMU_RX, PIN_IMU_TX);
  baud_ = baud;
}

void Sgpm61::pushByte(uint8_t b) {
  if (cap_len_ < kCap) {
    cap_[(cap_head_ + cap_len_) % kCap] = b;
    ++cap_len_;
  } else {
    cap_[cap_head_] = b;
    cap_head_ = (cap_head_ + 1) % kCap;
  }
}

void Sgpm61::poll(uint32_t now_ms) {
  (void)now_ms;
  int guard = 0;
  while (Serial0.available() && guard++ < 512) {
    const int c = Serial0.read();
    if (c < 0) {
      ++errors_;
      break;
    }
    const uint8_t b = static_cast<uint8_t>(c);
    ++rx_bytes_;
    pushByte(b);
  }
  valid_ = false;
}

int Sgpm61::probe(ProbeResult out[4]) {
  static constexpr uint32_t kBauds[] = {9600, 115200, 230400, 460800};
  const uint32_t configured = baud_;
  int n = 0;
  for (uint32_t baud : kBauds) {
    restart(baud);
    delay(250);
    ProbeResult r;
    r.baud = baud;
    while (Serial0.available() && r.bytes < 4096) {
      const int c = Serial0.read();
      if (c < 0) break;
      ++r.bytes;
      if (r.first_len < sizeof(r.first))
        r.first[r.first_len++] = static_cast<uint8_t>(c);
    }
    out[n++] = r;
  }
  restart(configured);
  return n;
}

String Sgpm61::captureHex() const {
  String s;
  char hex[3];
  for (int i = 0; i < cap_len_; ++i) {
    snprintf(hex, sizeof(hex), "%02X", cap_[(cap_head_ + i) % kCap]);
    s += hex;
  }
  return s;
}

}  // namespace s3hal
}  // namespace rc