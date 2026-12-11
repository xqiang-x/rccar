#include "core/comms/ws_codec.h"

#include <cstdint>
#include <cstring>

namespace rc {
namespace ws {
namespace {

std::string sha1Raw(const std::string& msg) {
  uint32_t h[5] = {0x67452301u, 0xEFCDAB89u, 0x98BADCFEu, 0x10325476u,
                   0xC3D2E1F0u};
  std::string data = msg;
  uint64_t bits = static_cast<uint64_t>(msg.size()) * 8;
  data.push_back(static_cast<char>(0x80));
  while (data.size() % 64 != 56) data.push_back(0);
  for (int i = 7; i >= 0; i--) data.push_back(static_cast<char>(bits >> (i * 8)));

  for (size_t off = 0; off < data.size(); off += 64) {
    uint32_t w[80];
    for (int i = 0; i < 16; i++) {
      w[i] = (static_cast<uint8_t>(data[off + i * 4]) << 24) |
             (static_cast<uint8_t>(data[off + i * 4 + 1]) << 16) |
             (static_cast<uint8_t>(data[off + i * 4 + 2]) << 8) |
             static_cast<uint8_t>(data[off + i * 4 + 3]);
    }
    for (int i = 16; i < 80; i++) {
      uint32_t v = w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16];
      w[i] = (v << 1) | (v >> 31);
    }
    uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4];
    for (int i = 0; i < 80; i++) {
      uint32_t f, k;
      if (i < 20) {
        f = (b & c) | (~b & d);
        k = 0x5A827999u;
      } else if (i < 40) {
        f = b ^ c ^ d;
        k = 0x6ED9EBA1u;
      } else if (i < 60) {
        f = (b & c) | (b & d) | (c & d);
        k = 0x8F1BBCDCu;
      } else {
        f = b ^ c ^ d;
        k = 0xCA62C1D6u;
      }
      uint32_t t = ((a << 5) | (a >> 27)) + f + e + k + w[i];
      e = d;
      d = c;
      c = (b << 30) | (b >> 2);
      b = a;
      a = t;
    }
    h[0] += a;
    h[1] += b;
    h[2] += c;
    h[3] += d;
    h[4] += e;
  }
  std::string out(20, '\0');
  for (int i = 0; i < 5; i++) {
    out[i * 4] = static_cast<char>(h[i] >> 24);
    out[i * 4 + 1] = static_cast<char>(h[i] >> 16);
    out[i * 4 + 2] = static_cast<char>(h[i] >> 8);
    out[i * 4 + 3] = static_cast<char>(h[i]);
  }
  return out;
}

std::string base64(const std::string& in) {
  static const char* tbl =
      "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string out;
  int val = 0, bits = -6;
  for (unsigned char c : in) {
    val = (val << 8) + c;
    bits += 8;
    while (bits >= 0) {
      out.push_back(tbl[(val >> bits) & 0x3F]);
      bits -= 6;
    }
  }
  if (bits > -6) out.push_back(tbl[((val << 8) >> (bits + 8)) & 0x3F]);
  while (out.size() % 4) out.push_back('=');
  return out;
}

}  // namespace

bool parseHandshakeKey(const std::string& http, std::string& key) {
  size_t end = http.find("\r\n\r\n");
  if (end == std::string::npos) return false;
  const std::string needle = "Sec-WebSocket-Key:";
  size_t p = http.find(needle);
  if (p == std::string::npos || p > end) return false;
  p += needle.size();
  while (p < http.size() && http[p] == ' ') p++;
  size_t q = http.find("\r\n", p);
  if (q == std::string::npos) return false;
  key = http.substr(p, q - p);
  return !key.empty();
}

std::string handshakeResponse(const std::string& key) {
  std::string accept =
      base64(sha1Raw(key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"));
  return "HTTP/1.1 101 Switching Protocols\r\n"
         "Upgrade: websocket\r\n"
         "Connection: Upgrade\r\n"
         "Sec-WebSocket-Accept: " +
         accept + "\r\n\r\n";
}

int decodeFrame(const std::string& buf, FrameType& type, std::string& payload) {
  if (buf.size() < 2) return 0;
  uint8_t b0 = buf[0], b1 = buf[1];
  uint64_t len = b1 & 0x7F;
  size_t hdr = 2;
  if (len == 126) {
    if (buf.size() < 4) return 0;
    len = (static_cast<uint8_t>(buf[2]) << 8) | static_cast<uint8_t>(buf[3]);
    hdr = 4;
  } else if (len == 127) {
    if (buf.size() < 10) return 0;
    len = 0;
    for (int i = 0; i < 8; i++)
      len = (len << 8) | static_cast<uint8_t>(buf[2 + i]);
    hdr = 10;
  }
  bool masked = b1 & 0x80;
  if (masked) hdr += 4;
  if (len > 1024 * 1024) return -1;
  if (buf.size() < hdr + len) return 0;

  const char* mask = masked ? buf.data() + hdr - 4 : nullptr;
  payload.assign(buf.data() + hdr, static_cast<size_t>(len));
  if (masked) {
    for (size_t i = 0; i < payload.size(); i++) payload[i] ^= mask[i % 4];
  }
  switch (b0 & 0x0F) {
    case 0x1: type = FrameType::TEXT; break;
    case 0x2: type = FrameType::BINARY; break;
    case 0x8: type = FrameType::CLOSE; break;
    case 0x9: type = FrameType::PING; break;
    case 0xA: type = FrameType::PONG; break;
    default: type = FrameType::OTHER; break;
  }
  return static_cast<int>(hdr + len);
}

std::string encodeFrame(FrameType type, const std::string& payload) {
  uint8_t op = 0x1;
  switch (type) {
    case FrameType::BINARY: op = 0x2; break;
    case FrameType::CLOSE: op = 0x8; break;
    case FrameType::PING: op = 0x9; break;
    case FrameType::PONG: op = 0xA; break;
    default: break;
  }
  std::string out;
  out.push_back(static_cast<char>(0x80 | op));
  size_t n = payload.size();
  if (n < 126) {
    out.push_back(static_cast<char>(n));
  } else if (n < 65536) {
    out.push_back(static_cast<char>(126));
    out.push_back(static_cast<char>(n >> 8));
    out.push_back(static_cast<char>(n & 0xFF));
  } else {
    out.push_back(static_cast<char>(127));
    for (int i = 7; i >= 0; i--)
      out.push_back(static_cast<char>((static_cast<uint64_t>(n) >> (i * 8)) & 0xFF));
  }
  out += payload;
  return out;
}

}  // namespace ws
}  // namespace rc