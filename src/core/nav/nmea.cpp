#include "core/nav/nmea.h"

#include <cmath>
#include <cstdlib>
#include <vector>

namespace rc {
namespace {

std::vector<std::string> split(const std::string& s, char d) {
  std::vector<std::string> out;
  size_t a = 0;
  for (size_t i = 0; i <= s.size(); i++) {
    if (i == s.size() || s[i] == d) {
      out.push_back(s.substr(a, i - a));
      a = i + 1;
    }
  }
  return out;
}

// ddmm.mmmm → 度
double nmeaDeg(const std::string& v, const std::string& hemi) {
  if (v.empty()) return 0;
  double raw = std::atof(v.c_str());
  int deg = static_cast<int>(raw / 100);
  double min = raw - deg * 100;
  double d = deg + min / 60.0;
  if (hemi == "S" || hemi == "W") d = -d;
  return d;
}

bool checksumOk(const std::string& s) {
  size_t star = s.find('*');
  if (star == std::string::npos || star + 3 > s.size()) return false;
  unsigned sum = 0;
  for (size_t i = 1; i < star; i++) sum ^= static_cast<unsigned char>(s[i]);
  unsigned want = std::strtoul(s.substr(star + 1, 2).c_str(), nullptr, 16);
  return sum == want;
}

}  // namespace

void NmeaParser::feed(const char* data, size_t len) {
  for (size_t i = 0; i < len; i++) {
    char c = data[i];
    if (c == '\n') {
      feedLine(buf_);
      buf_.clear();
    } else if (c != '\r') {
      buf_.push_back(c);
      if (buf_.size() > 256) buf_.clear();
    }
  }
}

void NmeaParser::feedLine(const std::string& line) {
  if (line.size() < 6 || line[0] != '$') return;
  if (!checksumOk(line)) return;
  parse(line.substr(0, line.find('*')));
  last_ms_ = now_ms_;
}

void NmeaParser::parse(const std::string& s) {
  auto f = split(s, ',');
  if (f.size() < 10) return;
  const std::string& type = f[0];
  if (type.size() != 6) return;
  std::string kind = type.substr(3);  // $GPGGA / $GNGGA → GGA
  if (kind == "GGA" && f.size() >= 10) {
    fix_.valid = (std::atoi(f[6].c_str()) > 0);
    fix_.lat = nmeaDeg(f[2], f[3]);
    fix_.lon = nmeaDeg(f[4], f[5]);
    fix_.sats = static_cast<uint8_t>(std::atoi(f[7].c_str()));
    fix_.time_ms = now_ms_;
  } else if (kind == "RMC" && f.size() >= 9) {
    fix_.speed_mps = static_cast<float>(std::atof(f[7].c_str()) * 0.514444);
    fix_.course_rad = static_cast<float>(std::atof(f[8].c_str()) * M_PI / 180.0);
    if (f[2] == "A") {
      fix_.lat = nmeaDeg(f[3], f[4]);
      fix_.lon = nmeaDeg(f[5], f[6]);
      fix_.time_ms = now_ms_;
    }
  }
}

}  // namespace rc