#pragma once
#include <cmath>
#include <cstring>
#include <map>
#include <random>
#include <string>
#include <vector>

#include "core/param/params.h"
#include "hal/interfaces.h"

namespace rc {
namespace sim {

class SimClock : public IClock {
 public:
  uint32_t millis() override { return now_; }
  void advance(uint32_t ms) { now_ += ms; }

 private:
  uint32_t now_ = 0;
};

class SimStorage : public IStorage {
 public:
  bool load(const char* key, void* buf, size_t len) override {
    auto it = data_.find(key);
    if (it == data_.end() || it->second.size() != len) return false;
    memcpy(buf, it->second.data(), len);
    return true;
  }
  bool save(const char* key, const void* buf, size_t len) override {
    auto& v = data_[key];
    v.assign(static_cast<const uint8_t*>(buf),
             static_cast<const uint8_t*>(buf) + len);
    return true;
  }

 private:
  std::map<std::string, std::vector<uint8_t>> data_;
};

class SimPwmOut : public IPwmOut {
 public:
  PwmCommand last;
  void write(const PwmCommand& cmd) override { last = cmd; }
};

// 模拟电池：场景直接设 pack 电压；valid=false 等价未接采样
class SimBattery {
 public:
  float volts = 8.4f;
  bool valid = false;
};

// 模拟接收机：active 时每帧刷新时间戳（等价持续收到遥控信号）
class SimRcIn : public IRcIn {
 public:
  explicit SimRcIn(IClock& clock) : clock_(clock) {}
  void set(uint16_t throttle_us, uint16_t steer_us) {
    frame_.throttle_us = throttle_us;
    frame_.steer_us = steer_us;
  }
  void setActive(bool a) { active_ = a; }
  RcFrame read() override {
    frame_.valid = active_;
    if (active_) frame_.time_ms = clock_.millis();
    return frame_;
  }

 private:
  IClock& clock_;
  RcFrame frame_;
  bool active_ = true;
};

// 自行车运动学模型：x 东 / y 北（米），heading 北为 0 顺时针
class BicycleModel {
 public:
  explicit BicycleModel(const Params& p) : p_(p) {}
  void step(const PwmCommand& cmd, float dt);

  double x = 0, y = 0, heading = 0, speed = 0, yaw_rate = 0;
  int steer_bias_us = 0;  // 机械中位偏差扰动（直线辅助验收用）
  bool blocked = false;   // 堵转模拟：轮子卡死，速度恒 0

 private:
  const Params& p_;
};

// 假 GPS：connected=有数据链路，enabled=有卫星定位。
// 无定位但链路正常 → 持续输出 valid=false 的新帧（对应"无 GPS 限速区"）；
// 链路断开 → 帧时间停止更新（对应"超时停车"）。
class SimGps : public IGps {
 public:
  SimGps(IClock& clock, const BicycleModel& model)
      : clock_(clock), model_(model), rng_(42) {}

  bool connected = true;
  bool enabled = true;
  double noise_m = 0.3;

  void tick();
  bool poll(GpsFix& out) override {
    out = fix_;
    return fix_.valid;
  }

 private:
  IClock& clock_;
  const BicycleModel& model_;
  std::mt19937 rng_;
  GpsFix fix_;
  uint32_t last_update_ = 0;
  bool first_ = true;
};

// 假 IMU：模型角速度 + 零偏 + 噪声（200Hz）
class SimImu : public IImu {
 public:
  SimImu(IClock& clock, const BicycleModel& model)
      : clock_(clock), model_(model), rng_(7) {}
  float bias_rps = 0.01f;
  float ax = 0, ay = 0, az = 1;  // 加速度注入（翻车场景：az=0,ax=1 → 侧翻90°）
  void tick() {
    std::normal_distribution<float> noise(0.0f, 0.002f);
    s_.gyro_z_rps = static_cast<float>(model_.yaw_rate) + bias_rps + noise(rng_);
    s_.ax = ax;
    s_.ay = ay;
    s_.az = az;
    s_.time_ms = clock_.millis();
  }
  bool read(ImuSample& out) override {
    out = s_;
    return true;
  }

 private:
  IClock& clock_;
  const BicycleModel& model_;
  std::mt19937 rng_;
  ImuSample s_;
};

// 假磁力计：航向 → 车体磁场分量 + 硬铁偏移 + 噪声（50Hz）
class SimMag : public IMag {
 public:
  SimMag(IClock& clock, const BicycleModel& model)
      : clock_(clock), model_(model), rng_(13) {}
  double hard_iron_x = 0.05, hard_iron_y = -0.03;
  bool sweep = false;  // 校准演示：模拟用户水平旋转一圈(6s)
  void tick() {
    std::normal_distribution<float> noise(0.0f, 0.005f);
    if (sweep) sweep_h += 2 * M_PI * 0.02 / 6.0;
    double h = sweep ? sweep_h : model_.heading;
    s_.mx = static_cast<float>(-std::sin(h) + hard_iron_x) + noise(rng_);
    s_.my = static_cast<float>(std::cos(h) + hard_iron_y) + noise(rng_);
    s_.time_ms = clock_.millis();
  }
  bool read(MagSample& out) override {
    out = s_;
    return true;
  }

 private:
  IClock& clock_;
  const BicycleModel& model_;
  std::mt19937 rng_;
  MagSample s_;
  double sweep_h = 0;
};

// 假 ToF：front/rear 可注入障碍距离（-1 = 无障碍）
class SimRange : public IRange {
 public:
  int front_mm = -1, rear_mm = -1;
  bool read(RangeReading& out) override {
    out.front_mm = front_mm;
    out.rear_mm = rear_mm;
    return true;
  }
};

// 假扫描传感器：世界系圆形障碍 → 车体前向 ±60° 极坐标距离（5° 分辨率）
class SimScan : public IScanSensor {
 public:
  SimScan(IClock& clock, const BicycleModel& model) : clock_(clock), model_(model) {}
  struct Obs {
    double x, y, r;
  };
  std::vector<Obs> obstacles;
  bool read(Scan& out) override {
    out.bins.clear();
    out.time_ms = clock_.millis();
    for (int i = 0; i < 25; i++) {
      float a = (-60 + i * 5) * static_cast<float>(M_PI) / 180.0f;
      double wa = model_.heading + a;
      double sx = std::sin(wa), cy = std::cos(wa);
      float d = 3.2f;
      for (float t = 0.1f; t < 3.2f; t += 0.05f) {
        double px = model_.x + t * sx, py = model_.y + t * cy;
        for (const auto& o : obstacles) {
          if (std::hypot(px - o.x, py - o.y) < o.r) {
            d = t;
            break;
          }
        }
        if (d < 3.2f) break;
      }
      out.bins.push_back({a, d});
    }
    return true;
  }

 private:
  IClock& clock_;
  const BicycleModel& model_;
};

}  // namespace sim
}  // namespace rc