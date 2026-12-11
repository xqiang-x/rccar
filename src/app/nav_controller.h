#pragma once
#include <vector>

#include "core/avoid/valley_avoid.h"
#include "core/estimate/heading_estimator.h"
#include "core/estimate/mag_cal.h"
#include "core/nav/path_follower.h"
#include "core/nav/trick_player.h"
#include "core/param/params.h"
#include "hal/interfaces.h"

namespace rc {

// 导航装配（平台无关）：传感器输入 → 位姿估计 → 循迹/返航 → 内部油门/转向指令。
// 真机 nav_task 与仿真 runner 都调用同一套。
class NavController {
 public:
  NavController(ParamStore& params, IClock& clock)
      : params_(params), clock_(clock), pursuit_(params.get()),
        avoid_(params.get()), trick_player_(params.get()) {}

  void onGps(const GpsFix& fix);
  void onImu(const ImuSample& s);
  void onMag(const MagSample& s);
  void setScan(const Scan& s) { scan_ = s; }

  // 航点为 WGS-84（协议层负责 GCJ-02→WGS-84）；需已有 home 原点
  bool uploadRoute(const std::vector<GeoPoint>& wgs);
  void start();
  void startRth();
  void stop();

  // 跟随模式：目标=手机位置（WGS-84），开到 follow_dist_m 内停住等待；
  // 目标 3s 未刷新自动停车（手机链路丢失保护）
  void startFollow();
  void stopFollow();
  void setFollowTarget(double lat, double lon);
  bool followActive() const { return follow_; }

  // 一键玩法：开环动作序列（掉头/扭一扭/前前后后/画圈），不依赖 GPS
  void startTrick(TrickId id);
  void stopTrick();
  bool trickActive() const { return trick_; }
  TrickId trickId() const { return trick_id_; }

  void tick();  // 10Hz

  bool active() const { return active_; }
  bool finished() const { return finished_; }
  float throttle() const { return cmd_.throttle; }
  float steer() const { return cmd_.steer; }
  Pose pose() const;
  const std::vector<Pt>& path() const { return pursuit_path_; }
  const LocalFrame& frame() const { return frame_; }
  double heading() const { return est_.heading(); }
  bool headingValid() const { return est_.initialized(); }
  const OccupancyGrid& grid() const { return grid_; }
  const Scan& scan() const { return scan_; }
  bool calRunning() const { return cal_.running(); }
  float calProgress() const { return cal_.progress(); }
  void calStart() { cal_.start(); }
  void calStop() { cal_.stop(); }
  bool takeCalEvent(float off[2], float scale[2]) {
    if (!cal_event_) return false;
    cal_event_ = false;
    for (int i = 0; i < 2; i++) {
      off[i] = cal_off_[i];
      scale[i] = cal_sc_[i];
    }
    return true;
  }

 private:
  void setPath(const std::vector<Pt>& path);

  ParamStore& params_;
  IClock& clock_;
  PurePursuit pursuit_;
  ValleyAvoid avoid_;
  OccupancyGrid grid_;
  Scan scan_;
  HeadingEstimator est_;
  MagCalibrator cal_;
  bool cal_event_ = false;
  float cal_off_[2] = {0, 0}, cal_sc_[2] = {1, 1};
  LocalFrame frame_;
  Pt pos_;
  bool has_pos_ = false;
  float speed_ = 0;
  DriveCmd cmd_;
  bool active_ = false;
  bool finished_ = false;
  bool follow_ = false;
  bool follow_valid_ = false;
  Pt follow_pt_;
  uint32_t follow_ms_ = 0;
  TrickPlayer trick_player_;
  bool trick_ = false;
  TrickId trick_id_ = TrickId::NONE;
  uint32_t last_imu_ms_ = 0;
  std::vector<Pt> pursuit_path_;
  std::vector<Pt> crumbs_;  // 面包屑：原路返航用
};

}  // namespace rc