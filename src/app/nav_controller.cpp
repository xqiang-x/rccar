#include "app/nav_controller.h"

#include <utility>

namespace rc {

void NavController::onGps(const GpsFix& fix) {
  if (!fix.valid) {
    speed_ = 0;
    return;
  }
  if (!frame_.valid()) frame_.setOrigin(fix.lat, fix.lon);  // home = 首个有效定位
  Pt p = frame_.toLocal(fix.lat, fix.lon);
  // GPS 噪声轻度低通，抑制转向抖振
  pos_ = has_pos_ ? Pt{0.6 * p.x + 0.4 * pos_.x, 0.6 * p.y + 0.4 * pos_.y} : p;
  has_pos_ = true;
  speed_ = fix.speed_mps;
  est_.aidGps(fix.course_rad, fix.speed_mps);
}

void NavController::onImu(const ImuSample& s) {
  if (last_imu_ms_ != 0) {
    float dt = (s.time_ms - last_imu_ms_) / 1000.0f;
    if (dt > 0 && dt < 0.1f) est_.predict(s.gyro_z_rps, dt);
  }
  last_imu_ms_ = s.time_ms;
}

void NavController::onMag(const MagSample& s) {
  if (cal_.running()) {
    // 校准期间用原始样本，且不污染航向融合
    if (cal_.feed(s)) {
      float off[2], sc[2];
      cal_.takeResult(off, sc);
      params_.setByName("mag_off_x", off[0]);
      params_.setByName("mag_off_y", off[1]);
      params_.setByName("mag_scale_x", sc[0]);
      params_.setByName("mag_scale_y", sc[1]);
      params_.save();
      cal_off_[0] = off[0];
      cal_off_[1] = off[1];
      cal_sc_[0] = sc[0];
      cal_sc_[1] = sc[1];
      cal_event_ = true;
    }
    return;
  }
  MagSample t = s;
  const Params& p = params_.get();
  t.mx = (t.mx - p.mag_off_x) * p.mag_scale_x;
  t.my = (t.my - p.mag_off_y) * p.mag_scale_y;
  if (p.mag_swap_xy) std::swap(t.mx, t.my);
  if (p.mag_neg_x) t.mx = -t.mx;
  if (p.mag_neg_y) t.my = -t.my;
  double h = magHeading(t);
  if (!est_.initialized()) {
    est_.init(h);
  } else {
    est_.aidMag(h);
  }
}

bool NavController::uploadRoute(const std::vector<GeoPoint>& wgs) {
  if (!frame_.valid() || wgs.size() < 2) return false;
  std::vector<Pt> path;
  path.reserve(wgs.size());
  for (const auto& g : wgs) path.push_back(frame_.toLocal(g.lat, g.lon));
  setPath(path);
  crumbs_.clear();
  crumbs_.push_back(pos_);
  finished_ = false;
  return true;
}

void NavController::setPath(const std::vector<Pt>& path) {
  pursuit_path_ = path;
  pursuit_.setPath(path);
}

void NavController::start() {
  follow_ = false;
  trick_ = false;
  trick_id_ = TrickId::NONE;
  trick_player_.stop();
  if (pursuit_path_.size() >= 2) {
    active_ = true;
    finished_ = false;
  }
}

void NavController::startRth() {
  follow_ = false;
  trick_ = false;
  trick_id_ = TrickId::NONE;
  trick_player_.stop();
  std::vector<Pt> path;
  path.push_back(pos_);
  if (params_.get().rth_mode == 0) {
    std::vector<Pt> back(crumbs_.rbegin(), crumbs_.rend());
    for (const auto& p : simplify(back, 0.3)) {
      if (dist(path.back(), p) > 0.2) path.push_back(p);
    }
  }
  if (dist(path.back(), Pt{0, 0}) > 0.2) path.push_back({0, 0});
  if (path.size() < 2) return;
  setPath(path);
  active_ = true;
  finished_ = false;
}

void NavController::stop() {
  active_ = false;
  finished_ = false;
  follow_ = false;
  trick_ = false;
  trick_id_ = TrickId::NONE;
  trick_player_.stop();
  cmd_ = {};
}

void NavController::startFollow() {
  follow_ = true;
  trick_ = false;
  trick_id_ = TrickId::NONE;
  trick_player_.stop();
  active_ = true;
  finished_ = false;
}

void NavController::stopFollow() {
  follow_ = false;
  stop();
}

void NavController::startTrick(TrickId id) {
  if (id == TrickId::NONE) return;
  follow_ = false;
  trick_ = true;
  trick_id_ = id;
  trick_player_.start(id, clock_.millis());
  active_ = true;
  finished_ = false;
}

void NavController::stopTrick() {
  trick_ = false;
  trick_id_ = TrickId::NONE;
  trick_player_.stop();
  stop();
}

void NavController::setFollowTarget(double lat, double lon) {
  if (!frame_.valid()) return;
  follow_pt_ = frame_.toLocal(lat, lon);
  follow_valid_ = true;
  follow_ms_ = clock_.millis();
}

void NavController::tick() {
  if (!active_) return;
  if (trick_) {
    bool yaw_valid = est_.initialized() && last_imu_ms_ != 0 &&
                     clock_.millis() - last_imu_ms_ < 500;
    bool done = false;
    cmd_ = trick_player_.tick(clock_.millis(), est_.heading(), yaw_valid, done);
    if (done) {
      active_ = false;
      finished_ = true;
      trick_ = false;
      cmd_ = {};
    }
    return;
  }
  if (follow_) {
    bool stale = !follow_valid_ || clock_.millis() - follow_ms_ > 3000;
    double d = dist(pos_, follow_pt_);
    if (stale || !has_pos_ || d <= params_.get().follow_dist_m) {
      cmd_ = {};
    } else {
      pursuit_.setPath({pos_, follow_pt_});
      bool done = false;
      cmd_ = pursuit_.follow(pose(), done);
      if (scan_.time_ms != 0) {
        grid_.integrate(pose(), scan_);
        cmd_ = avoid_.adjust(cmd_, pose(), grid_);
      }
    }
    if (has_pos_ && (crumbs_.empty() || dist(pos_, crumbs_.back()) > 1.0)) {
      crumbs_.push_back(pos_);
      if (crumbs_.size() > 4000) crumbs_.erase(crumbs_.begin());
    }
    return;
  }
  bool done = false;
  cmd_ = pursuit_.follow(pose(), done);
  if (scan_.time_ms != 0) {
    grid_.integrate(pose(), scan_);
    cmd_ = avoid_.adjust(cmd_, pose(), grid_);
  }
  if (crumbs_.empty() || dist(pos_, crumbs_.back()) > 1.0) {
    crumbs_.push_back(pos_);
    if (crumbs_.size() > 4000) crumbs_.erase(crumbs_.begin());
  }
  if (done) {
    active_ = false;
    finished_ = true;
    cmd_ = {};
  }
}

Pose NavController::pose() const {
  return {pos_.x, pos_.y, est_.heading(), speed_};
}

}  // namespace rc