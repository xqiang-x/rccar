#include <unity.h>

#include <cmath>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include "core/control/speed_mapper.h"
#include "core/control/straight_assist.h"
#include "core/control/steer_angle_loop.h"
#include "core/control/drive_assist.h"
#include "core/calib/steer_cal.h"
#include "core/sensor/sensor_snapshot.h"
#include "core/actuator/aux_controller.h"
#include "core/actuator/buzzer.h"
#include "core/safety/battery_guard.h"
#include "core/avoid/valley_avoid.h"
#include "core/estimate/mag_cal.h"
#include "core/estimate/heading_estimator.h"
#include "core/nav/coords.h"
#include "core/nav/geo_fence.h"
#include "core/nav/nmea.h"
#include "core/nav/path_follower.h"
#include "core/nav/trail_recorder.h"
#include "core/nav/trick_player.h"
#include "core/param/params.h"
#include "core/safety/mode_manager.h"
#include "core/calib/speed_cal.h"
#include "core/safety/obstacle_guard.h"
#include "core/safety/range_cap.h"
#include "core/safety/trip_guard.h"
#include "core/comms/mavlink_bridge.h"
#include "core/comms/tx_queue.h"
#include "app/bridge_mixer.h"

using namespace rc;

void setUp() {}
void tearDown() {}

void testSpeedMapperClamp() {
  Params p;
  TEST_ASSERT_EQUAL_UINT16(1580, SpeedMapper::toEscUs(1.0f, false, p));
  TEST_ASSERT_EQUAL_UINT16(1700, SpeedMapper::toEscUs(1.0f, true, p));
  TEST_ASSERT_EQUAL_UINT16(1500, SpeedMapper::toEscUs(0.0f, true, p));
  // 内部指令倒车被区间下限(1500)禁止
  TEST_ASSERT_EQUAL_UINT16(1500, SpeedMapper::toEscUs(-1.0f, true, p));
  // 超范围输入先钳到 [-1,1]
  TEST_ASSERT_EQUAL_UINT16(1700, SpeedMapper::toEscUs(5.0f, true, p));
  // 半油门线性映射
  TEST_ASSERT_EQUAL_UINT16(1600, SpeedMapper::toEscUs(0.5f, true, p));
}

void testParamStoreValidation() {
  ParamStore store;
  TEST_ASSERT_TRUE(store.setByName("speed_gps_pwm_max", 1650));
  double v = 0;
  TEST_ASSERT_TRUE(store.getByName("speed_gps_pwm_max", v));
  TEST_ASSERT_EQUAL_DOUBLE(1650, v);
  TEST_ASSERT_FALSE(store.setByName("speed_gps_pwm_max", 9999));  // 越界
  TEST_ASSERT_FALSE(store.setByName("no_such_param", 1));         // 未知名
  TEST_ASSERT_TRUE(store.getByName("speed_gps_pwm_max", v));
  TEST_ASSERT_EQUAL_DOUBLE(1650, v);  // 越界写入未生效
}

// 持久化 roundtrip（用测试内简易 storage）
namespace {
class MemStorage : public IStorage {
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
  std::map<std::string, std::vector<uint8_t>> data_;
};
}  // namespace

void testParamRoundtrip() {
  MemStorage mem;
  {
    ParamStore a(&mem);
    a.setByName("wheelbase_mm", 300);
    a.setByName("pursuit_lookahead_m", 2.5);
    a.save();
  }
  ParamStore b(&mem);
  b.load();
  TEST_ASSERT_EQUAL_INT(300, b.get().wheelbase_mm);
  TEST_ASSERT_EQUAL_FLOAT(2.5f, b.get().pursuit_lookahead_m);

  // 损坏数据：越界字段恢复默认
  ParamStore c(&mem);
  c.setByName("wheelbase_mm", 999);  // 越界，写入失败
  c.get().wheelbase_mm = 99999;       // 强行污染后保存
  c.save();
  ParamStore d(&mem);
  d.load();
  TEST_ASSERT_EQUAL_INT(257, d.get().wheelbase_mm);
}

void testParamV6Migration() {
  MemStorage mem;
  struct Legacy {
    uint32_t magic;
    uint32_t version;
    uint8_t params[316];
  };
  Legacy old{};
  old.magic = 0x52434331;  // "RCC1"
  old.version = 6;
  Params src;
  src.wheelbase_mm = 300;
  src.assist_enable = 0;
  src.steer_trim_us = 42;
  memcpy(old.params, &src, sizeof(old.params));
  mem.data_["params"].assign(reinterpret_cast<uint8_t*>(&old),
                             reinterpret_cast<uint8_t*>(&old) + sizeof(old));

  ParamStore s(&mem);
  s.load();
  TEST_ASSERT_EQUAL_INT(300, s.get().wheelbase_mm);
  TEST_ASSERT_EQUAL_INT(0, s.get().assist_enable);
  TEST_ASSERT_EQUAL_INT(42, s.get().steer_trim_us);
  TEST_ASSERT_EQUAL_INT(40, s.get().assist_min_thr_us);  // 新字段默认
  TEST_ASSERT_EQUAL_INT(0, s.get().steer_cl_enable);
  TEST_ASSERT_EQUAL_INT(1, s.get().imu_yaw_sign);
  // 迁移后已写回新版本 blob
  TEST_ASSERT_TRUE(mem.data_["params"].size() > sizeof(old));

  ParamStore t(&mem);
  t.load();
  TEST_ASSERT_EQUAL_INT(300, t.get().wheelbase_mm);
  TEST_ASSERT_EQUAL_INT(42, t.get().steer_trim_us);
}

void testModeManager() {
  Params p;
  ModeManager mm(p);
  RcFrame rc;
  rc.valid = true;
  rc.time_ms = 1000;
  rc.throttle_us = 1500;

  mm.requestMode(Mode::AUTO);
  TEST_ASSERT_EQUAL(Mode::AUTO, mm.update(1000, rc));

  // 打杆夺权
  rc.throttle_us = 1800;
  TEST_ASSERT_EQUAL(Mode::MANUAL, mm.update(1010, rc));

  // 信号超时 → FAILSAFE；长时间丢失恢复后降级 MANUAL
  mm.requestMode(Mode::AUTO);
  rc.throttle_us = 1500;
  rc.time_ms = 1000;
  TEST_ASSERT_EQUAL(Mode::FAILSAFE, mm.update(1400, rc));
  rc.time_ms = 2500;
  TEST_ASSERT_EQUAL(Mode::MANUAL, mm.update(2500, rc));
  // 短暂停滞(<1s) → 恢复原模式
  mm.requestMode(Mode::AUTO);
  rc.time_ms = 3000;
  TEST_ASSERT_EQUAL(Mode::AUTO, mm.update(3000, rc));
  rc.time_ms = 3000;
  TEST_ASSERT_EQUAL(Mode::FAILSAFE, mm.update(3400, rc));
  rc.time_ms = 3500;
  TEST_ASSERT_EQUAL(Mode::AUTO, mm.update(3500, rc));
}

void testCoords() {
  // GCJ-02 ⇄ WGS-84 往返误差 < 1e-7° (~1cm)
  GeoPoint wgs{31.2304, 121.4737};
  GeoPoint gcj = wgsToGcj(wgs);
  TEST_ASSERT_TRUE(std::fabs(gcj.lat - wgs.lat) > 1e-4);  // 确有偏移
  GeoPoint back = gcjToWgs(gcj);
  TEST_ASSERT_DOUBLE_WITHIN(1e-7, wgs.lat, back.lat);
  TEST_ASSERT_DOUBLE_WITHIN(1e-7, wgs.lon, back.lon);
  // 国外坐标直通
  GeoPoint abroad{48.8566, 2.3522};
  TEST_ASSERT_EQUAL_DOUBLE(abroad.lat, wgsToGcj(abroad).lat);

  LocalFrame f;
  f.setOrigin(31.2304, 121.4737);
  Pt p = f.toLocal(31.2304 + 100.0 / 111320.0, 121.4737);
  TEST_ASSERT_DOUBLE_WITHIN(0.01, 100.0, p.y);
  TEST_ASSERT_DOUBLE_WITHIN(0.01, 0.0, p.x);
  GeoPoint g = f.toGlobal(50, -30);
  Pt q = f.toLocal(g.lat, g.lon);
  TEST_ASSERT_DOUBLE_WITHIN(0.01, 50.0, q.x);
  TEST_ASSERT_DOUBLE_WITHIN(0.01, -30.0, q.y);
}

void testPurePursuit() {
  Params p;
  PurePursuit pp(p);
  pp.setPath({{0, 0}, {0, 10}});  // 向北路
  bool done = false;

  // 在线上朝北 → 直行
  DriveCmd c = pp.follow({0, 1, 0, 1.0f}, done);
  TEST_ASSERT_FALSE(done);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.0f, c.steer);
  TEST_ASSERT_TRUE(c.throttle > 0);

  // 偏左且朝北 → 右转回到线上
  pp.setPath({{0, 0}, {0, 10}});
  c = pp.follow({-1.0, 1, 0, 1.0f}, done);
  TEST_ASSERT_TRUE(c.steer > 0.1f);

  // 偏右 → 左转
  pp.setPath({{0, 0}, {0, 10}});
  c = pp.follow({1.0, 1, 0, 1.0f}, done);
  TEST_ASSERT_TRUE(c.steer < -0.1f);

  // 到达终点判定半径内 → done
  pp.setPath({{0, 0}, {0, 10}});
  c = pp.follow({0.1, 9.8, 0, 0.5f}, done);
  TEST_ASSERT_TRUE(done);

  // 目标在正后方（返航起步）→ 满舵而非零舵（奇异点处理）
  pp.setPath({{0, 0}, {0, -10}});
  c = pp.follow({0, 0, 0, 0.5f}, done);
  TEST_ASSERT_TRUE(std::fabs(c.steer) > 0.9f);
}

void testSimplify() {
  // 直线上的噪声点应被简化掉，拐点保留
  std::vector<Pt> noisy;
  for (int i = 0; i <= 20; i++) {
    noisy.push_back({i * 0.5, (i % 2 ? 0.1 : -0.1)});
  }
  noisy.push_back({10, 5});
  auto s = simplify(noisy, 0.3);
  TEST_ASSERT_TRUE(s.size() <= 4);
  TEST_ASSERT_EQUAL_DOUBLE(0, s.front().x);
  TEST_ASSERT_EQUAL_DOUBLE(10, s.back().x);
  TEST_ASSERT_EQUAL_DOUBLE(5, s.back().y);
}

void testHeadingFusion() {
  HeadingEstimator est;
  est.init(0);
  // 陀螺零偏 0.01rad/s，磁力计 50Hz 修正真航向 0，60s 后误差应收敛 <3°
  for (int i = 0; i < 60 * 200; i++) {
    est.predict(0.01f, 0.005f);
    if (i % 4 == 0) est.aidMag(0.0);
  }
  TEST_ASSERT_DOUBLE_WITHIN(3.0 * M_PI / 180.0, 0.0, est.heading());
  // 磁样本→航向：车头朝东(h=90°)时北在车体左侧
  MagSample m;
  m.mx = -1;
  m.my = 0;
  TEST_ASSERT_DOUBLE_WITHIN(1e-6, M_PI / 2, magHeading(m));
}

void testStraightAssist() {
  Params p;
  StraightAssist a(p);
  uint16_t s = a.update(1000, 1500, 0.0, 0, 2.0f, true);
  TEST_ASSERT_TRUE(a.active());
  TEST_ASSERT_EQUAL_UINT16(1500, s);
  // 向右偏 0.1rad → 向左修
  s = a.update(1010, 1500, 0.1, 0, 2.0f, true);
  TEST_ASSERT_TRUE(s < 1500);
  // 修正量限幅 ±150µs
  s = a.update(1020, 1500, 1.0, 0, 2.0f, true);
  TEST_ASSERT_EQUAL_UINT16(1350, s);
  // 出死区 → 直通并退出
  s = a.update(1030, 1700, 1.0, 0, 2.0f, true);
  TEST_ASSERT_EQUAL_UINT16(1700, s);
  TEST_ASSERT_FALSE(a.active());
  // 开关关闭 → 直通
  p.assist_enable = 0;
  s = a.update(1040, 1500, 0.5, 0, 2.0f, true);
  TEST_ASSERT_EQUAL_UINT16(1500, s);
  // 无航向源 → 直通
  p.assist_enable = 1;
  s = a.update(1050, 1500, 0.5, 0, 2.0f, false);
  TEST_ASSERT_EQUAL_UINT16(1500, s);
}

void testSteerCal() {
  SteerCal c;
  TEST_ASSERT_FALSE(c.valid);
  TEST_ASSERT_FALSE(c.build());

  // 右: 1000→3000(+2000)；左: 1000→3100 跨 12 位接缝(-1996)
  c.setCenter(1000, 1500);
  c.setRight(3000, 2000);
  c.setLeft(3100, 1000);
  TEST_ASSERT_TRUE(c.build());
  TEST_ASSERT_TRUE(c.valid);
  TEST_ASSERT_EQUAL_INT(1, c.dir);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, c.rawToDeg(1000, 25.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 25.0f, c.rawToDeg(3000, 25.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -25.0f, c.rawToDeg(3100, 25.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 12.5f, c.rawToDeg(2000, 25.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 25.0f, c.rawToDeg(3048, 25.0f));  // 夹紧
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, c.usToDeg(1500, 25.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 25.0f, c.usToDeg(2000, 25.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -25.0f, c.usToDeg(1000, 25.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 12.5f, c.usToDeg(1750, 25.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 25.0f, c.usToDeg(2500, 25.0f));  // 夹紧

  // 反向安装：raw 随右转减小
  SteerCal r;
  r.setCenter(1000, 1500);
  r.setRight(3100, 2000);  // wrap 后 -1996
  r.setLeft(3000, 1000);   // +2000 反向
  TEST_ASSERT_TRUE(r.build());
  TEST_ASSERT_EQUAL_INT(-1, r.dir);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 25.0f, r.rawToDeg(3100, 25.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -25.0f, r.rawToDeg(3000, 25.0f));

  // 端点顺序错误 / 跨距过小 / 未采齐 → 拒绝
  SteerCal bad;
  bad.setCenter(1000, 1500);
  bad.setLeft(3000, 2000);  // 左右名字反了
  bad.setRight(3100, 1000);
  TEST_ASSERT_FALSE(bad.build());
  SteerCal tiny;
  tiny.setCenter(1000, 1500);
  tiny.setLeft(1005, 1000);
  tiny.setRight(3000, 2000);
  TEST_ASSERT_FALSE(tiny.build());
  SteerCal partial;
  partial.setCenter(1000, 1500);
  partial.setLeft(3000, 1000);
  TEST_ASSERT_FALSE(partial.build());

  c.clear();
  TEST_ASSERT_FALSE(c.valid);
  TEST_ASSERT_FALSE(c.have_center);
}

void testSteerAngleLoop() {
  Params p;
  SteerAngleLoop loop(p);
  // 默认关闭 → 直通
  TEST_ASSERT_EQUAL_UINT16(1500, loop.update(1500, 10.0f, 0.0f, true));
  TEST_ASSERT_FALSE(loop.active());

  p.steer_cl_enable = 1;
  TEST_ASSERT_EQUAL_UINT16(1700, loop.update(1500, 10.0f, 0.0f, true));
  TEST_ASSERT_TRUE(loop.active());
  TEST_ASSERT_EQUAL_INT(200, loop.trimUs());
  TEST_ASSERT_EQUAL_UINT16(1300, loop.update(1500, -10.0f, 0.0f, true));
  TEST_ASSERT_EQUAL_INT(-200, loop.trimUs());
  // 死区内不出修正，但仍算闭环生效
  TEST_ASSERT_EQUAL_UINT16(1500, loop.update(1500, 0.25f, 0.0f, true));
  TEST_ASSERT_TRUE(loop.active());
  TEST_ASSERT_EQUAL_INT(0, loop.trimUs());
  // 输出限幅
  TEST_ASSERT_EQUAL_UINT16(2000, loop.update(1950, 10.0f, 0.0f, true));
  // 无效测角 → 直通
  TEST_ASSERT_EQUAL_UINT16(1500, loop.update(1500, 10.0f, 0.0f, false));
  TEST_ASSERT_FALSE(loop.active());
  loop.reset();
  TEST_ASSERT_FALSE(loop.active());
  TEST_ASSERT_EQUAL_INT(0, loop.trimUs());
}

void testStraightAssistEx() {
  Params p;
  StraightAssist a(p);
  // 无 GPS 速度：前进油门 1600 作为运动代理，自动锁存航向
  uint16_t s = a.updateEx(1000, 1500, 1600, 0.0, 0.0f, 0.0f, false, true);
  TEST_ASSERT_TRUE(a.active());
  TEST_ASSERT_EQUAL_UINT16(1500, s);
  s = a.updateEx(1010, 1500, 1600, 0.1, 0.0f, 0.0f, false, true);
  TEST_ASSERT_TRUE(s < 1500);
  // 倒车不介入
  s = a.updateEx(1020, 1500, 1400, 0.1, 0.0f, 0.0f, false, true);
  TEST_ASSERT_EQUAL_UINT16(1500, s);
  TEST_ASSERT_FALSE(a.active());

  // 油门代理门槛 40us：30us 不介入，60us 介入
  StraightAssist low(p);
  TEST_ASSERT_EQUAL_UINT16(1500, low.updateEx(1000, 1500, 1530, 0.0, 0.0f, 0.0f, false, true));
  TEST_ASSERT_FALSE(low.active());
  low.updateEx(1010, 1500, 1560, 0.0, 0.0f, 0.0f, false, true);
  TEST_ASSERT_TRUE(low.active());

  // 机械中位修正 steer_trim_us 不能被当成打杆：中立杆实际指令为 1580
  Params trimmed;
  trimmed.steer_trim_us = 80;
  StraightAssist tr(trimmed);
  s = tr.updateEx(1000, 1580, 1600, 0.0, 0.0f, 0.0f, false, true);
  TEST_ASSERT_TRUE(tr.active());
  TEST_ASSERT_EQUAL_UINT16(1580, s);
  s = tr.updateEx(1010, 1580, 1600, 0.1, 0.0f, 0.0f, false, true);
  TEST_ASSERT_TRUE(s < 1580);

  // GPS 速度有效时严格按 assist_min_speed
  StraightAssist sp(p);
  TEST_ASSERT_EQUAL_UINT16(1500, sp.updateEx(1000, 1500, 1600, 0.0, 0.0f, 0.2f, true, true));
  TEST_ASSERT_FALSE(sp.active());
  sp.updateEx(1010, 1500, 1600, 0.0, 0.0f, 0.6f, true, true);
  TEST_ASSERT_TRUE(sp.active());

  // 修正方向翻转
  Params flip;
  flip.assist_dir = -1;
  StraightAssist f(flip);
  f.updateEx(1000, 1500, 1600, 0.0, 0.0f, 0.0f, false, true);
  s = f.updateEx(1010, 1500, 1600, 0.1, 0.0f, 0.0f, false, true);
  TEST_ASSERT_TRUE(s > 1500);

  // 打杆出死区立即退出；航向失效复位
  StraightAssist db(p);
  db.updateEx(1000, 1500, 1600, 0.0, 0.0f, 0.0f, false, true);
  s = db.updateEx(1010, 1540, 1600, 0.1, 0.0f, 0.0f, false, true);
  TEST_ASSERT_EQUAL_UINT16(1540, s);
  TEST_ASSERT_FALSE(db.active());
  db.updateEx(1020, 1500, 1600, 0.0, 0.0f, 0.0f, false, true);
  TEST_ASSERT_TRUE(db.active());
  s = db.updateEx(1030, 1500, 1600, 0.0, 0.0f, 0.0f, false, false);
  TEST_ASSERT_EQUAL_UINT16(1500, s);
  TEST_ASSERT_FALSE(db.active());
}

void testDriveAssist() {
  Params p;
  p.steer_cl_enable = 1;
  SteerCal cal;
  cal.setCenter(1000, 1500);
  cal.setRight(3000, 2000);
  cal.setLeft(3100, 1000);
  TEST_ASSERT_TRUE(cal.build());

  DriveAssist da(p);
  DriveInputs in;
  in.steer_us = 1500;
  in.esc_us = 1600;
  in.px4_att_valid = true;
  in.px4_yaw = 0.0;
  in.sensors.as5600_ok = true;
  in.sensors.as5600_ms = 1000;
  in.sensors.steer_raw = 1000;

  DriveOutputs o = da.apply(1000, in, cal);
  TEST_ASSERT_TRUE(o.assist_active);
  TEST_ASSERT_EQUAL_INT(1, o.assist_src);
  TEST_ASSERT_TRUE(o.heading_valid);
  TEST_ASSERT_TRUE(o.steer_angle_valid);
  TEST_ASSERT_TRUE(o.steer_cl_active);
  TEST_ASSERT_EQUAL_UINT16(1500, o.steer_cmd_us);
  TEST_ASSERT_EQUAL_UINT16(1500, o.steer_us);

  // 航向偏 0.1rad → 直线辅助修正；随后角度环把目标角 -5° 再修正
  in.px4_yaw = 0.1;
  o = da.apply(1010, in, cal);
  TEST_ASSERT_TRUE(o.assist_active);
  TEST_ASSERT_TRUE(o.assist_trim_us < 0.0f);
  TEST_ASSERT_TRUE(o.steer_cl_active);
  TEST_ASSERT_EQUAL_INT(-200, static_cast<int>(o.steer_cl_trim_us));
  TEST_ASSERT_TRUE(o.steer_us < o.steer_cmd_us);

  // failsafe/trick/标定模式完全直通
  in.failsafe = true;
  o = da.apply(1020, in, cal);
  TEST_ASSERT_FALSE(o.assist_active);
  TEST_ASSERT_FALSE(o.steer_cl_active);
  TEST_ASSERT_EQUAL_UINT16(o.steer_cmd_us, o.steer_us);
  in.failsafe = false;
  in.trick_active = true;
  o = da.apply(1030, in, cal);
  TEST_ASSERT_EQUAL_UINT16(o.steer_cmd_us, o.steer_us);
  in.trick_active = false;
  in.cal_mode = true;
  o = da.apply(1040, in, cal);
  TEST_ASSERT_TRUE(o.steer_cal_mode);
  TEST_ASSERT_EQUAL_UINT16(o.steer_cmd_us, o.steer_us);
  in.cal_mode = false;

  // AS5600 超时 → 角度环旁路，但直线辅助仍工作
  in.sensors.as5600_ms = 0;
  in.steer_us = 1500;
  o = da.apply(1050, in, cal);
  TEST_ASSERT_FALSE(o.steer_angle_valid);
  TEST_ASSERT_FALSE(o.steer_cl_active);
  TEST_ASSERT_TRUE(o.assist_active);
  TEST_ASSERT_EQUAL_UINT16(o.steer_cmd_us, o.steer_us);  // 重新锁存当前航向
  in.px4_yaw = 0.2;
  o = da.apply(1060, in, cal);
  TEST_ASSERT_TRUE(o.assist_active);
  TEST_ASSERT_TRUE(o.steer_us < o.steer_cmd_us);

  // 无航向源但 AS5600 有效：角度环独立修正
  in.px4_att_valid = false;
  in.sensors.as5600_ms = 1060;
  in.sensors.steer_raw = 3000;  // 实测 +25°，目标 0°
  o = da.apply(1070, in, cal);
  TEST_ASSERT_FALSE(o.heading_valid);
  TEST_ASSERT_FALSE(o.assist_active);
  TEST_ASSERT_TRUE(o.steer_cl_active);
  TEST_ASSERT_EQUAL_UINT16(1300, o.steer_us);

  // 角度环修正不得越过标定端点（防机械极限顶舵机）
  SteerCal narrow;
  narrow.setCenter(1000, 1500);
  narrow.setLeft(900, 1400);
  narrow.setRight(1100, 1600);
  TEST_ASSERT_TRUE(narrow.build());
  Params pn;
  pn.assist_enable = 0;
  pn.steer_cl_enable = 1;
  DriveAssist dnarrow(pn);
  DriveInputs inn;
  inn.steer_us = 1600;
  inn.esc_us = 1500;
  inn.px4_att_valid = false;
  inn.sensors.as5600_ok = true;
  inn.sensors.as5600_ms = 5000;
  inn.sensors.steer_raw = 1000;  // 实测 0°，目标 +25° → 修正被端点夹住
  o = dnarrow.apply(5000, inn, narrow);
  TEST_ASSERT_TRUE(o.steer_cl_active);
  TEST_ASSERT_EQUAL_UINT16(1600, o.steer_us);

  // IMU 回退：PX4 失效时用 IMU yaw；安装方向符号可翻转
  Params pi;
  pi.assist_imu_fallback = 1;
  DriveAssist di(pi);
  DriveInputs ii;
  ii.steer_us = 1500;
  ii.esc_us = 1600;
  ii.px4_att_valid = false;
  ii.sensors.imu_ok = true;
  ii.sensors.imu_ms = 2000;
  ii.sensors.imu_yaw = 0.05f;
  o = di.apply(2000, ii, cal);
  TEST_ASSERT_EQUAL_INT(2, o.assist_src);
  TEST_ASSERT_TRUE(o.heading_valid);
  ii.sensors.imu_yaw = 0.15f;
  o = di.apply(2010, ii, cal);
  TEST_ASSERT_TRUE(o.assist_active);
  TEST_ASSERT_TRUE(o.steer_us < 1500);

  pi.imu_yaw_sign = -1;
  DriveAssist dn(pi);
  ii.sensors.imu_ms = 3000;
  ii.sensors.imu_yaw = 0.05f;
  dn.apply(3000, ii, cal);
  ii.sensors.imu_yaw = 0.15f;
  o = dn.apply(3010, ii, cal);
  TEST_ASSERT_TRUE(o.steer_us > 1500);

  // 总开关关闭：无辅助、无角度环（角度环另行关闭）
  Params poff;
  poff.assist_enable = 0;
  DriveAssist doff(poff);
  DriveInputs io;
  io.steer_us = 1500;
  io.esc_us = 1600;
  io.px4_att_valid = true;
  io.px4_yaw = 0.1;
  o = doff.apply(4000, io, SteerCal{});
  TEST_ASSERT_FALSE(o.assist_active);
  TEST_ASSERT_EQUAL_UINT16(1500, o.steer_us);
}

void testNmea() {
  NmeaParser p;
  p.setClockMs(1000);
  p.feedLine("$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47");
  p.feedLine("$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A");
  GpsFix f = p.fix();
  TEST_ASSERT_TRUE(f.valid);
  TEST_ASSERT_EQUAL_UINT8(8, f.sats);
  TEST_ASSERT_DOUBLE_WITHIN(1e-4, 48.1173, f.lat);
  TEST_ASSERT_DOUBLE_WITHIN(1e-4, 11.5166667, f.lon);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 22.4f * 0.514444f, f.speed_mps);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 84.4f * (float)M_PI / 180.0f, f.course_rad);
  // 校验和错误 → 不更新
  NmeaParser q;
  q.setClockMs(2000);
  q.feedLine("$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*48");
  TEST_ASSERT_FALSE(q.fix().valid);
  // 流式喂字符
  NmeaParser s;
  s.setClockMs(3000);
  const char* sentence = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n";
  for (const char* c = sentence; *c; c++) s.feed(c, 1);
  TEST_ASSERT_TRUE(s.fix().valid);
}

void testObstacleGuard() {
  Params p;
  ObstacleGuard g(p);
  TEST_ASSERT_EQUAL_FLOAT(1.0f, g.cap(-1, 0));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.8f, g.cap(1200, 0));
  TEST_ASSERT_EQUAL_FLOAT(1.0f, g.cap(1500, 0));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.3f, g.cap(700, 0));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, g.cap(400, 0));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, g.cap(300, 0));
  // 手动限幅：前进 tof_slow_mm(1000) 开始减速，tof_stop_mm(400) 刹停
  TEST_ASSERT_EQUAL_FLOAT(1.0f, g.manualCap(1000, false));
  TEST_ASSERT_EQUAL_FLOAT(1.0f, g.manualCap(1500, false));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.5f, g.manualCap(700, false));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, g.manualCap(400, false));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, g.manualCap(300, false));
  // 倒车只保留硬停：减速区内不缩油门
  TEST_ASSERT_EQUAL_FLOAT(1.0f, g.manualCap(450, true));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, g.manualCap(400, true));
  // 速度感知：3m/s 制动距离≈1.95m+0.4 硬余量 → 2m 处必须刹停
  TEST_ASSERT_EQUAL_FLOAT(0.0f, g.cap(2000, 3.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.65f, g.cap(3000, 3.0f));
  p.tof_enable = 0;
  TEST_ASSERT_EQUAL_FLOAT(1.0f, g.cap(300, 3.0f));
  p.tof_enable = 1;
  p.tof_manual_brake = 1;
  RangeReading r;
  r.front_mm = 300;
  TEST_ASSERT_TRUE(g.manualBrake(r, 1600, 0));
  TEST_ASSERT_FALSE(g.manualBrake(r, 1400, 0));  // 倒车看后方
  r.rear_mm = 300;
  TEST_ASSERT_TRUE(g.manualBrake(r, 1400, 0));
}

void testRangeCapSymmetric() {
  Params p;
  ObstacleGuard g(p);
  const uint16_t mid = 1500;
  // tof_slow_mm(1000) 之外全油门：1200mm 不干预
  TEST_ASSERT_EQUAL_UINT16(1900, capEscTowardRange(1900, 1200, mid, g));
  TEST_ASSERT_EQUAL_UINT16(1100, capEscTowardRange(1100, 1200, mid, g));
  // 700mm 前进：c=(700-400)/(1000-400)=0.5
  TEST_ASSERT_EQUAL_UINT16(1700, capEscTowardRange(1900, 700, mid, g));
  // 倒车动力弱：减速区内不缩油门，只在 ≤tof_stop_mm(400) 归中
  TEST_ASSERT_EQUAL_UINT16(1100, capEscTowardRange(1100, 700, mid, g));
  TEST_ASSERT_EQUAL_UINT16(1100, capEscTowardRange(1100, 450, mid, g));
  // ≤tof_stop_mm(400) → cap=0 → 归中（双向）
  TEST_ASSERT_EQUAL_UINT16(1500, capEscTowardRange(1900, 300, mid, g));
  TEST_ASSERT_EQUAL_UINT16(1500, capEscTowardRange(1100, 300, mid, g));
  TEST_ASSERT_EQUAL_UINT16(1500, capEscTowardRange(1900, 400, mid, g));
  // 无有效测距 / 净空充足 → 原值
  TEST_ASSERT_EQUAL_UINT16(1900, capEscTowardRange(1900, -1, mid, g));
  TEST_ASSERT_EQUAL_UINT16(1100, capEscTowardRange(1100, -1, mid, g));
  TEST_ASSERT_EQUAL_UINT16(1900, capEscTowardRange(1900, 2000, mid, g));
  TEST_ASSERT_EQUAL_UINT16(1100, capEscTowardRange(1100, 2000, mid, g));
  // 中位不变
  TEST_ASSERT_EQUAL_UINT16(1500, capEscTowardRange(1500, 300, mid, g));
  // tof 关闭 → 全放行
  p.tof_enable = 0;
  TEST_ASSERT_EQUAL_UINT16(1900, capEscTowardRange(1900, 300, mid, g));
  TEST_ASSERT_EQUAL_UINT16(1100, capEscTowardRange(1100, 300, mid, g));
  p.tof_enable = 1;
  // 中位微调后按传入 mid 计算
  TEST_ASSERT_EQUAL_UINT16(1520, capEscTowardRange(1600, 300, 1520, g));
}

void testSpeedCal() {
  const uint16_t mid = 1500;
  // 前进 0.5 m/s：esc 1600，front 每 100ms -50mm
  SpeedCal c;
  int mm = 2000;
  uint32_t t = 0;
  for (int i = 0; i < 40; i++) {
    c.update(1600, mm, -1, mid, t);
    t += 100;
    mm -= 50;
  }
  const int fwd = (100 - SpeedCal::kOffMin) / SpeedCal::kStep;
  TEST_ASSERT_TRUE(c.bin(fwd).n >= 2);
  TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.5f, c.bin(fwd).speed_mps);
  TEST_ASSERT_TRUE(c.samples() >= 2);
  TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.5f, c.lastSpeed());
  // 倒车 0.5 m/s：esc 1400，rear 递减
  SpeedCal r;
  mm = 2000;
  for (int i = 0; i < 40; i++) {
    r.update(1400, -1, mm, mid, t);
    t += 100;
    mm -= 50;
  }
  const int rev = (-100 - SpeedCal::kOffMin) / SpeedCal::kStep;
  TEST_ASSERT_TRUE(r.bin(rev).n >= 2);
  TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.5f, r.bin(rev).speed_mps);
  // 油门抖动 ±30µs → 窗口被拒，不入表
  SpeedCal j;
  mm = 2000;
  for (int i = 0; i < 40; i++) {
    j.update(i % 2 ? 1630 : 1600, mm, -1, mid, t);
    t += 100;
    mm -= 50;
  }
  TEST_ASSERT_EQUAL_INT(0, j.samples());
  // 距离跳变（±300mm 交替）→ 残差校验拒绝
  SpeedCal n;
  mm = 2000;
  for (int i = 0; i < 40; i++) {
    n.update(1600, mm + (i % 2 ? 300 : 0), -1, mid, t);
    t += 100;
    mm -= 50;
  }
  TEST_ASSERT_EQUAL_INT(0, n.samples());
  // 太慢（0.05 m/s）→ 不入表
  SpeedCal s;
  mm = 2000;
  for (int i = 0; i < 40; i++) {
    s.update(1600, mm, -1, mid, t);
    t += 100;
    mm -= 5;
  }
  TEST_ASSERT_EQUAL_INT(0, s.samples());
  // 中位附近不计（|esc-mid|<=10）
  SpeedCal z;
  mm = 2000;
  for (int i = 0; i < 20; i++) {
    z.update(1505, mm, mm, mid, t);
    t += 100;
    mm -= 50;
  }
  TEST_ASSERT_EQUAL_INT(0, z.samples());
  // 持久化往返 + 清空
  uint8_t blob[SpeedCal::kBlobSize];
  size_t len = c.serialize(blob, sizeof(blob));
  TEST_ASSERT_EQUAL_UINT32(static_cast<uint32_t>(SpeedCal::kBlobSize),
                           static_cast<uint32_t>(len));
  SpeedCal d;
  TEST_ASSERT_TRUE(d.deserialize(blob, len));
  TEST_ASSERT_TRUE(d.bin(fwd).n == c.bin(fwd).n);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, c.bin(fwd).speed_mps, d.bin(fwd).speed_mps);
  d.clear();
  TEST_ASSERT_EQUAL_INT(0, d.samples());
  TEST_ASSERT_EQUAL_UINT16(0, d.bin(fwd).n);
}

void testGridAndValley() {
  Params p;
  OccupancyGrid g;
  Pose pose{0, 0, 0, 1.0f};  // 朝北
  Scan s;
  s.time_ms = 1;
  // 正前方 2m 障碍（margin 走廊内），两侧净空
  for (int i = 0; i < 25; i++) {
    float a = (-60 + i * 5) * (float)M_PI / 180.0f;
    s.bins.push_back({a, std::fabs(a) < 0.2f ? 2.0f : 3.2f});
  }
  g.integrate(pose, s);
  g.integrate(pose, s);
  TEST_ASSERT_FLOAT_WITHIN(0.15f, 2.0f, g.clearance(pose, 0, 3.2f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 3.2f, g.clearance(pose, M_PI / 2, 3.2f));

  ValleyAvoid av(p);
  DriveCmd nav{0.4f, 0.0f};
  DriveCmd out = av.adjust(nav, pose, g);
  TEST_ASSERT_TRUE(std::fabs(out.steer) > 0.2f);  // 期望方向被挡 → 改舵绕谷
  TEST_ASSERT_TRUE(out.throttle > 0);
  // 全堵 → 停
  OccupancyGrid g2;
  Scan s2;
  s2.time_ms = 1;
  for (int i = 0; i < 25; i++) {
    float a = (-60 + i * 5) * (float)M_PI / 180.0f;
    s2.bins.push_back({a, 0.5f});
  }
  g2.integrate(pose, s2);
  g2.integrate(pose, s2);
  out = av.adjust(nav, pose, g2);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, out.throttle);
}

void testMagCal() {
  MagCalibrator cal;
  cal.start();
  // 合成旋转：硬铁(0.05,-0.03)，软铁 x半径1.0 y半径0.8
  bool done = false;
  for (int i = 0; i < 720 && !done; i++) {
    double h = i * 2 * M_PI / 360;
    MagSample s;
    s.mx = static_cast<float>(-std::sin(h) * 1.0 + 0.05);
    s.my = static_cast<float>(std::cos(h) * 0.8 - 0.03);
    done = cal.feed(s);
    if (i == 100) TEST_ASSERT_TRUE(cal.progress() < 1.0f);
  }
  TEST_ASSERT_TRUE(done);
  float off[2], sc[2];
  TEST_ASSERT_TRUE(cal.takeResult(off, sc));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.05f, off[0]);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -0.03f, off[1]);
  TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.9f, sc[0]);
  TEST_ASSERT_FLOAT_WITHIN(0.02f, 1.125f, sc[1]);
  TEST_ASSERT_FALSE(cal.running());
}

void testAuxController() {
  Params p;
  AuxController a(p);
  a.setGimbal(5, -5);  // 超范围钳制
  TEST_ASSERT_EQUAL_FLOAT(1.0f, a.pan());
  TEST_ASSERT_EQUAL_FLOAT(-1.0f, a.tilt());
  // slew 1500µs/s：首 tick dt=10ms → +15µs
  auto o = a.update(1000, 1500, 0, 1500, false);
  TEST_ASSERT_EQUAL_UINT16(1515, o.pan_us);
  TEST_ASSERT_EQUAL_UINT16(1485, o.tilt_us);
  o = a.update(1010, 1500, 0, 1500, false);
  TEST_ASSERT_EQUAL_UINT16(1530, o.pan_us);
  for (int i = 2; i <= 100; i++) o = a.update(1000 + i * 10, 1500, 0, 1500, false);
  TEST_ASSERT_EQUAL_UINT16(2000, o.pan_us);
  TEST_ASSERT_EQUAL_UINT16(1000, o.tilt_us);
  a.centerGimbal();
  for (int i = 1; i <= 100; i++) o = a.update(2000 + i * 10, 1500, 0, 1500, false);
  TEST_ASSERT_EQUAL_UINT16(1500, o.pan_us);
  TEST_ASSERT_EQUAL_UINT16(1500, o.tilt_us);
  // 刹车灯：行驶中油门低于中位 50µs → 后灯自动亮
  a.setLights(true, false);
  o = a.update(3010, 1400, 2.0f, 1500, false);
  TEST_ASSERT_TRUE(o.front);
  TEST_ASSERT_TRUE(o.rear);
  o = a.update(3020, 1500, 2.0f, 1500, false);  // 不刹车 → 后灯灭
  TEST_ASSERT_FALSE(o.rear);
  o = a.update(3030, 1400, 0.0f, 1500, false);  // 静止不算刹车
  TEST_ASSERT_FALSE(o.rear);
  p.light_brake_enable = 0;
  o = a.update(3040, 1400, 2.0f, 1500, false);
  TEST_ASSERT_FALSE(o.rear);
  // 云台关闭 → 输出中位
  p.light_brake_enable = 1;
  p.gimbal_enable = 0;
  a.setGimbal(1, 1);
  o = a.update(3050, 1500, 0, 1500, false);
  TEST_ASSERT_EQUAL_UINT16(1500, o.pan_us);
  TEST_ASSERT_EQUAL_UINT16(1500, o.tilt_us);
  // 转向灯：右舵偏差>阈值 → 右闪（t=4000 相位亮）；FAILSAFE 双闪
  p.gimbal_enable = 1;
  o = a.update(4000, 1500, 0, 1900, false);
  TEST_ASSERT_TRUE(o.turn_right);
  TEST_ASSERT_FALSE(o.turn_left);
  o = a.update(4000, 1500, 0, 1500, true);
  TEST_ASSERT_TRUE(o.turn_right);
  TEST_ASSERT_TRUE(o.turn_left);
  o = a.update(4500, 1500, 0, 1900, false);  // 相位灭
  TEST_ASSERT_FALSE(o.turn_right);
  p.turn_enable = 0;
  o = a.update(5000, 1500, 0, 1900, false);
  TEST_ASSERT_FALSE(o.turn_right);
}

void testBatteryGuard() {
  Params p;
  p.batt_enable = 1;
  p.batt_cells = 2;
  BatteryGuard g(p);
  g.set(8.4f, true);
  TEST_ASSERT_EQUAL(BatteryGuard::State::OK, g.state());
  TEST_ASSERT_EQUAL_FLOAT(1.0f, g.throttleCap());
  g.set(6.4f, true);  // 3.2/单体 < 3.3
  TEST_ASSERT_EQUAL(BatteryGuard::State::LOW_VOLT, g.state());
  TEST_ASSERT_EQUAL_FLOAT(0.5f, g.throttleCap());
  g.set(6.5f, true);  // 3.25 未过迟滞上限 3.4 → 仍 LOW
  TEST_ASSERT_EQUAL(BatteryGuard::State::LOW_VOLT, g.state());
  g.set(6.9f, true);  // 3.45 > 3.4 → OK
  TEST_ASSERT_EQUAL(BatteryGuard::State::OK, g.state());
  g.set(5.8f, true);  // 2.9 < 3.0
  TEST_ASSERT_EQUAL(BatteryGuard::State::CRIT_VOLT, g.state());
  TEST_ASSERT_EQUAL_FLOAT(0.0f, g.throttleCap());
  g.set(6.2f, true);  // 3.1 未过迟滞 3.1+ → 仍 CRIT
  TEST_ASSERT_EQUAL(BatteryGuard::State::CRIT_VOLT, g.state());
  g.set(6.4f, true);  // 3.2 > 3.1 → 回 LOW
  TEST_ASSERT_EQUAL(BatteryGuard::State::LOW_VOLT, g.state());
  p.batt_enable = 0;
  g.set(5.0f, true);
  TEST_ASSERT_EQUAL(BatteryGuard::State::UNKNOWN, g.state());
  TEST_ASSERT_EQUAL_FLOAT(1.0f, g.throttleCap());
}

void testBuzzer() {
  BuzzerController b;
  TEST_ASSERT_FALSE(b.update(900));
  b.event(BuzzerController::Beep::DOUBLE);
  TEST_ASSERT_TRUE(b.update(1000));   // t=0
  TEST_ASSERT_TRUE(b.update(1050));   // t=50
  TEST_ASSERT_FALSE(b.update(1150));  // t=150 间隔
  TEST_ASSERT_TRUE(b.update(1250));   // t=250 第二响
  TEST_ASSERT_FALSE(b.update(1600));  // t=600 结束
  TEST_ASSERT_FALSE(b.update(1700));
  b.setAlarm(BuzzerController::Beep::CRIT_BATT);
  TEST_ASSERT_TRUE(b.update(2000));   // 200ms 周期亮段
  TEST_ASSERT_FALSE(b.update(2200));  // 灭段
  b.setAlarm(BuzzerController::Beep::LOW_BATT);
  TEST_ASSERT_TRUE(b.update(4000));   // 2s 周期 100ms 响
  TEST_ASSERT_FALSE(b.update(4500));
  b.setAlarm(BuzzerController::Beep::NONE);
  TEST_ASSERT_FALSE(b.update(4600));
}

void testTripGuard() {
  // 围栏：越界触发 / 回缩 2m 迟滞 / MANUAL 豁免 / 开关
  Params p;
  p.fence_enable = 1;
  p.fence_radius_m = 10;
  TripGuard g(p);
  TripGuard::Input in;
  in.now_ms = 1000;
  in.mode = Mode::AUTO;
  in.pos_valid = true;
  in.pos_x = 5;
  g.update(in);
  TEST_ASSERT_FALSE(g.fence());
  in.pos_x = 11;
  g.update(in);
  TEST_ASSERT_TRUE(g.fence());
  TEST_ASSERT_TRUE(g.cut());
  in.pos_x = 9;  // 9 > 10-2 → 迟滞内仍越界
  g.update(in);
  TEST_ASSERT_TRUE(g.fence());
  in.pos_x = 7;
  g.update(in);
  TEST_ASSERT_FALSE(g.fence());
  in.pos_x = 11;
  in.mode = Mode::MANUAL;
  g.update(in);
  TEST_ASSERT_FALSE(g.fence());
  p.fence_enable = 0;
  in.mode = Mode::AUTO;
  g.update(in);
  TEST_ASSERT_FALSE(g.fence());

  // 堵转：3s 判定 / 松油门 1s 解除 / 无 GPS 不判 / 开关
  Params p2;
  TripGuard s(p2);
  TripGuard::Input si;
  si.now_ms = 1000;
  si.mode = Mode::AUTO;
  si.gps_valid = true;
  si.speed_mps = 0;
  si.esc_us = 1700;
  s.update(si);
  TEST_ASSERT_FALSE(s.stall());
  si.now_ms = 3900;
  s.update(si);
  TEST_ASSERT_FALSE(s.stall());
  si.now_ms = 4100;
  s.update(si);
  TEST_ASSERT_TRUE(s.stall());
  TEST_ASSERT_TRUE(s.cut());
  si.esc_us = 1500;
  si.now_ms = 4500;
  s.update(si);
  TEST_ASSERT_TRUE(s.stall());  // 松油门不足 1s
  si.now_ms = 5600;
  s.update(si);
  TEST_ASSERT_FALSE(s.stall());
  si.esc_us = 1700;
  si.gps_valid = false;
  si.now_ms = 6000;
  s.update(si);
  si.now_ms = 12000;
  s.update(si);
  TEST_ASSERT_FALSE(s.stall());
  p2.stall_enable = 0;
  si.gps_valid = true;
  si.now_ms = 13000;
  s.update(si);
  si.now_ms = 20000;
  s.update(si);
  TEST_ASSERT_FALSE(s.stall());

  // 翻车：500ms 判定 / 扶正 3s 解除 / 翻车期间不累计堵转 / 无 IMU 不判
  Params p3;
  TripGuard r(p3);
  TripGuard::Input ri;
  ri.now_ms = 1000;
  ri.mode = Mode::MANUAL;
  ri.imu_ms = 1000;
  ri.az = 1;
  r.update(ri);
  TEST_ASSERT_FALSE(r.roll());
  ri.ax = 1;  // 侧翻 90°
  ri.az = 0;
  ri.now_ms = 1400;
  ri.imu_ms = 1400;
  r.update(ri);
  TEST_ASSERT_FALSE(r.roll());  // 首个倾斜样本，持续 0ms
  ri.now_ms = 2000;
  ri.imu_ms = 2000;
  r.update(ri);
  TEST_ASSERT_TRUE(r.roll());  // 持续 600ms ≥ 500
  TEST_ASSERT_TRUE(r.cut());
  ri.esc_us = 1700;
  ri.gps_valid = true;
  ri.speed_mps = 0;
  ri.now_ms = 8000;
  ri.imu_ms = 8000;
  r.update(ri);
  TEST_ASSERT_FALSE(r.stall());
  ri.ax = 0;
  ri.az = 1;
  ri.now_ms = 9000;
  ri.imu_ms = 9000;
  r.update(ri);
  TEST_ASSERT_TRUE(r.roll());  // 扶正不足 3s
  ri.now_ms = 12500;
  ri.imu_ms = 12500;
  r.update(ri);
  TEST_ASSERT_FALSE(r.roll());
  Params p4;
  TripGuard r2(p4);
  TripGuard::Input i4;
  i4.now_ms = 1000;
  i4.ax = 1;
  i4.az = 0;  // imu_ms=0 → 无数据
  r2.update(i4);
  i4.now_ms = 5000;
  r2.update(i4);
  TEST_ASSERT_FALSE(r2.roll());
}

void testTrickPlayer() {
  // 名称往返
  TEST_ASSERT_EQUAL(TrickId::UTURN, trickFromName("uturn"));
  TEST_ASSERT_EQUAL(TrickId::NONE, trickFromName("nope"));
  TEST_ASSERT_EQUAL_STRING("donut", trickName(TrickId::DONUT));

  Params p;  // wheelbase 257mm, max_steer 25°, trick_speed 1.0, trick_throttle 0.5
  bool done = false;

  // 几何时长开环兜底：无航向时掉头按自行车模型估算时长
  // omega = v*tan(δ)/L = 1*tan25°/0.257 ≈ 1.814 rad/s → π 约 1732ms + 250ms 收尾
  {
    TrickPlayer tp(p);
    tp.start(TrickId::UTURN, 1000);
    TEST_ASSERT_TRUE(tp.active());
    DriveCmd c = tp.tick(1000, 0, false, done);
    TEST_ASSERT_FALSE(done);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.0f, c.steer);          // 满右舵
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.4f, c.throttle);       // 0.8*0.5
    tp.tick(2731, 0, false, done);
    TEST_ASSERT_FALSE(done);                                  // 转弯相位未满
    tp.tick(2982, 0, false, done);
    TEST_ASSERT_TRUE(done);                                   // 1732+250 后完成
    TEST_ASSERT_FALSE(tp.active());
  }

  // 车长加倍 → 转弯时长加倍（验证"根据车长计算"）
  {
    Params p2 = p;
    p2.wheelbase_mm = 514;
    TrickPlayer tp(p2);
    tp.start(TrickId::UTURN, 0);
    tp.tick(3462, 0, false, done);
    TEST_ASSERT_FALSE(done);                                  // 长车转弯未满(≈3463ms)
    tp.tick(3463, 0, false, done);                            // 转弯完成进入收尾
    tp.tick(3714, 0, false, done);                            // 收尾 250ms
    TEST_ASSERT_TRUE(done);
  }

  // 航向闭环：转到 π 即完成，远早于几何超时
  {
    TrickPlayer tp(p);
    tp.start(TrickId::UTURN, 0);
    tp.tick(0, 0.0, true, done);
    tp.tick(50, 1.0, true, done);
    tp.tick(100, 3.0, true, done);
    tp.tick(150, M_PI, true, done);                           // 累计 π → 转弯相位完成
    TEST_ASSERT_FALSE(done);                                  // 进入收尾相位
    tp.tick(400, M_PI, true, done);                           // 收尾 250ms
    TEST_ASSERT_TRUE(done);
  }

  // 画圈：累计 yaw 跨 ±π 缠绕仍正确累加到 2π
  {
    TrickPlayer tp(p);
    tp.start(TrickId::DONUT, 0);
    for (int i = 0; i <= 7; i++) {
      double yaw = std::remainder(i * 1.0, 2 * M_PI);         // 每步 1rad，跨越缠绕
      tp.tick(i * 50, yaw, true, done);
    }
    TEST_ASSERT_FALSE(done);                                  // 7rad>2π 转弯完成，收尾中
    tp.tick(600, 0, true, done);
    TEST_ASSERT_TRUE(done);
  }

  // 前前后后：存在倒车相位（油门为负）
  {
    TrickPlayer tp(p);
    tp.start(TrickId::ROCK, 0);
    DriveCmd c = tp.tick(0, 0, false, done);
    TEST_ASSERT_TRUE(c.throttle > 0);                         // 前进
    tp.tick(500, 0, false, done);                             // 前进相位完成→收尾
    tp.tick(750, 0, false, done);                             // 收尾完成→倒车
    c = tp.tick(800, 0, false, done);                         // 倒车相位
    TEST_ASSERT_TRUE(c.throttle < 0);
  }

  // stop 立即取消
  {
    TrickPlayer tp(p);
    tp.start(TrickId::WIGGLE, 0);
    TEST_ASSERT_TRUE(tp.active());
    tp.stop();
    TEST_ASSERT_FALSE(tp.active());
    TEST_ASSERT_EQUAL(TrickId::NONE, tp.id());
    DriveCmd c = tp.tick(10, 0, false, done);
    TEST_ASSERT_TRUE(done);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, c.throttle);
  }
}

void testTxQueue() {
  // 超容量优先丢最旧的低优先级帧，保证命令应答不被遥测积压挤掉
  rc::TxQueue q(100);
  q.push(std::string(40, 'a'), true);
  q.push(std::string(40, 'b'), false);
  q.push(std::string(40, 'c'), true);  // 120>100 → 丢最旧低优先级 'a'
  TEST_ASSERT_EQUAL_UINT32(80, static_cast<unsigned>(q.bytes()));
  TEST_ASSERT_EQUAL_UINT32(2, static_cast<unsigned>(q.size()));
  std::string out;
  TEST_ASSERT_TRUE(q.pop(out));
  TEST_ASSERT_EQUAL_STRING(std::string(40, 'b').c_str(), out.c_str());
  TEST_ASSERT_TRUE(q.pop(out));
  TEST_ASSERT_EQUAL_STRING(std::string(40, 'c').c_str(), out.c_str());
  TEST_ASSERT_FALSE(q.pop(out));
  TEST_ASSERT_EQUAL_UINT32(0, static_cast<unsigned>(q.bytes()));  // pop 必须回收字节计数

  // 单帧超大低优先级：连它自己一起被丢弃，不挤掉已有高优先级帧
  rc::TxQueue q2(10);
  q2.push("123456", false);
  q2.push(std::string(20, 'x'), true);
  TEST_ASSERT_EQUAL_UINT32(6, static_cast<unsigned>(q2.bytes()));
  TEST_ASSERT_EQUAL_UINT32(1, static_cast<unsigned>(q2.size()));

  // 没有低优先级可丢时，丢最旧高优先级保持有界
  q2.push("abcdef", false);
  TEST_ASSERT_EQUAL_UINT32(6, static_cast<unsigned>(q2.bytes()));
  TEST_ASSERT_TRUE(q2.pop(out));
  TEST_ASSERT_EQUAL_STRING("abcdef", out.c_str());
  TEST_ASSERT_TRUE(q2.empty());
  TEST_ASSERT_EQUAL_UINT32(0, static_cast<unsigned>(q2.bytes()));
}

void testBridgeMixer() {
  Params p;  // esc/steer mid=1500 min=1000 max=2000, rc_timeout_ms=300
  // 本测试只验证混合优先级，固定限幅/增益，避免受实车调参默认值影响
  p.thr_limit_us = 500;
  p.thr_scale = 1.0f;
  p.str_scale = 1.0f;
  p.steer_trim_us = 0;
  BridgeMixer mx(p);

  // 物理遥控夺权：即使手机有新鲜指令，仍用遥控
  RcFrame rc;
  rc.valid = true; rc.throttle_us = 1700; rc.steer_us = 1300; rc.time_ms = 1000;
  mx.setManual(0.5f, -0.5f, 1000);
  MixResult r = mx.mix(rc, 1050, true);
  TEST_ASSERT_TRUE(r.rc_priority);
  TEST_ASSERT_FALSE(r.failsafe);
  TEST_ASSERT_EQUAL_UINT16(1700, r.esc_us);
  TEST_ASSERT_EQUAL_UINT16(1300, r.steer_us);

  // 遥控超时(>300ms) → 手机摇杆接管（半油门→1750，半转向→1250）
  r = mx.mix(rc, 1400, true);  // rc.age=400>300
  TEST_ASSERT_FALSE(r.rc_priority);
  TEST_ASSERT_FALSE(r.failsafe);
  TEST_ASSERT_EQUAL_UINT16(1750, r.esc_us);
  TEST_ASSERT_EQUAL_UINT16(1250, r.steer_us);

  // 手机摇杆空闲(>500ms 未推) + 遥控无效，但手机链路在线 → 有效中位杆，不置 failsafe
  RcFrame dead;  // valid=false
  r = mx.mix(dead, 1600, true);  // manual.age=600>500
  TEST_ASSERT_FALSE(r.failsafe);
  TEST_ASSERT_EQUAL_UINT16(1500, r.esc_us);
  TEST_ASSERT_EQUAL_UINT16(1500, r.steer_us);

  // 手机链路断开 + 遥控无效 → 中位 + failsafe
  r = mx.mix(dead, 1600, false);
  TEST_ASSERT_TRUE(r.failsafe);
  TEST_ASSERT_EQUAL_UINT16(1500, r.esc_us);
  TEST_ASSERT_EQUAL_UINT16(1500, r.steer_us);

  // 手机倒车允许（-1 → esc_min 1000）
  mx.setManual(-1.0f, 1.0f, 2000);
  r = mx.mix(dead, 2100, true);
  TEST_ASSERT_FALSE(r.failsafe);
  TEST_ASSERT_EQUAL_UINT16(1000, r.esc_us);
  TEST_ASSERT_EQUAL_UINT16(2000, r.steer_us);

  // 手机接管：即使物理遥控帧新鲜也完全屏蔽，改用手机摇杆
  mx.setPhoneTakeover(true);
  TEST_ASSERT_TRUE(mx.phoneTakeover());
  RcFrame freshRc;
  freshRc.valid = true; freshRc.throttle_us = 1700; freshRc.steer_us = 1300;
  freshRc.time_ms = 2050;
  r = mx.mix(freshRc, 2100, true);
  TEST_ASSERT_FALSE(r.rc_priority);
  TEST_ASSERT_FALSE(r.failsafe);
  TEST_ASSERT_EQUAL_UINT16(1000, r.esc_us);  // 仍用手机 -1 油门
  TEST_ASSERT_EQUAL_UINT16(2000, r.steer_us);

  // 接管中手机链路断开 → 即使遥控新鲜也判真丢控，输出中位
  freshRc.time_ms = 2950;
  r = mx.mix(freshRc, 3000, false);
  TEST_ASSERT_TRUE(r.failsafe);
  TEST_ASSERT_FALSE(r.rc_priority);
  TEST_ASSERT_EQUAL_UINT16(1500, r.esc_us);
  TEST_ASSERT_EQUAL_UINT16(1500, r.steer_us);

  // 手机关闭接管后物理遥控立即恢复优先
  mx.setPhoneTakeover(false);
  freshRc.time_ms = 3050;
  r = mx.mix(freshRc, 3100, true);
  TEST_ASSERT_TRUE(r.rc_priority);
  TEST_ASSERT_FALSE(r.failsafe);
  TEST_ASSERT_EQUAL_UINT16(1700, r.esc_us);
  TEST_ASSERT_EQUAL_UINT16(1300, r.steer_us);

  // 玩法输出：TrickPlayer 的 0.4 油门按 ±300µs 映射；转向用满行程
  r = mx.mixTrick(0.4f, 1.0f);
  TEST_ASSERT_EQUAL_UINT16(1620, r.esc_us);
  TEST_ASSERT_EQUAL_UINT16(2000, r.steer_us);
  TEST_ASSERT_FALSE(r.rc_priority);
  TEST_ASSERT_FALSE(r.failsafe);
  r = mx.mixTrick(-0.4f, -1.0f);
  TEST_ASSERT_EQUAL_UINT16(1380, r.esc_us);
  TEST_ASSERT_EQUAL_UINT16(1000, r.steer_us);
  r = mx.mixTrick(9.0f, -9.0f);  // 超范围钳制
  TEST_ASSERT_EQUAL_UINT16(1800, r.esc_us);
  TEST_ASSERT_EQUAL_UINT16(1000, r.steer_us);
}

// ---- MAVLink 桥接测试替身 ----
namespace {
struct MemPort : rc::IMavlinkPort {
  std::vector<uint8_t> rx, tx;
  size_t rxpos = 0;
  void write(const uint8_t* d, size_t n) override { tx.insert(tx.end(), d, d + n); }
  int read(uint8_t* buf, size_t max) override {
    int n = 0;
    while (n < static_cast<int>(max) && rxpos < rx.size()) buf[n++] = rx[rxpos++];
    return n;
  }
  void inject(mavlink_message_t& m) {
    uint8_t b[MAVLINK_MAX_PACKET_LEN];
    unsigned l = mavlink_msg_to_send_buffer(b, &m);
    rx.insert(rx.end(), b, b + l);
  }
};
struct FakeClock : rc::IClock {
  uint32_t t = 0;
  uint32_t millis() override { return t; }
};
struct CapLink : rc::ILink {
  std::vector<std::string> sent;
  void send(const std::string& s) override { sent.push_back(s); }
  bool receive(std::string&) override { return false; }
  bool has(const char* a, const char* b) {
    for (auto& s : sent)
      if (s.find(a) != std::string::npos && s.find(b) != std::string::npos) return true;
    return false;
  }
};

// 解析桥接发出的字节流，保留原始 payload 以检查 mission_type 扩展字节
struct TxCollector {
  std::vector<mavlink_message_t> msgs;
  std::vector<std::vector<uint8_t>> payload;
  void parse(const std::vector<uint8_t>& tx) {
    mavlink_status_t st{};
    mavlink_message_t m;
    for (uint8_t b : tx) {
      if (mavlink_parse_char(MAVLINK_COMM_1, b, &m, &st)) {
        const uint8_t* p = reinterpret_cast<const uint8_t*>(m.payload64);
        msgs.push_back(m);
        payload.emplace_back(p, p + m.len);
      }
    }
  }
  int find(uint32_t msgid) const {
    for (size_t i = 0; i < msgs.size(); i++)
      if (msgs[i].msgid == msgid) return static_cast<int>(i);
    return -1;
  }
};

int gfActionSet(const TxCollector& c, uint8_t& type, int32_t& value) {
  for (size_t i = 0; i < c.msgs.size(); i++) {
    if (c.msgs[i].msgid != MAVLINK_MSG_ID_PARAM_SET) continue;
    mavlink_param_set_t ps;
    mavlink_msg_param_set_decode(&c.msgs[i], &ps);
    char id[17];
    memcpy(id, ps.param_id, 16);
    id[16] = 0;
    if (strcmp(id, "GF_ACTION") != 0) continue;
    type = ps.param_type;
    memcpy(&value, &ps.param_value, 4);
    return 1;
  }
  return 0;
}
}  // namespace

void testMavlinkBridge() {
  MemPort port;
  FakeClock clk;
  CapLink link;
  rc::MavlinkBridge mav(&port, &clk, &link);
  TEST_ASSERT_FALSE(mav.available());

  // HEARTBEAT：armed + AUTO_MISSION → connected/armed/custom_mode
  mavlink_message_t m;
  uint32_t custom = (4u << 16) | (4u << 24);
  mavlink_msg_heartbeat_pack(1, 1, &m, MAV_TYPE_GROUND_ROVER, MAV_AUTOPILOT_PX4,
                             MAV_MODE_FLAG_SAFETY_ARMED | MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                             custom, MAV_STATE_ACTIVE);
  port.inject(m);
  mav.tick();
  TEST_ASSERT_TRUE(mav.available());
  TEST_ASSERT_TRUE(mav.state().armed);
  TEST_ASSERT_EQUAL_UINT32(custom, mav.state().custom_mode);

  // STATUSTEXT → px4.log 事件（解锁被拒理由转发）
  mavlink_msg_statustext_pack(1, 1, &m, 2, "Arming denied: mag");
  port.inject(m);
  mav.tick();
  TEST_ASSERT_TRUE(link.has("px4.log", "Arming denied"));

  // COMMAND_ACK(400, FAILED) → arm.result ok:false
  mavlink_msg_command_ack_pack(1, 1, &m, 400, MAV_RESULT_FAILED);
  port.inject(m);
  mav.tick();
  TEST_ASSERT_TRUE(link.has("arm.result", "\"ok\":false"));

  // PARAM_VALUE → 缓存 + getParam
  mavlink_msg_param_value_pack(1, 1, &m, "RA_WHEEL_BASE", 0.257f,
                               MAV_PARAM_TYPE_REAL32, 100, 0);
  port.inject(m);
  mav.tick();
  double v = 0;
  TEST_ASSERT_TRUE(mav.getParam("RA_WHEEL_BASE", v));
  TEST_ASSERT_FLOAT_WITHIN(0.001, 0.257, v);

  // arm(true) → COMMAND_LONG 400 param1=1 param2=21196
  clk.t = 100;
  port.tx.clear();
  TEST_ASSERT_TRUE(mav.arm(true));
  mavlink_message_t out;
  mavlink_status_t st{};
  bool got = false;
  for (uint8_t b : port.tx) {
    if (mavlink_parse_char(MAVLINK_COMM_0, b, &out, &st) &&
        out.msgid == MAVLINK_MSG_ID_COMMAND_LONG) {
      mavlink_command_long_t cl;
      mavlink_msg_command_long_decode(&out, &cl);
      if (cl.command == 400) {
        TEST_ASSERT_FLOAT_WITHIN(0.1f, 1.0f, cl.param1);
        TEST_ASSERT_FLOAT_WITHIN(0.1f, 21196.0f, cl.param2);
        got = true;
      }
    }
  }
  TEST_ASSERT_TRUE(got);

  // GLOBAL_POSITION_INT → lat/lon/speed
  mavlink_msg_global_position_int_pack(1, 1, &m, 0, 312345678, 1212345678, 0, 0,
                                       100, 0, 0, 9000);
  port.inject(m);
  mav.tick();
  TEST_ASSERT_FLOAT_WITHIN(0.0001, 31.2345678, mav.state().lat);
  TEST_ASSERT_FLOAT_WITHIN(0.01, 1.0, mav.state().speed_mps);
  TEST_ASSERT_FLOAT_WITHIN(0.1, 90.0, mav.state().heading_deg);

  // ATTITUDE → 直线辅助主航向源（20Hz 解析，时间戳来自 bridge clock）
  clk.t = 500;
  mavlink_msg_attitude_pack(1, 1, &m, 123, 0.1f, -0.2f, 1.0f, 0.0f, 0.0f, 0.3f);
  port.inject(m);
  mav.tick();
  TEST_ASSERT_FLOAT_WITHIN(1e-5, 0.1, mav.state().roll_rad);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, -0.2, mav.state().pitch_rad);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, 1.0, mav.state().yaw_rad);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, 0.3, mav.state().yaw_rate_rps);
  TEST_ASSERT_EQUAL_UINT32(500, mav.state().attitude_ms);
}

void testGeoFence() {
  rc::GeoFence f;
  TEST_ASSERT_FALSE(f.valid());
  TEST_ASSERT_FALSE(f.contains(30.0, 120.0));

  // 约 19m × 22m 的矩形
  f.setPoints({{30.0, 120.0}, {30.0, 120.0002}, {30.0002, 120.0002}, {30.0002, 120.0}});
  TEST_ASSERT_TRUE(f.valid());
  TEST_ASSERT_TRUE(f.contains(30.0001, 120.0001));
  TEST_ASSERT_FALSE(f.contains(30.0001, 120.0003));   // 东侧外
  TEST_ASSERT_FALSE(f.contains(30.0003, 120.0001));   // 北侧外
  TEST_ASSERT_FALSE(f.contains(29.9999, 120.0001));   // 南侧外
  // 边界附近（约 ±0.5m）
  TEST_ASSERT_TRUE(f.contains(30.0001, 120.0001948));
  TEST_ASSERT_FALSE(f.contains(30.0001, 120.0002052));

  // 凹多边形（L 形）：缺口区域判外，两臂内判内
  f.setPoints({{30.0, 120.0}, {30.0, 120.0004}, {30.0002, 120.0004},
               {30.0002, 120.0002}, {30.0004, 120.0002}, {30.0004, 120.0}});
  TEST_ASSERT_TRUE(f.contains(30.0001, 120.0003));    // 下臂内
  TEST_ASSERT_FALSE(f.contains(30.0003, 120.0003));   // 缺口内→外
  TEST_ASSERT_TRUE(f.contains(30.0003, 120.0001));    // 上臂内

  f.clear();
  TEST_ASSERT_FALSE(f.valid());
  TEST_ASSERT_FALSE(f.contains(30.0001, 120.0001));
}

void testTrailRecorder() {
  rc::TrailRecorder tr;
  TEST_ASSERT_FALSE(tr.update(0, 30.0, 120.0, false, true));  // 未解锁
  TEST_ASSERT_FALSE(tr.update(0, 30.0, 120.0, true, false));  // 无 GPS
  TEST_ASSERT_FALSE(tr.update(0, 0.0, 0.0, true, true));      // 无效坐标
  TEST_ASSERT_TRUE(tr.update(0, 30.0, 120.0, true, true));    // 首点
  TEST_ASSERT_FALSE(tr.update(500, 30.0001, 120.0, true, true));    // 间隔不足
  TEST_ASSERT_FALSE(tr.update(1000, 30.000005, 120.0, true, true)); // 位移不足 (≈0.6m)
  TEST_ASSERT_TRUE(tr.update(1000, 30.00005, 120.0, true, true));   // ≈5.6m
  TEST_ASSERT_EQUAL_UINT32(2, tr.size());

  // 反向：最新点在前
  auto rev = tr.reversed();
  TEST_ASSERT_EQUAL_UINT32(2, rev.size());
  TEST_ASSERT_FLOAT_WITHIN(0.000001, 30.00005, rev[0].lat);
  TEST_ASSERT_FLOAT_WITHIN(0.000001, 30.0, rev[1].lat);

  // 250 点上限：环形丢弃最旧
  tr.clear();
  uint32_t t = 0;
  for (int i = 0; i < 260; i++) {
    TEST_ASSERT_TRUE(tr.update(t, 30.0 + i * 0.00005, 120.0, true, true));
    t += 1000;
  }
  TEST_ASSERT_EQUAL_UINT32(250, tr.size());
  TEST_ASSERT_FLOAT_WITHIN(0.000001, 30.0 + 10 * 0.00005, tr.points().front().lat);
  TEST_ASSERT_FLOAT_WITHIN(0.000001, 30.0 + 259 * 0.00005, tr.points().back().lat);

  tr.clear();
  TEST_ASSERT_TRUE(tr.empty());
}

void testMavlinkDistanceStream() {
  MemPort port;
  FakeClock clk;
  CapLink link;
  rc::MavlinkBridge mav(&port, &clk, &link);
  mavlink_message_t m;
  mavlink_msg_heartbeat_pack(1, 1, &m, MAV_TYPE_GROUND_ROVER, MAV_AUTOPILOT_PX4,
                             MAV_MODE_FLAG_SAFETY_ARMED, 0, MAV_STATE_ACTIVE);
  port.inject(m);
  mav.tick();
  TEST_ASSERT_TRUE(mav.available());

  // 第 1 帧：前向
  mav.setRanges(1234, 567);
  clk.t = 100;
  port.tx.clear();
  mav.tick();
  TxCollector c;
  c.parse(port.tx);
  int i = c.find(MAVLINK_MSG_ID_DISTANCE_SENSOR);
  TEST_ASSERT_TRUE(i >= 0);
  mavlink_distance_sensor_t ds;
  mavlink_msg_distance_sensor_decode(&c.msgs[i], &ds);
  TEST_ASSERT_EQUAL_UINT8(0, ds.orientation);  // 前
  TEST_ASSERT_EQUAL_UINT16(1234, ds.current_distance);
  TEST_ASSERT_EQUAL_UINT16(30, ds.min_distance);
  TEST_ASSERT_EQUAL_UINT16(8000, ds.max_distance);
  TEST_ASSERT_EQUAL_UINT8(MAV_DISTANCE_SENSOR_LASER, ds.type);

  // 第 2 帧：后向（交替）
  clk.t = 200;
  port.tx.clear();
  mav.tick();
  TxCollector c2;
  c2.parse(port.tx);
  i = c2.find(MAVLINK_MSG_ID_DISTANCE_SENSOR);
  TEST_ASSERT_TRUE(i >= 0);
  mavlink_msg_distance_sensor_decode(&c2.msgs[i], &ds);
  TEST_ASSERT_EQUAL_UINT8(4, ds.orientation);  // 后
  TEST_ASSERT_EQUAL_UINT16(567, ds.current_distance);
  TEST_ASSERT_EQUAL_UINT16(2000, ds.max_distance);

  // 前向无回波：跳过该帧，不影响后向
  mav.setRanges(-1, 555);
  clk.t = 300;
  port.tx.clear();
  mav.tick();
  TxCollector c3;
  c3.parse(port.tx);
  TEST_ASSERT_EQUAL_INT(-1, c3.find(MAVLINK_MSG_ID_DISTANCE_SENSOR));
  clk.t = 400;
  port.tx.clear();
  mav.tick();
  TxCollector c4;
  c4.parse(port.tx);
  i = c4.find(MAVLINK_MSG_ID_DISTANCE_SENSOR);
  TEST_ASSERT_TRUE(i >= 0);
  mavlink_msg_distance_sensor_decode(&c4.msgs[i], &ds);
  TEST_ASSERT_EQUAL_UINT8(4, ds.orientation);
  TEST_ASSERT_EQUAL_UINT16(555, ds.current_distance);
}

void testMavlinkMissionUpload() {
  MemPort port;
  FakeClock clk;
  CapLink link;
  rc::MavlinkBridge mav(&port, &clk, &link);
  mavlink_message_t m;
  mavlink_msg_heartbeat_pack(1, 1, &m, MAV_TYPE_GROUND_ROVER, MAV_AUTOPILOT_PX4,
                             MAV_MODE_FLAG_SAFETY_ARMED, 0, MAV_STATE_ACTIVE);
  port.inject(m);
  mav.tick();
  TEST_ASSERT_TRUE(mav.available());

  // ---- 围栏上传：GF_ACTION=0 → MISSION_COUNT(type=2) → 逐点 ITEM_INT → ACK → GF_ACTION=2 ----
  std::vector<rc::BridgeGeo> fence = {{30.0, 120.0}, {30.0, 120.0002},
                                      {30.0002, 120.0002}, {30.0002, 120.0}};
  clk.t = 100;
  port.tx.clear();
  TEST_ASSERT_TRUE(mav.uploadFence(fence, 2));
  TxCollector c;
  c.parse(port.tx);
  uint8_t ptype = 0;
  int32_t pval = -1;
  TEST_ASSERT_TRUE(gfActionSet(c, ptype, pval));
  TEST_ASSERT_EQUAL_UINT8(MAV_PARAM_TYPE_INT32, ptype);
  TEST_ASSERT_EQUAL_INT32(0, pval);

  int ci = c.find(MAVLINK_MSG_ID_MISSION_COUNT);
  TEST_ASSERT_TRUE(ci >= 0);
  TEST_ASSERT_EQUAL_UINT8(0xFD, c.msgs[ci].magic);  // MAVLink2
  TEST_ASSERT_EQUAL_UINT8(MAVLINK_MSG_ID_MISSION_COUNT_LEN + 1, c.msgs[ci].len);
  TEST_ASSERT_EQUAL_UINT8(2, c.payload[ci][MAVLINK_MSG_ID_MISSION_COUNT_LEN]);
  mavlink_mission_count_t mc;
  mavlink_msg_mission_count_decode(&c.msgs[ci], &mc);
  TEST_ASSERT_EQUAL_UINT16(4, mc.count);

  for (uint16_t seq = 0; seq < 4; seq++) {
    port.tx.clear();
    mavlink_msg_mission_request_int_pack(1, 1, &m, 255, 190, seq);
    reinterpret_cast<uint8_t*>(m.payload64)[MAVLINK_MSG_ID_MISSION_REQUEST_INT_LEN] = 2;
    mavlink_finalize_message(&m, 1, 1, MAVLINK_MSG_ID_MISSION_REQUEST_INT_LEN,
                             MAVLINK_MSG_ID_MISSION_REQUEST_INT_LEN + 1,
                             MAVLINK_MSG_ID_MISSION_REQUEST_INT_CRC);
    port.inject(m);
    mav.tick();
    TxCollector ic;
    ic.parse(port.tx);
    int ii = ic.find(MAVLINK_MSG_ID_MISSION_ITEM_INT);
    TEST_ASSERT_TRUE(ii >= 0);
    TEST_ASSERT_EQUAL_UINT8(MAVLINK_MSG_ID_MISSION_ITEM_INT_LEN + 1, ic.msgs[ii].len);
    TEST_ASSERT_EQUAL_UINT8(2, ic.payload[ii][MAVLINK_MSG_ID_MISSION_ITEM_INT_LEN]);
    mavlink_mission_item_int_t it;
    mavlink_msg_mission_item_int_decode(&ic.msgs[ii], &it);
    TEST_ASSERT_EQUAL_UINT16(seq, it.seq);
    TEST_ASSERT_EQUAL_UINT16(5001, it.command);  // FENCE_POLYGON_VERTEX_INCLUSION
    TEST_ASSERT_EQUAL_UINT8(MAV_FRAME_GLOBAL, it.frame);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 4.0f, it.param1);  // 顶点数
    TEST_ASSERT_EQUAL_INT32(static_cast<int32_t>(fence[seq].lat * 1e7), it.x);
    TEST_ASSERT_EQUAL_INT32(static_cast<int32_t>(fence[seq].lon * 1e7), it.y);
  }

  port.tx.clear();
  mavlink_msg_mission_ack_pack(1, 1, &m, 255, 190, MAV_MISSION_ACCEPTED);
  reinterpret_cast<uint8_t*>(m.payload64)[MAVLINK_MSG_ID_MISSION_ACK_LEN] = 2;
  mavlink_finalize_message(&m, 1, 1, MAVLINK_MSG_ID_MISSION_ACK_LEN,
                           MAVLINK_MSG_ID_MISSION_ACK_LEN + 1,
                           MAVLINK_MSG_ID_MISSION_ACK_CRC);
  port.inject(m);
  mav.tick();
  TEST_ASSERT_TRUE(link.has("fence.upload", "\"ok\":true"));

  // ACK 后 1s 内不得提前打开 GF_ACTION
  clk.t += 500;
  port.tx.clear();
  mav.tick();
  TxCollector c1;
  c1.parse(port.tx);
  TEST_ASSERT_FALSE(gfActionSet(c1, ptype, pval));

  clk.t += 600;  // 距 ACK 1.1s
  port.tx.clear();
  mav.tick();
  TxCollector c2;
  c2.parse(port.tx);
  TEST_ASSERT_TRUE(gfActionSet(c2, ptype, pval));
  TEST_ASSERT_EQUAL_UINT8(MAV_PARAM_TYPE_INT32, ptype);
  TEST_ASSERT_EQUAL_INT32(2, pval);

  // ---- 航线上传：无扩展字节；ACK 后自动 MISSION_START ----
  std::vector<rc::BridgeGeo> route = {{30.0, 120.0}, {30.0001, 120.0001}};
  // 无 GPS/无坐标航点必须拒绝，避免围绕 (0,0) 上传
  std::vector<rc::BridgeGeo> bad_route = {{0.0, 0.0}, {30.0, 120.0}};
  TEST_ASSERT_FALSE(mav.uploadRoute(bad_route, false));
  clk.t += 100;
  port.tx.clear();
  TEST_ASSERT_TRUE(mav.uploadRoute(route, true));
  // 上传握手未完成时禁止立即启动（会启动旧任务/被 PX4 拒绝）
  TEST_ASSERT_FALSE(mav.startRoute());
  TxCollector rc;
  rc.parse(port.tx);
  int rci = rc.find(MAVLINK_MSG_ID_MISSION_COUNT);
  TEST_ASSERT_TRUE(rci >= 0);
  TEST_ASSERT_EQUAL_UINT8(MAVLINK_MSG_ID_MISSION_COUNT_LEN, rc.msgs[rci].len);
  mavlink_msg_mission_count_decode(&rc.msgs[rci], &mc);
  TEST_ASSERT_EQUAL_UINT16(2, mc.count);

  for (uint16_t seq = 0; seq < 2; seq++) {
    port.tx.clear();
    mavlink_msg_mission_request_int_pack(1, 1, &m, 255, 190, seq);
    port.inject(m);
    mav.tick();
    TxCollector ic;
    ic.parse(port.tx);
    int ii = ic.find(MAVLINK_MSG_ID_MISSION_ITEM_INT);
    TEST_ASSERT_TRUE(ii >= 0);
    TEST_ASSERT_EQUAL_UINT8(MAVLINK_MSG_ID_MISSION_ITEM_INT_LEN, ic.msgs[ii].len);
    mavlink_mission_item_int_t it;
    mavlink_msg_mission_item_int_decode(&ic.msgs[ii], &it);
    TEST_ASSERT_EQUAL_UINT16(seq, it.seq);
    TEST_ASSERT_EQUAL_UINT16(MAV_CMD_NAV_WAYPOINT, it.command);
    TEST_ASSERT_EQUAL_UINT8(MAV_FRAME_GLOBAL_RELATIVE_ALT, it.frame);
  }

  port.tx.clear();
  mavlink_msg_mission_ack_pack(1, 1, &m, 255, 190, MAV_MISSION_ACCEPTED);
  port.inject(m);
  mav.tick();
  TEST_ASSERT_TRUE(link.has("route.upload", "\"auto\":true"));
  // navigator 异步加载：自动开始延迟 0.8s
  clk.t += 800;
  port.tx.clear();
  mav.tick();
  TxCollector ac;
  ac.parse(port.tx);
  bool started = false;
  for (auto& msg : ac.msgs) {
    if (msg.msgid != MAVLINK_MSG_ID_COMMAND_LONG) continue;
    mavlink_command_long_t cl;
    mavlink_msg_command_long_decode(&msg, &cl);
    if (cl.command == 300) started = true;  // MISSION_START
  }
  TEST_ASSERT_TRUE(started);

  // MISSION_START 的 COMMAND_ACK 必须回传手机，失败不能静默
  mavlink_msg_command_ack_pack(1, 1, &m, 300, MAV_RESULT_ACCEPTED);
  port.inject(m);
  mav.tick();
  TEST_ASSERT_TRUE(link.has("route.start", "\"ok\":true"));

  // 停止航线 → AUTO_LOITER（保持位置）；App 再发 px4.manual 交还手动
  clk.t += 100;
  port.tx.clear();
  TEST_ASSERT_TRUE(mav.stopRoute());
  TxCollector stopc;
  stopc.parse(port.tx);
  bool loiter_mode = false;
  for (auto& msg : stopc.msgs) {
    if (msg.msgid != MAVLINK_MSG_ID_COMMAND_LONG) continue;
    mavlink_command_long_t cl;
    mavlink_msg_command_long_decode(&msg, &cl);
    if (cl.command == 176 && static_cast<uint8_t>(cl.param2) == 4 &&
        static_cast<uint8_t>(cl.param3) == 3)
      loiter_mode = true;
  }
  TEST_ASSERT_TRUE(loiter_mode);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(testSpeedMapperClamp);
  RUN_TEST(testParamStoreValidation);
  RUN_TEST(testParamRoundtrip);
  RUN_TEST(testParamV6Migration);
  RUN_TEST(testModeManager);
  RUN_TEST(testCoords);
  RUN_TEST(testPurePursuit);
  RUN_TEST(testSimplify);
  RUN_TEST(testHeadingFusion);
  RUN_TEST(testStraightAssist);
  RUN_TEST(testStraightAssistEx);
  RUN_TEST(testSteerCal);
  RUN_TEST(testSteerAngleLoop);
  RUN_TEST(testDriveAssist);
  RUN_TEST(testNmea);
  RUN_TEST(testObstacleGuard);
  RUN_TEST(testRangeCapSymmetric);
  RUN_TEST(testSpeedCal);
  RUN_TEST(testGridAndValley);
  RUN_TEST(testMagCal);
  RUN_TEST(testAuxController);
  RUN_TEST(testBatteryGuard);
  RUN_TEST(testBuzzer);
  RUN_TEST(testTripGuard);
  RUN_TEST(testTrickPlayer);
  RUN_TEST(testTxQueue);
  RUN_TEST(testBridgeMixer);
  RUN_TEST(testMavlinkBridge);
  RUN_TEST(testGeoFence);
  RUN_TEST(testTrailRecorder);
  RUN_TEST(testMavlinkDistanceStream);
  RUN_TEST(testMavlinkMissionUpload);
  return UNITY_END();
}