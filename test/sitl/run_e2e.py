#!/usr/bin/env python3
"""PX4 SIH (SITL) 闭环验证脚本。

链路：本脚本 ⇄(stdin/stdout JSON)⇄ sitl 测试桩(BridgeApp+MavlinkBridge) ⇄(UDP MAVLink)⇄ PX4 SIH
覆盖：px4.status/arm、drive.manual(手动行驶)、mock.range(前后避障限幅)、speed.cal(ToF 测速标定)、
     route.upload/start(航点)、rth.start(返航)、follow.pos/start/stop(Offboard 跟随)、px4.disarm、
     param.get/set(PX4 参数桥)、AUTO 避障→HOLD(rover_obstacle_guard)、围栏上传/GF_ACTION、
     route.retrace(原路返回自动 MISSION)。

前置：make px4_sitl_default 已构建；pio run -e sitl 已构建。
用法：python3 test/sitl/run_e2e.py
"""
import json
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import threading
import time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
PX4_DIR = os.environ.get("PX4_DIR", "/home/ubuntu/data/wq/PX4-Autopilot")
PX4_BUILD = os.path.join(PX4_DIR, "build", "px4_sitl_default")
PX4_BIN = os.path.join(PX4_BUILD, "bin", "px4")
HARNESS = os.path.join(ROOT, ".pio", "build", "sitl", "program")
LOG_DIR = "/tmp/sitl_e2e"
SIM_MODEL = "sihsim_rover_ackermann"

R = []  # [(phase, ok, detail)]


class Fail(Exception):
    pass


def log(msg):
    print(msg, flush=True)


def record(phase, ok, detail=""):
    R.append((phase, ok, detail))
    log(f"[{'PASS' if ok else 'FAIL'}] {phase} {detail}")


def dist_m(lat1, lon1, lat2, lon2):
    dn = (lat2 - lat1) * 111320.0
    de = (lon2 - lon1) * 111320.0 * math.cos(math.radians((lat1 + lat2) / 2))
    return math.hypot(dn, de)


def offset(lat, lon, north_m, east_m):
    dlat = north_m / 111320.0
    dlon = east_m / (111320.0 * math.cos(math.radians(lat)))
    return lat + dlat, lon + dlon


class Harness:
    def __init__(self, err_path):
        self.proc = subprocess.Popen(
            [HARNESS], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            stderr=open(err_path, "w"), text=True, bufsize=1)
        self.lock = threading.Lock()
        self.pending = []      # 响应/事件（未被消费的 JSON）
        self.last_tele = None
        self.seq = 0
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self):
        for line in self.proc.stdout:
            line = line.strip()
            if not line:
                continue
            try:
                j = json.loads(line)
            except json.JSONDecodeError:
                continue
            with self.lock:
                if j.get("cmd") == "telemetry":
                    self.last_tele = j.get("data") or {}
                else:
                    self.pending.append(j)

    def alive(self):
        return self.proc.poll() is None

    def send(self, cmd, data=None):
        if not self.alive():
            raise Fail(f"harness exited rc={self.proc.poll()}")
        self.seq += 1
        msg = {"cmd": cmd, "seq": self.seq, "data": data or {}}
        try:
            self.proc.stdin.write(json.dumps(msg) + "\n")
            self.proc.stdin.flush()
        except BrokenPipeError:
            raise Fail("harness stdin closed")
        return self.seq

    def wait(self, pred, timeout, what):
        deadline = time.time() + timeout
        while time.time() < deadline:
            with self.lock:
                for i, j in enumerate(self.pending):
                    if pred(j):
                        del self.pending[i]
                        return j
            if not self.alive():
                raise Fail(f"harness exited rc={self.proc.poll()} while waiting {what}")
            time.sleep(0.02)
        return None

    def wait_resp(self, cmd, seq, timeout=5):
        r = self.wait(lambda j: j.get("cmd") == cmd and j.get("seq") == seq,
                      timeout, f"resp {cmd}")
        if r is None:
            raise Fail(f"no response to {cmd} seq={seq} in {timeout}s")
        return r

    def call(self, cmd, data=None, timeout=5):
        seq = self.send(cmd, data)
        return self.wait_resp(cmd, seq, timeout)

    def wait_event(self, name, timeout, pred=None):
        def match(j):
            if j.get("event") != name:
                return False
            return pred is None or pred(j.get("data") or {})
        return self.wait(match, timeout, f"event {name}")

    def tele(self):
        with self.lock:
            return dict(self.last_tele) if self.last_tele else None

    def wait_tele(self, pred, timeout, what):
        deadline = time.time() + timeout
        while time.time() < deadline:
            t = self.tele()
            if t is not None and pred(t):
                return t
            if not self.alive():
                raise Fail(f"harness exited rc={self.proc.poll()} while waiting {what}")
            time.sleep(0.05)
        return None

    def stop(self):
        try:
            self.proc.stdin.close()
        except Exception:
            pass
        self.proc.terminate()
        try:
            self.proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            self.proc.kill()


def start_px4(px4_log):
    # 清参数文件：每次从 airframe 默认值起跑，行为可复现
    for f in ("parameters.bson", "parameters_backup.bson"):
        p = os.path.join(PX4_BUILD, "rootfs", "fs", f)
        if os.path.exists(p):
            os.remove(p)
    env = dict(os.environ)
    env["PX4_SIM_MODEL"] = SIM_MODEL
    for k in ("PX4_SYS_AUTOSTART", "PX4_SIMULATOR"):
        env.pop(k, None)
    logf = open(px4_log, "w")
    proc = subprocess.Popen([PX4_BIN, "-d"], cwd=PX4_BUILD, env=env,
                            stdout=logf, stderr=subprocess.STDOUT)
    log(f"[info] PX4 SITL pid={proc.pid} ({SIM_MODEL}), log={px4_log}")
    return proc


def px4_tool(args, timeout=10):
    r = subprocess.run([os.path.join(PX4_BUILD, "bin", args[0])] + args[1:],
                       cwd=PX4_BUILD, capture_output=True, text=True, timeout=timeout)
    return (r.stdout + r.stderr).strip()


def px4_listen(topic, timeout=3):
    """px4-listener 会持续打印，超时视为成功并返回已收内容。"""
    try:
        return px4_tool(["px4-listener", topic], timeout=timeout)
    except subprocess.TimeoutExpired as e:
        out = e.stdout or ""
        err = e.stderr or ""
        if isinstance(out, bytes):
            out = out.decode(errors="replace")
        if isinstance(err, bytes):
            err = err.decode(errors="replace")
        return (out + err).strip()


def px4_param(name):
    out = px4_tool(["px4-param", "show", name])
    m = re.search(rf"{re.escape(name)}\s+\[[^\]]*\]\s*:\s*([-0-9.]+)", out)
    return float(m.group(1)) if m else None


def apply_rc_preset():
    """模拟 QGC RC 校准后的参数：MAVLink RC override 才会被 manual_control 选中。

    PX4 本版本 COM_RC_IN_MODE 默认 1(仅 MAVLink 摇杆)，RC_CHANNELS_OVERRIDE 走
    rc_update → SOURCE_RC 通道，会被选择器忽略；且 RC_CHAN_CNT>0 + RC_MAP_* 才让
    manual_control_input.valid=true。实车需在 QGC 做一次 RC 校准（见 README/计划）。
    """
    want = {"COM_RC_IN_MODE": 0, "RC_CHAN_CNT": 4,
            "RC_MAP_ROLL": 1, "RC_MAP_THROTTLE": 3,
            # RTL 到达后 rover 会被 land 检测判"落地"并自动上锁，之后 Offboard 切换/心跳均异常；
            # 实车 rover 同理，应由显式 px4.disarm 上锁
            "COM_DISARM_LAND": -1}
    for ch in (1, 2, 3, 4):
        want[f"RC{ch}_MIN"], want[f"RC{ch}_TRIM"], want[f"RC{ch}_MAX"] = 1000, 1500, 2000
    for k, v in want.items():
        px4_tool(["px4-param", "set", k, str(v)])
    time.sleep(1.0)
    bad = [f"{k}={px4_param(k)}" for k, v in want.items() if px4_param(k) != v]
    if bad:
        raise Fail("RC 预设未生效: " + ", ".join(bad))
    record("rc.preset", True,
           "COM_RC_IN_MODE=0, RC_CHAN_CNT=4, RC_MAP_ROLL=1, RC_MAP_THROTTLE=3, COM_DISARM_LAND=-1, RC1-4 校准")


def wait_status(h, pred, timeout, what):
    """轮询 px4.status（PX4 侧真实模式/解锁态；手机在线空闲时遥测 mode 也应反映真实模式）。"""
    deadline = time.time() + timeout
    last = None
    while time.time() < deadline:
        r = h.call("px4.status", {}, timeout=3)
        d = (r.get("data") or {}) if r else {}
        last = d
        if r and r.get("ok") and pred(d):
            return d
        time.sleep(0.25)
    log(f"[info] wait {what} timeout, last px4.status={last}")
    return None


def wait_px4_up(px4, h, timeout=120):
    deadline = time.time() + timeout
    last = None
    while time.time() < deadline:
        if px4.poll() is not None:
            raise Fail(f"PX4 exited rc={px4.returncode} (see {LOG_DIR}/px4.log)")
        r = h.call("px4.status", {}, timeout=3)
        d = r.get("data") or {}
        if r.get("ok") and d.get("connected"):
            last = d
            if d.get("gps_fix", 0) >= 3 and d.get("sats", 0) > 0:
                return d
        time.sleep(0.5)
    raise Fail(f"PX4 未就绪 (last={last})")


def phase_arm(h):
    home = None
    for attempt in range(1, 6):
        r = h.call("px4.arm", {}, timeout=3)
        if not r.get("ok"):
            raise Fail(f"px4.arm 响应失败: {r}")
        ack = h.wait_event("arm.result", 8)
        if ack and (ack.get("data") or {}).get("ok"):
            st = wait_status(h, lambda d: d.get("armed") is True, 5, "armed")
            if st is None:
                raise Fail("收到 arm.result ok 但 px4.status 未见 armed")
            t = h.tele()
            home = (t["lat"], t["lon"])
            record("arm", True, f"attempt={attempt} mode={st.get('mode')} home={home}")
            return home
        logs = []
        while True:
            e = h.wait(lambda j: j.get("event") == "px4.log", 0.1, "px4.log")
            if e is None:
                break
            logs.append((e.get("data") or {}).get("text", ""))
        log(f"[info] arm attempt {attempt} denied, ack={ack and ack.get('data')}, logs={logs[-3:]}")
        time.sleep(2)
    raise Fail("解锁连续失败 5 次")


def phase_drive(h):
    # SIH 车静摩擦≈98N，默认 thr_limit_us=100 使 esc 最高 1600µs → PX4 油门 0.2 → 推力 80N，车必不动。
    # 通过桥接 param.set 抬高限幅（同时验证本地参数路由），400 → 0.4 杆量时 esc 1700µs → 160N。
    for name, value in (("thr_limit_us", 400),):
        r = h.call("param.set", {"name": name, "value": value}, timeout=2)
        if not r.get("ok"):
            raise Fail(f"param.set {name} 失败: {r}")
    r = h.call("param.get", {"name": "thr_limit_us"}, timeout=2)
    got = (r.get("data") or {}).get("thr_limit_us")
    if got is None or abs(got - 400) > 0.01:
        raise Fail(f"thr_limit_us 回读异常: {r}")
    t0 = h.tele()
    if t0 is None:
        raise Fail("无遥测")
    lat0, lon0 = t0["lat"], t0["lon"]
    speed_max = 0.0
    end = time.time() + 1.5
    while time.time() < end:
        h.call("drive.manual", {"throttle": 0.4, "steer": 0.0}, timeout=1)
        t = h.tele()
        if t:
            speed_max = max(speed_max, t.get("speed", 0.0))
        time.sleep(0.05)
    end = time.time() + 2.0
    while time.time() < end:
        h.call("drive.manual", {"throttle": 0.0, "steer": 0.0}, timeout=1)
        time.sleep(0.05)
    time.sleep(0.5)
    t1 = h.tele()
    moved = dist_m(lat0, lon0, t1["lat"], t1["lon"])
    ok = moved > 0.5 or speed_max > 0.2
    record("drive.manual", ok, f"moved={moved:.2f}m speed_max={speed_max:.2f}m/s")
    if not ok:
        raise Fail("手动油门未使车移动")


def phase_range(h):
    """后向避障限幅：mock.range 注入前后距离，100Hz 混合输出按行驶方向限幅。

    前置 phase_drive 已设 thr_limit_us=400：0.4 杆量 → 前进 1700 / 倒车 1300。
    rear=1200mm → cap 0.8 → 倒车 1340；rear=300mm(≤stop 400) → 归中 1500；
    rear=-1 解除；倒车忽略 front，前进忽略 rear。
    """
    def set_range(front, rear):
        r = h.call("mock.range", {"front_mm": front, "rear_mm": rear}, timeout=2)
        d = r.get("data") or {}
        if not r.get("ok") or d.get("front_mm") != front or d.get("rear_mm") != rear:
            raise Fail(f"mock.range 响应异常: {r}")

    def drive_expect(thr, want, what, timeout=3.0):
        deadline = time.time() + timeout
        last = None
        while time.time() < deadline:
            h.call("drive.manual", {"throttle": thr, "steer": 0.0}, timeout=1)
            t = h.tele()
            if t:
                last = t.get("esc_us")
                if last is not None and abs(last - want) <= 2:
                    record(what, True, f"esc_us={last} (want {want})")
                    return
            time.sleep(0.1)
        record(what, False, f"esc_us={last} (want {want})")
        raise Fail(f"{what}: esc_us={last} 期望 {want}")

    set_range(-1, -1)
    drive_expect(-0.4, 1300, "range.reverse_base")
    set_range(-1, 1200)
    drive_expect(-0.4, 1340, "range.rear_cap")
    set_range(-1, 300)
    drive_expect(-0.4, 1500, "range.rear_stop")
    set_range(-1, -1)
    drive_expect(-0.4, 1300, "range.rear_clear")
    # 方向隔离：倒车只看后向（front=300 不参与），前进只看前向（rear=300 不参与）
    set_range(300, 1200)
    drive_expect(-0.4, 1340, "range.rear_only_reverse")
    set_range(300, -1)
    drive_expect(0.4, 1500, "range.front_stop")
    set_range(-1, 300)
    drive_expect(0.4, 1700, "range.front_clear")
    set_range(-1, -1)
    end = time.time() + 0.6
    while time.time() < end:
        h.call("drive.manual", {"throttle": 0.0, "steer": 0.0}, timeout=1)
        time.sleep(0.1)


def phase_speedcal(h):
    """ToF 测速标定：mock 距离匀速变化 + 稳定油门 → 表内出现对应 PWM 的速度。

    thr_limit_us=400（phase_drive 已设）：throttle 0.2 → esc 1600，-0.2 → 1400。
    距离以 500mm/s 递减，2.6s 内前 2.2s 距离 >1400mm，避障限幅不介入，esc 稳定。
    """
    def set_ramp(front_mm, front_ramp, rear_mm, rear_ramp):
        r = h.call("mock.range", {"front_mm": front_mm, "rear_mm": rear_mm,
                                  "front_ramp_mmps": front_ramp,
                                  "rear_ramp_mmps": rear_ramp}, timeout=2)
        if not r.get("ok"):
            raise Fail(f"mock.range 响应异常: {r}")

    def hold(thr, secs):
        end = time.time() + secs
        while time.time() < end:
            h.call("drive.manual", {"throttle": thr, "steer": 0.0}, timeout=1)
            time.sleep(0.05)

    def cal_bin(off):
        r = h.call("speed.cal", {}, timeout=2)
        if not r.get("ok"):
            raise Fail(f"speed.cal 响应异常: {r}")
        for b in (r.get("data") or {}).get("bins") or []:
            if b.get("off") == off:
                return b
        return None

    r = h.call("speed.clear", {}, timeout=2)
    if not r.get("ok"):
        raise Fail(f"speed.clear 响应异常: {r}")
    set_ramp(2500, -500, -1, 0)
    hold(0.2, 2.6)
    b = cal_bin(100)
    ok = b is not None and abs(b["speed"] - 0.5) <= 0.12 and b["n"] >= 2
    record("speed.cal_fwd", ok, f"bin={b}")
    if not ok:
        raise Fail("前进标定未生成 1600µs→0.5m/s 条目")
    set_ramp(-1, 0, 2500, -500)
    hold(-0.2, 2.6)
    b = cal_bin(-100)
    ok = b is not None and abs(b["speed"] - 0.5) <= 0.12 and b["n"] >= 2
    record("speed.cal_rev", ok, f"bin={b}")
    if not ok:
        raise Fail("倒车标定未生成 1400µs→0.5m/s 条目")
    h.call("speed.clear", {}, timeout=2)
    r = h.call("speed.cal", {}, timeout=2)
    d = r.get("data") or {}
    ok = (d.get("samples") or 0) == 0 and not (d.get("bins") or [])
    record("speed.cal_clear", ok,
           f"samples={d.get('samples')} bins={len(d.get('bins') or [])}")
    set_ramp(-1, 0, -1, 0)
    hold(0.0, 0.5)
    if not ok:
        raise Fail("speed.clear 后表未清空")


def phase_mission(h):
    t = h.tele()
    lat0, lon0 = t["lat"], t["lon"]
    p1 = offset(lat0, lon0, 6, 0)
    p2 = offset(*p1, 6, 0)
    p3 = offset(*p2, 0, 6)
    pts = [{"lat": a, "lon": b} for a, b in (p1, p2, p3)]
    r = h.call("route.upload", {"coordinate": "wgs84", "points": pts}, timeout=3)
    if not r.get("ok") or (r.get("data") or {}).get("count") != 3:
        raise Fail(f"route.upload 响应异常: {r}")
    ev = h.wait_event("route.upload", 8)
    if ev is None:
        raise Fail("等待 MISSION_ACK 超时")
    ed = ev.get("data") or {}
    if not ed.get("ok"):
        raise Fail(f"PX4 拒绝航点上传: type={ed.get('type')}")
    record("route.upload", True, f"3 个航点已接收 (type={ed.get('type')})")
    # MISSION_START 检查 mission_result.mission_id>0（navigator 异步更新），ACK 后立即发会被拒
    time.sleep(1.5)
    log("[info] mission_result: " + px4_listen("mission_result").replace("\n", " | ")[:400])
    st = None
    attempt = 0
    for attempt in range(1, 7):
        r = h.call("route.start", {}, timeout=3)
        if not r.get("ok"):
            raise Fail(f"route.start 响应失败: {r}")
        st = wait_status(h, lambda d: d.get("mode") == "MISSION", 4, "MISSION 模式")
        if st is not None:
            break
        log(f"[info] route.start attempt {attempt} 未进入 MISSION，1s 后重试")
        time.sleep(1.0)
    if st is None:
        log("[info] mission_result: " + px4_listen("mission_result").replace("\n", " | ")[:400])
        raise Fail(f"未进入 MISSION 模式 (status={h.call('px4.status', timeout=3)})")
    record("route.mode", True, f"已进入 MISSION (attempt={attempt})")
    # failsafe 语义回归：手机在线但不推摇杆 ≠ 丢控。此时物理 RC 无效、drive.manual 已停发，
    # 混合器必须输出有效中位杆（failsafe=false），遥测 mode 反映真实 PX4 模式而非 FAILSAFE。
    tt = h.wait_tele(lambda d: d.get("mode") == "MISSION", 5, "telemetry mode MISSION")
    cur_mode = (h.tele() or {}).get("mode")
    record("mix.no_false_failsafe", tt is not None, f"telemetry mode={cur_mode}")
    if tt is None:
        raise Fail(f"手机在线空闲时遥测 mode={cur_mode}（误判丢控，failsafe 语义回归）")
    for i, wp in enumerate((p1, p2, p3), 1):
        dmin = 1e9
        deadline = time.time() + 30
        reached = False
        while time.time() < deadline:
            t = h.tele()
            if t:
                d = dist_m(t["lat"], t["lon"], *wp)
                dmin = min(dmin, d)
                if d < 1.5:
                    reached = True
                    break
            time.sleep(0.1)
        record(f"route.wp{i}", reached, f"min_dist={dmin:.2f}m")
        if not reached:
            raise Fail(f"航点 {i} 未到达")


def phase_obstacle(h):
    """AUTO 模式下前向障碍 → PX4 rover_obstacle_guard 切 HOLD；清除后保持 HOLD，手动恢复任务。

    前置：S3 桩 10Hz 把 mock 距离以 DISTANCE_SENSOR 发给 PX4；守卫仅保护 AUTO_MISSION/RTL/Offboard。
    """
    def set_range(front, rear):
        r = h.call("mock.range", {"front_mm": front, "rear_mm": rear}, timeout=2)
        if not r.get("ok"):
            raise Fail(f"mock.range 响应异常: {r}")

    def start_mission(what, retries=6):
        st = None
        for attempt in range(1, retries + 1):
            h.call("route.start", {}, timeout=3)
            st = wait_status(h, lambda d: d.get("mode") == "MISSION", 4, what)
            if st is not None:
                return st
            time.sleep(1.0)
        return None

    t = h.tele()
    lat0, lon0 = t["lat"], t["lon"]
    pts = []
    a, b = lat0, lon0
    for _ in range(4):
        a, b = offset(a, b, 8, 0)
        pts.append({"lat": a, "lon": b})
    r = h.call("route.upload", {"coordinate": "wgs84", "points": pts}, timeout=3)
    if not r.get("ok"):
        raise Fail(f"route.upload 响应异常: {r}")
    ev = h.wait_event("route.upload", 8)
    if ev is None or not (ev.get("data") or {}).get("ok"):
        raise Fail(f"避障测试航线上传失败: {ev}")
    time.sleep(1.5)
    if start_mission("避障 MISSION") is None:
        raise Fail("避障测试未进入 MISSION 模式")
    if h.wait_tele(lambda d: d.get("speed", 0.0) > 0.2, 10, "车辆前进") is None:
        raise Fail("避障测试车辆未起步")
    set_range(300, -1)  # 0.3m < OBG_STOP_M(0.6) + lookahead
    st = wait_status(h, lambda d: d.get("mode") == "HOLD", 8, "障碍 HOLD")
    record("obstacle.hold", st is not None, f"mode={(st or {}).get('mode')}")
    if st is None:
        raise Fail(f"前向障碍未触发 HOLD (status={h.call('px4.status', timeout=3)})")
    # 清除障碍后不得自动恢复（手动恢复语义）
    set_range(-1, -1)
    time.sleep(2.0)
    cur = wait_status(h, lambda d: True, 2, "当前模式")
    still_hold = (cur or {}).get("mode") == "HOLD"
    record("obstacle.latch", still_hold, f"mode={(cur or {}).get('mode')}")
    if not still_hold:
        raise Fail("障碍清除后未保持 HOLD")
    st = start_mission("恢复 MISSION")
    record("obstacle.resume", st is not None, f"mode={(st or {}).get('mode')}")
    if st is None:
        raise Fail("手动恢复 MISSION 失败")
    h.call("route.stop", {}, timeout=3)
    wait_status(h, lambda d: d.get("mode") == "HOLD", 4, "停车 HOLD")


def phase_fence(h, home):
    """围栏上传：S3 多边形 → PX4 MISSION_TYPE_FENCE；ACK 后 GF_ACTION=2；解除恢复 0。"""
    t = h.tele()
    lat, lon = t["lat"], t["lon"]
    # 矩形同时包含 Home 与当前位置，避免 PX4 校验丢弃围栏
    margin = 15.0 / 111320.0
    lat0, lat1 = min(lat, home[0]) - margin, max(lat, home[0]) + margin
    lon0, lon1 = min(lon, home[1]) - margin, max(lon, home[1]) + margin
    pts = [{"lat": lat0, "lon": lon0}, {"lat": lat0, "lon": lon1},
           {"lat": lat1, "lon": lon1}, {"lat": lat1, "lon": lon0}]
    r = h.call("fence.set", {"coordinate": "wgs84", "points": pts, "action": 2}, timeout=3)
    if not r.get("ok"):
        raise Fail(f"fence.set 响应异常: {r}")
    ev = h.wait_event("fence.upload", 10)
    if ev is None or not (ev.get("data") or {}).get("ok"):
        raise Fail(f"围栏上传失败: {ev}")
    record("fence.upload", True, f"4 点 ACK type={(ev.get('data') or {}).get('type')}")

    # ACK 后延迟 1s 才置 GF_ACTION=2（避免加载瞬间被 Home/当前位置校验丢弃）
    val = None
    deadline = time.time() + 8
    while time.time() < deadline:
        val = px4_param("GF_ACTION")
        if val == 2:
            break
        time.sleep(0.3)
    record("fence.gf_action", val == 2, f"GF_ACTION={val}")
    tt = h.wait_tele(lambda d: d.get("fence_active") is True, 3, "telemetry fence_active")
    record("fence.active", tt is not None, f"fence_active={(h.tele() or {}).get('fence_active')}")
    if val != 2 or tt is None:
        raise Fail(f"围栏未生效 (GF_ACTION={val})")

    r = h.call("fence.clear", {}, timeout=3)
    ok = r.get("ok")
    val = None
    deadline = time.time() + 6
    while time.time() < deadline:
        val = px4_param("GF_ACTION")
        if val == 0:
            break
        time.sleep(0.3)
    tt = h.wait_tele(lambda d: d.get("fence_active") is False, 3, "telemetry fence inactive")
    record("fence.clear", bool(ok) and val == 0 and tt is not None, f"GF_ACTION={val}")
    if not ok or val != 0 or tt is None:
        raise Fail("围栏解除未生效")


def phase_retrace(h):
    """原路返回：清空轨迹 → 手动行驶记录 ≥2 点 → route.retrace 上传反向航线并自动 MISSION。"""
    r = h.call("trail.clear", {}, timeout=2)
    if not r.get("ok"):
        raise Fail(f"trail.clear 响应异常: {r}")
    # 切 MANUAL（enterManual 随 arm 命令先发；已解锁时 arm 本身被拒不影响手动模式）
    h.call("px4.arm", {}, timeout=3)
    if wait_status(h, lambda d: d.get("mode") == "MANUAL", 5, "MANUAL 模式") is None:
        raise Fail("切 MANUAL 失败，无法录制轨迹")
    h.call("mock.range", {"front_mm": -1, "rear_mm": -1}, timeout=2)
    end = time.time() + 5.0
    while time.time() < end:
        h.call("drive.manual", {"throttle": 0.4, "steer": 0.0}, timeout=1)
        time.sleep(0.05)
    end = time.time() + 1.0
    while time.time() < end:
        h.call("drive.manual", {"throttle": 0.0, "steer": 0.0}, timeout=1)
        time.sleep(0.05)
    tt = h.wait_tele(lambda d: (d.get("trail_pts") or 0) >= 2, 6, "轨迹记录")
    n = (h.tele() or {}).get("trail_pts")
    record("trail.record", tt is not None, f"trail_pts={n}")
    if tt is None:
        raise Fail(f"轨迹不足 2 点 (trail_pts={n})")

    r = h.call("route.retrace", {}, timeout=3)
    if not r.get("ok"):
        raise Fail(f"route.retrace 响应异常: {r}")
    cnt = (r.get("data") or {}).get("count")
    ev = h.wait_event("route.upload", 10, lambda d: d.get("auto") is True)
    ok = ev is not None and (ev.get("data") or {}).get("ok")
    record("retrace.upload", bool(ok), f"count={cnt} data={(ev or {}).get('data')}")
    if not ok:
        raise Fail(f"反向航线上传失败: {ev}")
    st = wait_status(h, lambda d: d.get("mode") == "MISSION", 10, "retrace 自动 MISSION")
    record("retrace.autostart", st is not None, f"mode={(st or {}).get('mode')}")
    if st is None:
        raise Fail("原路返回未自动开始 MISSION")
    h.call("route.stop", {}, timeout=3)
    wait_status(h, lambda d: d.get("mode") == "HOLD", 4, "retrace 停车")


def phase_rth(h, home):
    r = h.call("rth.start", {}, timeout=3)
    if not r.get("ok"):
        raise Fail(f"rth.start 响应失败: {r}")
    st = wait_status(h, lambda d: d.get("mode") == "RTH", 10, "RTH 模式")
    if st is None:
        raise Fail(f"未进入 RTH 模式 (status={h.call('px4.status', timeout=3)})")
    dmin = 1e9
    deadline = time.time() + 60
    arrived = False
    while time.time() < deadline:
        t = h.tele()
        if t:
            d = dist_m(t["lat"], t["lon"], *home)
            dmin = min(dmin, d)
            if d < 2.0:
                arrived = True
                break
        time.sleep(0.1)
    record("rth.arrive", arrived, f"min_dist_home={dmin:.2f}m")
    if not arrived:
        raise Fail("返航未到达 home")


def phase_follow(h):
    t = h.tele()
    lat0, lon0 = t["lat"], t["lon"]
    tgt = offset(lat0, lon0, 8, 0)
    d0 = dist_m(lat0, lon0, *tgt)
    r = h.call("follow.pos", {"coordinate": "wgs84", "lat": tgt[0], "lon": tgt[1]}, timeout=3)
    if not r.get("ok"):
        raise Fail(f"follow.pos 响应失败: {r}")
    r = h.call("follow.start", {}, timeout=3)
    if not r.get("ok"):
        raise Fail(f"follow.start 响应失败: {r}")
    st = wait_status(h, lambda d: d.get("mode") == "FOLLOW", 8, "FOLLOW 模式")
    if st is None:
        # 若设定点流首包尚未被 PX4 接收，Offboard 切换会被拒，重发一次
        log("[info] FOLLOW 首次未切换，重发 follow.start")
        h.call("follow.start", {}, timeout=3)
        st = wait_status(h, lambda d: d.get("mode") == "FOLLOW", 8, "FOLLOW 模式(重试)")
    if st is None:
        raise Fail(f"未进入 FOLLOW/Offboard 模式 (status={h.call('px4.status', timeout=3)})")
    dmin = d0
    speed_max = 0.0
    deadline = time.time() + 30
    moving = False
    while time.time() < deadline:
        t = h.tele()
        if t:
            d = dist_m(t["lat"], t["lon"], *tgt)
            dmin = min(dmin, d)
            speed_max = max(speed_max, t.get("speed", 0.0))
            if d < d0 - 1.5 or speed_max > 0.2:
                moving = True
                break
        time.sleep(0.1)
    record("follow.move", moving, f"d0={d0:.2f} dmin={dmin:.2f} speed_max={speed_max:.2f}")
    r = h.call("follow.stop", {}, timeout=3)
    if not r.get("ok"):
        raise Fail(f"follow.stop 响应失败: {r}")
    st = wait_status(h, lambda d: d.get("mode") == "HOLD", 10, "HOLD 模式")
    cur = st or wait_status(h, lambda d: True, 1, "当前模式")
    record("follow.stop", st is not None, f"mode={(cur or {}).get('mode')}")
    if not moving:
        raise Fail("跟随未产生运动")


def phase_param(h):
    val = None
    for _ in range(30):
        r = h.call("param.get", {"name": "RA_WHEEL_BASE"}, timeout=2)
        d = r.get("data") or {}
        if r.get("ok") and "RA_WHEEL_BASE" in d:
            val = d["RA_WHEEL_BASE"]
            break
        time.sleep(0.3)
    if val is None:
        raise Fail("param.get RA_WHEEL_BASE 无缓存值")
    ok0 = abs(val - 0.321) < 0.02
    record("param.get", ok0, f"RA_WHEEL_BASE={val}")
    r = h.call("param.set", {"name": "RA_WHEEL_BASE", "value": 0.3}, timeout=2)
    if not r.get("ok"):
        raise Fail(f"param.set 响应失败: {r}")
    time.sleep(0.6)
    r = h.call("param.get", {"name": "RA_WHEEL_BASE"}, timeout=2)
    v2 = (r.get("data") or {}).get("RA_WHEEL_BASE")
    ok1 = v2 is not None and abs(v2 - 0.3) < 0.01
    record("param.set", ok1, f"after set={v2}")
    h.call("param.set", {"name": "RA_WHEEL_BASE", "value": val}, timeout=2)
    time.sleep(0.6)
    if not ok1:
        raise Fail("PARAM_SET 未回读生效")


def phase_disarm(h):
    r = h.call("px4.disarm", {}, timeout=3)
    if not r.get("ok"):
        raise Fail(f"px4.disarm 响应失败: {r}")
    # SIH 锁步怪癖：下锁后 actuator_outputs_sim 停发，仿真线程每轮空等 10s → PX4 主循环约 0.1Hz，
    # 心跳断流，px4.status 不可用；实机无此问题。用 COMMAND_ACK（与 PX4 日志 "Disarmed by external
    # command" 同时出现）确认 PX4 已接受 disarm。
    ack = h.wait_event("arm.result", 5, lambda d: d.get("ok"))
    ok = ack is not None
    record("disarm", ok, f"ack={(ack or {}).get('data')}")
    if not ok:
        de = None
        while True:
            e = h.wait(lambda j: j.get("event") == "arm.result", 0.1, "arm.result")
            if e is None:
                break
            de = e
        raise Fail(f"disarm 未收到成功 COMMAND_ACK (last={de})")


def main():
    for p in (HARNESS, PX4_BIN):
        if not os.path.exists(p):
            log(f"[error] 缺少 {p}（先构建）")
            return 2
    os.makedirs(LOG_DIR, exist_ok=True)
    h = Harness(os.path.join(LOG_DIR, "harness.err"))
    px4 = None
    try:
        px4 = start_px4(os.path.join(LOG_DIR, "px4.log"))
        st = wait_px4_up(px4, h)
        record("connect", True, f"gps_fix={st['gps_fix']} sats={st['sats']} state={st.get('px4_state')}")
        apply_rc_preset()
        log("[info] 等待 EKF 收敛 5s")
        time.sleep(5)
        t = h.tele()
        log(f"[info] tele: mode={t.get('mode')} speed={t.get('speed')} lat={t.get('lat')} lon={t.get('lon')}")
        home = phase_arm(h)
        phase_drive(h)
        phase_range(h)
        phase_speedcal(h)
        phase_mission(h)
        phase_obstacle(h)
        phase_fence(h, home)
        phase_retrace(h)
        phase_rth(h, home)
        phase_follow(h)
        phase_param(h)
        phase_disarm(h)
    except Fail as e:
        log(f"[FAIL] {e}")
        R.append(("abort", False, str(e)))
        try:
            if h.alive():
                h.call("px4.disarm", {}, timeout=2)
        except Exception:
            pass
    finally:
        h.stop()
        if px4 is not None:
            if px4.poll() is None:
                px4.send_signal(signal.SIGINT)
                try:
                    px4.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    px4.kill()
    passed = sum(1 for _, ok, _ in R if ok)
    log(f"\n==== 结果: {passed}/{len(R)} 通过 ====")
    for phase, ok, detail in R:
        log(f"  {'PASS' if ok else 'FAIL'}  {phase:16s} {detail}")
    log(f"日志: {LOG_DIR}/px4.log {LOG_DIR}/harness.err")
    return 0 if passed == len(R) else 1


if __name__ == "__main__":
    sys.exit(main())