#!/usr/bin/env python3
"""把 PX4 配成通用阿克曼车（airframe 51000）+ 现车几何/RC/安全参数 + 整定初值。

用法：
  python3 apply_ackermann.py [--port /dev/ttyACM0] [--reboot] [--apply]
默认只读打印当前值（dry-run）；加 --apply 才写入；加 --reboot 重启飞控使 airframe 生效。

依据：PX4-Autopilot ROMFS/.../airframes/51000_generic_rover_ackermann
      → rc.rover_ackermann_defaults（MAV_TYPE=10 CA_AIRFRAME=5 EKF2_MAG_TYPE=1 等自动默认）
2026-12-07 更新（PX4 SITL 全链路验证结论）：
  - RC_CHAN_CNT 必须 >0，否则 rc_update 不产出有效 manual_control（RC/override 全被忽略）；
  - COM_DISARM_LAND=-1 禁用落地自动上锁（rover 静止会被判"落地"，RTL 结束即自动 disarm）；
  - rover_ackermann 自检要求 RO_MAX_THR_SPEED / RO_YAW_RATE_LIM / RO_SPEED_LIM /
    RA_WHEEL_BASE / RA_MAX_STR_ANG >0，否则 AUTO/RTL/Offboard 完全不出力；
  - 整定类参数（TUNING）只在当前值无效(<=0)时播种，实车整定后重跑不会覆盖。
注意：EKF2_MAG_TYPE=1 要求融合罗盘（GPS 内置 HMC5883L，已装车并校准）。
"""
import argparse
import struct
import sys
import time

from pymavlink import mavutil

# pymavlink 2.4.x 解析 bug：实例消息（如 PX4 的 HIGHRES_IMU, _instance_field='id'）
# 首条若实例字段为 None 会按"无实例"存入裸消息（_instances=None），下一条带 id 的
# 同类型消息会在 add_message 里对 None 赋值抛 TypeError。补丁：直接补建空字典后重试。
_orig_add_message = mavutil.add_message


def _safe_add_message(messages, mtype, msg):
    try:
        _orig_add_message(messages, mtype, msg)
    except TypeError:
        messages[mtype]._instances = {}
        _orig_add_message(messages, mtype, msg)


mavutil.add_message = _safe_add_message

# MAVLink PARAM_VALUE 的 param_value 字段对 INT32 是位_cast（memcpy），需按类型解码/编码
INT_TYPES = {1, 2, 3, 4, 5, 6, 7, 8}  # MAV_PARAM_TYPE 整数族


def decode_val(raw, ptype):
    if ptype in INT_TYPES:
        return struct.unpack("<i", struct.pack("<f", raw))[0]
    return raw


def encode_val(value, ptype):
    if ptype in INT_TYPES:
        return struct.unpack("<f", struct.pack("<i", int(value)))[0]
    return float(value)

# 结构/安全参数（每次 --apply 都写）；类型以飞控回读为准，此处仅作回读失败时的兜底
# INT32=6 / REAL32=9
PRESET = {
    "SYS_AUTOSTART": (51000, 6),   # Generic Rover Ackermann
    # 本固件（1.18.0-dev 分层参数系统）实测 airframe 的 param set-default 不生效，
    # 以下 airframe 默认值必须显式写成用户值。
    "MAV_TYPE": (10, 6),           # GROUND_ROVER
    "CA_AIRFRAME": (5, 6),         # Rover (Ackermann)
    "EKF2_GBIAS_INIT": (0.01, 9),  # airframe 默认（编译默认 0.1）
    "EKF2_ANGERR_INIT": (0.01, 9), # airframe 默认（编译默认 0.1）
    "RA_WHEEL_BASE": (0.257, 9),   # 轴距 m（现车 257mm）
    "RA_MAX_STR_ANG": (0.4363, 9), # 最大转向角 rad（25°）
    "RC_MAP_ROLL": (1, 6),         # 转向 → SBUS ch1
    "RC_MAP_THROTTLE": (3, 6),     # 油门 → SBUS ch3
    "RC_MAP_PITCH": (0, 6),
    "RC_MAP_YAW": (0, 6),
    "COM_RC_IN_MODE": (0, 6),      # 0=RC only（C3 SBUS 输入；SITL 实测 override 也工作）
    "RC_CHAN_CNT": (4, 6),         # 必须>0：否则视为 RC 未校准，manual_control 无效
    "COM_DISARM_LAND": (-1, 9),    # 禁用落地自动上锁（rover 静止易误判）
    "NAV_ACC_RAD": (0.5, 9),       # 航点接受半径 m
    "NAV_RCL_ACT": (2, 6),         # 手动控制丢失 → Return（默认即 2，显式确保）
    "EKF2_MAG_TYPE": (1, 6),       # 融合罗盘（airframe 已默认，显式确保）
    "CA_R_REV": (1, 6),            # 电机可逆（倒车）
    "GPS_1_CONFIG": (201, 6),      # GPS 在 UART4=/dev/ttyS2（本板默认 201）
}
# 说明：airframe 51000 的 set-default 在本固件不生效（实测），故 MAV_TYPE/CA_AIRFRAME/
# EKF2_GBIAS_INIT/EKF2_ANGERR_INIT 已在 PRESET 显式写入。
# RC1-4 校准默认即 1000/1500/2000（PX4 参数默认值），无需写；如需精调可在 QGC Radio 页校准。

# 整定初值：取 SITL 10045 airframe 已验证的一组，仅当飞控当前值无效(<=0)时播种。
# 实车整定后（值>0）重跑本脚本不会覆盖。
TUNING = {
    "RO_MAX_THR_SPEED": 2.0,   # 满油门对应速度 m/s（实车标定：全速跑一段用 GPS 速度修正）
    "RO_SPEED_LIM": 1.5,       # 自动模式速度上限 m/s（首版保守，逐步上调）
    "RO_YAW_RATE_LIM": 180,    # 偏航角速度上限 deg/s
    "RA_STR_RATE_LIM": 360,    # 转向 slew 上限 deg/s
    "RA_ACC_RAD_MAX": 3,       # 转弯减速用的最大加速度半径 m
    "RO_ACCEL_LIM": 3,         # m/s²
    "RO_DECEL_LIM": 3,
    "RO_JERK_LIM": 10,         # m/s³；-1 时接近航点不减速
    "RO_YAW_ACCEL_LIM": 400,   # deg/s²
    "RO_YAW_DECEL_LIM": 800,
    "RO_YAW_RATE_P": 0.25,
    "RO_YAW_RATE_I": 0.01,
    "RO_YAW_P": 5,
    "RO_SPEED_P": 0.001,
    "RO_SPEED_I": 0.001,
    "RO_SPEED_RED": 1,         # 航向误差减速系数；-1 禁用
}


def connect(port):
    m = mavutil.mavlink_connection(port, baud=115200, robust_parsing=True)
    hb = m.wait_heartbeat(timeout=10)
    if hb is None:
        raise SystemExit("[err] 10s 内未收到 HEARTBEAT（检查端口/供电）")
    # pymavlink 的 wait_heartbeat 不自动设置目标，必须显式取源 sysid/comp
    m.target_system = hb.get_srcSystem()
    m.target_component = hb.get_srcComponent()
    print(f"[ok] heartbeat sys={m.target_system} comp={m.target_component}")
    return m


def read_param(m, name, tries=2):
    # PX4 串口 MAVLink 开头几条消息可能被 autostart 检测吞掉，首个参数请求需重试
    for _ in range(tries):
        m.mav.param_request_read_send(m.target_system, m.target_component,
                                      name.encode(), -1)
        t0 = time.time()
        while time.time() - t0 < 3:
            msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
            if msg and msg.param_id.rstrip("\x00") == name:
                return msg.param_value, msg.param_type
    return None, None


def set_param(m, name, value, ptype):
    m.mav.param_set_send(m.target_system, m.target_component,
                         name.encode(), encode_val(value, ptype), ptype)
    t0 = time.time()
    while time.time() - t0 < 3:
        msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
        if msg and msg.param_id.rstrip("\x00") == name:
            return decode_val(msg.param_value, msg.param_type)
    return None


def apply_one(m, name, want, fallback_type, apply):
    cur, curtyp = read_param(m, name)
    use_type = curtyp if curtyp is not None else fallback_type
    curdisp = decode_val(cur, curtyp) if cur is not None else None
    print(f"{name:18s} cur={curdisp} want={want} type={use_type}")
    if apply:
        got = set_param(m, name, want, use_type)
        ok = got is not None and abs(got - want) < 1e-4
        print(f"  -> set {got} {'OK' if ok else 'CHECK'}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--apply", action="store_true", help="实际写入（默认 dry-run）")
    ap.add_argument("--reboot", action="store_true", help="设完重启飞控使 airframe 生效")
    args = ap.parse_args()

    m = connect(args.port)

    print("== 结构/安全参数 ==")
    for name, (want, typ) in PRESET.items():
        apply_one(m, name, want, typ, args.apply)

    print("== 整定初值（仅当前值无效时播种）==")
    for name, want in TUNING.items():
        cur, curtyp = read_param(m, name)
        curdisp = decode_val(cur, curtyp) if cur is not None else None
        if curdisp is not None and curdisp > 0:
            print(f"{name:18s} cur={curdisp} keep（已整定）")
            continue
        print(f"{name:18s} cur={curdisp} seed={want}")
        if args.apply:
            use_type = curtyp if curtyp is not None else 9
            got = set_param(m, name, want, use_type)
            ok = got is not None and abs(got - want) < 1e-4
            print(f"  -> set {got} {'OK' if ok else 'CHECK'}")

    if args.apply and args.reboot:
        print("[..] rebooting PX4 (airframe 生效)")
        m.mav.command_long_send(m.target_system, m.target_component,
                                mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
                                0, 1, 0, 0, 0, 0, 0, 0)
    if not args.apply:
        print("\n[dry-run] 加 --apply 写入；airframe 切换需 --reboot 重启生效。")
        print("输出通道在 QGC Actuators 页整定（ESC=Motor1 转向=Servo1, 50Hz）；"
              "RC 可在 QGC Radio 页精确校准；GPS 内置罗盘已校准。")


if __name__ == "__main__":
    sys.exit(main())