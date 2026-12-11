import sys, time, struct
from pymavlink import mavutil

PORT = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyACM0'
m = mavutil.mavlink_connection(PORT, baud=57600)
print("waiting heartbeat...")
hb = m.wait_heartbeat(timeout=8)
if not hb:
    print("NO HEARTBEAT"); sys.exit(1)
print("HB type=%d autopilot=%d armed=%s custom=0x%08x state=%d" % (
    hb.type, hb.autopilot, bool(hb.base_mode & 128), hb.custom_mode, hb.system_status))
TS, TC = m.target_system, m.target_component

def decode_val(raw, ptype):
    if 1 <= ptype <= 8:
        return struct.unpack('<i', struct.pack('<f', raw))[0]
    return raw

# 1) param read
m.mav.param_request_read_send(TS, TC, b'RA_WHEEL_BASE', -1)
pv = m.recv_match(type='PARAM_VALUE', timeout=4)
if pv:
    print("PARAM RA_WHEEL_BASE = %s (type=%d)" % (decode_val(pv.param_value, pv.param_type), pv.param_type))
else:
    print("PARAM read timeout")

# 2) arm (non-force) -> expect denial + STATUSTEXT reason
texts = []
m.mav.command_long_send(TS, TC, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
ack = None
t0 = time.time()
while time.time() - t0 < 3:
    msg = m.recv_match(blocking=True, timeout=0.5)
    if not msg: continue
    if msg.get_type() == 'COMMAND_ACK' and msg.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
        ack = msg
    elif msg.get_type() == 'STATUSTEXT':
        texts.append((msg.severity, msg.text))
if ack:
    print("ARM ACK result=%d (%s)" % (ack.result, mavutil.mavlink.enums['MAV_RESULT'][ack.result].name))
    if ack.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
        print("!! unexpectedly armed -> disarming")
        m.mav.command_long_send(TS, TC, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 0, 0, 0, 0, 0, 0, 0)
else:
    print("ARM ACK timeout")
for sev, txt in texts[:8]:
    print("  STATUSTEXT[%d] %s" % (sev, txt))

# 3) mission upload handshake (2 waypoints, no start)
wps = [(31.2345, 121.2345), (31.2346, 121.2346)]
m.mav.mission_count_send(TS, TC, len(wps))
uploaded = False
t0 = time.time()
while time.time() - t0 < 6:
    msg = m.recv_match(blocking=True, timeout=0.5)
    if not msg: continue
    t = msg.get_type()
    if t in ('MISSION_REQUEST_INT', 'MISSION_REQUEST'):
        seq = msg.seq
        lat, lon = wps[seq]
        m.mav.mission_item_int_send(TS, TC, seq,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            1 if seq == 0 else 0, 1, 0, 0, 0, 0,
            int(lat*1e7), int(lon*1e7), 0)
    elif t == 'MISSION_ACK':
        print("MISSION ACK type=%d (%s)" % (msg.type, mavutil.mavlink.enums['MAV_MISSION_RESULT'][msg.type].name))
        uploaded = msg.type == mavutil.mavlink.MAV_MISSION_ACCEPTED
        break
print("MISSION upload %s" % ("OK" if uploaded else "FAILED"))
print("DONE")