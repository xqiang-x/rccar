#!/usr/bin/env python3
"""假安卓手机：WebSocket 客户端，等价于未来高德地图 App 的协议端。

用法:
  phone_sim.py monitor                     实时遥测
  phone_sim.py call '{"cmd":"ping"}'       任意命令
  phone_sim.py params                      读全部参数
  phone_sim.py set NAME VALUE              调参
  phone_sim.py route LAT LON [--size 10]   以高德坐标(GCJ-02)中心上传矩形路线并启动
  phone_sim.py rth | stop                  一键返航 / 停止
  phone_sim.py drive THR STEER [--secs 3]  虚拟摇杆(10Hz 心跳)
"""
import argparse
import base64
import json
import math
import os
import socket
import struct
import sys
import time


class WS:
    def __init__(self, host, port):
        self.sock = socket.create_connection((host, port), timeout=5)
        key = base64.b64encode(os.urandom(16)).decode()
        self.sock.sendall(
            f"GET /ws HTTP/1.1\r\nHost: {host}:{port}\r\n"
            f"Upgrade: websocket\r\nConnection: Upgrade\r\n"
            f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n".encode()
        )
        hdr = b""
        while b"\r\n\r\n" not in hdr:
            hdr += self.sock.recv(1)
        if b"101" not in hdr.split(b"\r\n")[0]:
            raise RuntimeError(f"handshake failed: {hdr!r}")
        self.buf = b""

    def send(self, obj):
        payload = json.dumps(obj).encode()
        mask = os.urandom(4)
        n = len(payload)
        if n < 126:
            head = struct.pack("!BB", 0x81, 0x80 | n)
        elif n < 65536:
            head = struct.pack("!BBH", 0x81, 0x80 | 126, n)
        else:
            head = struct.pack("!BBQ", 0x81, 0x80 | 127, n)
        masked = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
        self.sock.sendall(head + mask + masked)

    def _read(self, n):
        while len(self.buf) < n:
            chunk = self.sock.recv(4096)
            if not chunk:
                raise ConnectionError("closed")
            self.buf += chunk
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def recv(self):
        while True:
            b0, b1 = self._read(2)
            ln = b1 & 0x7F
            if ln == 126:
                ln = struct.unpack("!H", self._read(2))[0]
            elif ln == 127:
                ln = struct.unpack("!Q", self._read(8))[0]
            payload = self._read(ln)
            op = b0 & 0x0F
            if op == 0x9:  # ping -> pong
                mask = os.urandom(4)
                self.sock.sendall(
                    struct.pack("!BB", 0x8A, 0x80 | len(payload))
                    + mask
                    + bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
                )
                continue
            if op == 0x8:
                raise ConnectionError("close frame")
            if op == 0x1:
                return json.loads(payload)

    def call(self, obj, timeout=5):
        self.send(obj)
        self.sock.settimeout(timeout)
        while True:
            r = self.recv()
            if r.get("cmd") == obj.get("cmd") and "ok" in r:
                return r


def wgs_to_gcj(lat, lon):
    a, ee = 6378245.0, 0.00669342162296594323
    def tlat(x, y):
        r = -100 + 2 * x + 3 * y + 0.2 * y * y + 0.1 * x * y + 0.2 * math.sqrt(abs(x))
        r += (20 * math.sin(6 * x * math.pi) + 20 * math.sin(2 * x * math.pi)) * 2 / 3
        r += (20 * math.sin(y * math.pi) + 40 * math.sin(y / 3 * math.pi)) * 2 / 3
        r += (160 * math.sin(y / 12 * math.pi) + 320 * math.sin(y * math.pi / 30)) * 2 / 3
        return r
    def tlon(x, y):
        r = 300 + x + 2 * y + 0.1 * x * x + 0.1 * x * y + 0.1 * math.sqrt(abs(x))
        r += (20 * math.sin(6 * x * math.pi) + 20 * math.sin(2 * x * math.pi)) * 2 / 3
        r += (20 * math.sin(x * math.pi) + 40 * math.sin(x / 3 * math.pi)) * 2 / 3
        r += (150 * math.sin(x / 12 * math.pi) + 300 * math.sin(x / 30 * math.pi)) * 2 / 3
        return r
    dlat, dlon = tlat(lon - 105, lat - 35), tlon(lon - 105, lat - 35)
    rad = lat / 180 * math.pi
    magic = 1 - ee * math.sin(rad) ** 2
    sq = math.sqrt(magic)
    dlat = (dlat * 180) / ((a * (1 - ee)) / (magic * sq) * math.pi)
    dlon = (dlon * 180) / (a / sq * math.cos(rad) * math.pi)
    return lat + dlat, lon + dlon


def rect_gcj(lat, lon, size):
    # 输入中心为 WGS-84（与遥测一致），转 GCJ-02 后构造矩形（模拟高德选点）
    lat, lon = wgs_to_gcj(lat, lon)
    dlat = size / 111320.0
    dlon = size / (111320.0 * math.cos(math.radians(lat)))
    half = 0.5
    corners = [(0, 0), (1, 0), (1, 1), (0, 1), (0, 0)]
    return [{"lat": lat + dy * dlat, "lon": lon + dx * dlon} for dx, dy in corners]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("action", choices=["monitor", "call", "params", "set", "route", "rth", "stop", "drive"])
    ap.add_argument("args", nargs="*")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--size", type=float, default=10.0)
    ap.add_argument("--secs", type=float, default=3.0)
    a = ap.parse_args()
    ws = WS(a.host, a.port)

    if a.action == "monitor":
        while True:
            m = ws.recv()
            if m.get("cmd") == "telemetry":
                d = m["data"]
                print(f"t={d['t_ms']/1000:6.1f} {d['mode']:8s} "
                      f"({d['lat']:.6f},{d['lon']:.6f}) h={d['heading_deg']:6.1f} "
                      f"v={d['speed']:4.2f} esc={d['esc_us']} steer={d['steer_us']} "
                      f"gps={int(d['gps_valid'])}/{d['sats']}")
            else:
                print(json.dumps(m, ensure_ascii=False))
    elif a.action == "call":
        print(json.dumps(ws.call(json.loads(a.args[0])), ensure_ascii=False))
    elif a.action == "params":
        r = ws.call({"cmd": "param.get"})
        for k, v in r["data"]["params"].items():
            print(f"{k:26s} {v}")
    elif a.action == "set":
        print(json.dumps(ws.call({"cmd": "param.set", "data": {"name": a.args[0], "value": float(a.args[1])}})))
    elif a.action == "route":
        lat, lon = float(a.args[0]), float(a.args[1])
        r = ws.call({"cmd": "route.upload", "data": {"coordinate": "gcj02", "points": rect_gcj(lat, lon, a.size)}})
        print("upload:", json.dumps(r))
        print("start:", json.dumps(ws.call({"cmd": "route.start"})))
    elif a.action == "rth":
        print(json.dumps(ws.call({"cmd": "rth.start"})))
    elif a.action == "stop":
        print(json.dumps(ws.call({"cmd": "route.stop"})))
    elif a.action == "drive":
        thr, steer = float(a.args[0]), float(a.args[1])
        t0 = time.time()
        while time.time() - t0 < a.secs:
            ws.send({"cmd": "drive.manual", "data": {"throttle": thr, "steer": steer}})
            time.sleep(0.1)
        print(f"drove {a.secs}s thr={thr} steer={steer}")


if __name__ == "__main__":
    try:
        main()
    except (ConnectionError, socket.timeout) as e:
        print(f"link error: {e}", file=sys.stderr)
        sys.exit(1)