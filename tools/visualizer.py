#!/usr/bin/env python3
"""轨迹可视化：对比目标路径与实际轨迹。

用法: python3 tools/visualizer.py sim_out/traj.csv sim_out/route.csv [-o out.png]
"""
import argparse
import csv
import math

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


def load_traj(path):
    rows = []
    with open(path) as f:
        for r in csv.DictReader(f):
            rows.append(
                (
                    float(r["t_ms"]) / 1000,
                    float(r["x"]),
                    float(r["y"]),
                    float(r["heading_deg"]),
                    float(r["speed"]),
                    r["mode"],
                )
            )
    return rows


def load_route(path):
    with open(path) as f:
        return [(float(r["x"]), float(r["y"])) for r in csv.DictReader(f)]


def cross_track(px, py, route):
    best = float("inf")
    for (ax, ay), (bx, by) in zip(route, route[1:]):
        dx, dy = bx - ax, by - ay
        l2 = dx * dx + dy * dy
        t = ((px - ax) * dx + (py - ay) * dy) / l2 if l2 else 0
        t = max(0, min(1, t))
        best = min(best, math.hypot(px - (ax + t * dx), py - (ay + t * dy)))
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("traj")
    ap.add_argument("route")
    ap.add_argument("-o", "--out", default=None)
    args = ap.parse_args()

    traj = load_traj(args.traj)
    route = load_route(args.route)
    errs = [cross_track(x, y, route) for _, x, y, *_ in traj]
    max_err = max(errs)
    worst = traj[errs.index(max_err)]
    print(f"points={len(traj)} max_cross_track={max_err:.2f}m at t={worst[0]:.1f}s "
          f"pos=({worst[1]:.2f},{worst[2]:.2f}) mode={worst[5]}")

    fig, ax = plt.subplots(figsize=(8, 8))
    rx, ry = zip(*route)
    ax.plot(rx, ry, "k--", lw=1.5, label="route", marker="o", ms=4)
    tx, ty = [r[1] for r in traj], [r[2] for r in traj]
    sc = ax.scatter(tx, ty, c=[r[0] for r in traj], cmap="viridis", s=6)
    fig.colorbar(sc, label="time (s)")
    ax.plot(worst[1], worst[2], "rx", ms=12, mew=2, label=f"max err {max_err:.2f}m")
    for i in range(0, len(traj), max(1, len(traj) // 25)):
        _, x, y, h, *_ = traj[i]
        hr = math.radians(h)
        ax.arrow(x, y, 0.4 * math.sin(hr), 0.4 * math.cos(hr),
                 head_width=0.15, fc="gray", ec="gray", alpha=0.6)
    ax.plot(tx[0], ty[0], "g^", ms=10, label="start")
    ax.plot(tx[-1], ty[-1], "rs", ms=8, label="end")
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_xlabel("x east (m)")
    ax.set_ylabel("y north (m)")
    ax.legend()
    ax.set_title(f"max cross-track {max_err:.2f} m")
    out = args.out or args.traj.replace(".csv", ".png")
    fig.savefig(out, dpi=110, bbox_inches="tight")
    print(f"saved {out}")


if __name__ == "__main__":
    main()