"""A GIF of a SLAM run from its event log (ct_frontend --events, the live viewer's stream): the map growing as it was
built, with the submaps placed by the poses known at each moment (loop closures visibly correcting it), the clear
area (--free-space), the trajectory, the live scan and the robot.

    python3 events_gif.py <events.jsonl> <out.gif> [--frames 120] [--width 900] [--title "aces"] [--hold 2.5]

Events used: "sm" (a submap's points and clear area in its origin's frame), "poses" (submap origins and the
trajectory), "prog" (the live pose and scan, in the map frame), "loop" (accepted loops are counted).
"""

from __future__ import annotations

import argparse
import json

import numpy as np
from PIL import Image, ImageDraw, ImageFont

BG, FREE, WALL, TRAJ, SCAN, ROBOT, INK = (255, 255, 255), (207, 226, 247), (40, 40, 46), (244, 114, 48), (220, 38, 38), (37, 125, 224), (60, 60, 60)


def read(path):
    """The events in order (lines that do not parse are skipped)."""
    with open(path) as f:
        for line in f:
            try:
                yield json.loads(line)
            except json.JSONDecodeError:
                continue


def place(P, pose):
    x, y, t = pose
    c, s = np.cos(t), np.sin(t)
    return np.c_[x + c * P[:, 0] - s * P[:, 1], y + s * P[:, 0] + c * P[:, 1]]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("events")
    ap.add_argument("out")
    ap.add_argument("--frames", type=int, default=120)
    ap.add_argument("--width", type=int, default=900)
    ap.add_argument("--title", default="")
    ap.add_argument("--hold", type=float, default=2.5, help="seconds the last frame stays")
    ap.add_argument("--ms", type=int, default=90, help="milliseconds per frame")
    a = ap.parse_args()

    # pass 1: how many progress events, and the final map's extent
    n_prog, last_poses, sms = 0, None, {}
    for e in read(a.events):
        k = e.get("e")
        if k == "prog":
            n_prog += 1
        elif k == "poses" and e.get("from", 1) == 0:
            last_poses = e
        elif k == "sm":
            sms[e["id"]] = e
    if not n_prog or not sms:
        raise SystemExit("no progress or submap events")
    ext = []
    s = last_poses["sm"] if last_poses else []
    for i, e in sms.items():
        P = np.asarray(e["pts"], float).reshape(-1, 2) / 100
        pose = tuple(s[3 * i:3 * i + 3]) if 3 * i + 2 < len(s) else tuple(e.get("op", (0, 0, 0)))
        if len(P):
            ext.append(place(P, pose))
    A = np.vstack(ext)
    lo, hi = np.percentile(A, 0.2, axis=0) - 3, np.percentile(A, 99.8, axis=0) + 3
    W = a.width
    scale = (W - 20) / (hi[0] - lo[0])
    H = int((hi[1] - lo[1]) * scale) + 20 + 34
    if H > 1.4 * W:  # a tall map: fit the height instead
        H = int(1.4 * W)
        scale = (H - 54) / (hi[1] - lo[1])
    to_px = lambda X: np.c_[10 + (X[:, 0] - lo[0]) * scale, H - 10 - (X[:, 1] - lo[1]) * scale]
    cell = max(1, int(round(0.2 * scale)))  # a clear-area cell (20 cm) in pixels
    try:
        font = ImageFont.truetype("DejaVuSans.ttf", 15)
    except OSError:
        font = ImageFont.load_default()

    # pass 2: replay, a frame every n_prog / frames progress events
    every = max(1, n_prog // a.frames)
    pts, free, op, poses, traj = {}, {}, {}, [], []
    last, loops, i_prog, t0, frames, ended = None, 0, 0, None, [], False

    def frame():
        img = Image.new("RGB", (W, H), BG)
        px = np.asarray(img).copy()
        for sid in pts:
            pose = poses[sid] if sid < len(poses) else op.get(sid)
            if pose is None:
                continue
            if sid in free and len(free[sid]):
                F = to_px(place(free[sid], pose)).astype(int)
                for dx in range(cell):
                    for dy in range(cell):
                        u, v = F[:, 0] + dx - cell // 2, F[:, 1] + dy - cell // 2
                        ok = (u >= 0) & (u < W) & (v >= 0) & (v < H)
                        px[v[ok], u[ok]] = FREE
        for sid in pts:
            pose = poses[sid] if sid < len(poses) else op.get(sid)
            if pose is None or not len(pts[sid]):
                continue
            Q = to_px(place(pts[sid], pose)).astype(int)
            ok = (Q[:, 0] >= 0) & (Q[:, 0] < W) & (Q[:, 1] >= 0) & (Q[:, 1] < H)
            px[Q[ok, 1], Q[ok, 0]] = WALL
        img = Image.fromarray(px)
        d = ImageDraw.Draw(img)
        if len(traj) > 1:
            d.line([tuple(p) for p in to_px(np.asarray(traj))], fill=TRAJ, width=2)
        if last is not None and not ended:  # after the run (final optimisation) the live pose is stale: not drawn
            if last.get("scan"):
                S = to_px(np.asarray(last["scan"], float).reshape(-1, 2) / 100)
                for u, v in S:
                    d.rectangle([u - 1, v - 1, u + 1, v + 1], fill=SCAN)
            u, v = to_px(np.array([[last["x"], last["y"]]]))[0]
            th = last["th"]
            d.line([(u, v), (u + 14 * np.cos(th), v - 14 * np.sin(th))], fill=ROBOT, width=3)
            d.ellipse([u - 4, v - 4, u + 4, v + 4], fill=ROBOT)
        if last is not None:
            label = f"{a.title}   scan {last['i']}   t {last['t'] - t0:6.0f} s   submaps {len(pts)}   loops {loops}"
            d.text((10, 8), label + ("   (final)" if ended else ""), fill=INK, font=font)
        frames.append(img.convert("P", palette=Image.ADAPTIVE, colors=64))

    for e in read(a.events):
        k = e.get("e")
        if k == "sm":
            pts[e["id"]] = np.asarray(e["pts"], float).reshape(-1, 2) / 100
            if e.get("free"):
                free[e["id"]] = np.asarray(e["free"], float).reshape(-1, 2) / 100
            if "op" in e:
                op[e["id"]] = tuple(e["op"])
        elif k == "poses":
            s = e["sm"]
            poses = [tuple(s[i:i + 3]) for i in range(0, len(s), 3)]
            k0 = e.get("from", 0) // 4
            del traj[k0:]
            t = e["traj"]
            traj += [(t[i], t[i + 1]) for i in range(0, len(t), 2)]
        elif k == "end":
            ended = True
        elif k == "loop" and e.get("k") in ("ok", "big", "degen"):
            loops += 1
        elif k == "prog":
            last = e
            t0 = e["t"] if t0 is None else t0
            i_prog += 1
            if i_prog % every == 0:
                frame()
    frame()
    durations = [a.ms] * (len(frames) - 1) + [int(1000 * a.hold)]
    frames[0].save(a.out, save_all=True, append_images=frames[1:], duration=durations, loop=0, optimize=True)
    print(f"{a.out}: {len(frames)} frames, {W}x{H}")


if __name__ == "__main__":
    main()
