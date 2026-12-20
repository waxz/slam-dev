"""Export a SLAM run's map for a localisation program: a point-cloud map and / or an occupancy grid map, in a chosen
frame.

    python3 map_export.py <scans_odom_imu_bt.bin> <trajectory.tum> <out_dir>
        [--type points|grid|both] [--voxel 0.05] [--grid-res 0.05] [--align-axes] [--origin X Y YAW_DEG]
        [--origin-corner] [--max-range 25] [--every 1] [--zip]

Map types
  points  the scans' hits placed along the trajectory, voxel-filtered (--voxel: one point per voxel, the centroid);
          map.pcd (binary PCD, x y z float32, z = 0: NDT / ICP localisers) and map.ply
  grid    an occupancy grid by ray casting (--grid-res): every beam that hit something marks the cells it passed as
          free and its end cell as a hit; a cell is occupied when hits / (hits + passes) >= 0.65, free when <= 0.25,
          unknown otherwise. map.pgm + map.yaml in the ROS map_server format (AMCL, Nav2): trinary, 0 occupied,
          254 free, 205 unknown; origin = the pose of the lower-left pixel

Map frame (the exported frame E)
  The SLAM frame S starts at the first scan. --origin X Y YAW_DEG places E's origin at that pose of S; --align-axes adds
  the rotation that turns the dominant wall direction onto the x axis (estimated from the hits: the orientation of
  short wall segments, folded modulo 90 deg); --origin-corner then moves E's origin to the map's lower-left corner.
  A point maps as p_E = R(-yaw) (p_S - origin). export.json has the transform (x, y, yaw and the 3x3 matrix of
  S -> E), and trajectory.tum the trajectory in E.

Also writes preview.png (the grid with the trajectory) and, with --zip, map_export.zip of everything.
"""

from __future__ import annotations

import argparse
import json
import math
import time
import zipfile
from pathlib import Path

import numpy as np


def read_bin(p):
    with open(p, "rb") as f:
        n, nb = np.fromfile(f, "<i4", 2)
        np.fromfile(f, "<f8", 1)
        t = np.fromfile(f, "<f8", n)
        ang = np.fromfile(f, "<f8", nb)
        np.fromfile(f, "<f8", nb)
        scans = np.fromfile(f, "<f4", n * nb).reshape(n, nb)
    return t, ang, scans


def load_tum(p):
    a = np.loadtxt(p, ndmin=2)
    a = a[np.argsort(a[:, 0])]
    return a[:, 0], np.c_[a[:, 1], a[:, 2], np.unwrap(2 * np.arctan2(a[:, 6], a[:, 7]))]


def nearest(te, tq):
    k = np.clip(np.searchsorted(te, tq), 1, len(te) - 1)
    return np.where(np.abs(te[k - 1] - tq) <= np.abs(te[k] - tq), k - 1, k)


def scan_poses(t, te, E, every):
    """(scan indices, their poses): scans with a trajectory pose within 1 ms."""
    idx = np.arange(0, len(t), every)
    k = nearest(te, t[idx])
    ok = np.abs(te[k] - t[idx]) < 1e-3
    return idx[ok], E[k[ok]]


def dominant_direction(t, ang, scans, idx, P, max_range):
    """The dominant wall direction (rad, in (-45, 45] deg): short segments between neighbouring beam hits, their
    orientation folded modulo 90 deg (4 theta) and averaged, weighted by length."""
    s4 = c4 = 0.0
    for i, (x, y, th) in zip(idx[:: max(1, len(idx) // 2000)], P[:: max(1, len(idx) // 2000)]):
        r = scans[i].astype(float)
        ok = np.isfinite(r) & (r > 0.05) & (r < max_range)
        X = np.c_[x + r * np.cos(th + ang), y + r * np.sin(th + ang)]
        d = np.diff(X, axis=0)
        L = np.hypot(d[:, 0], d[:, 1])
        m = ok[1:] & ok[:-1] & (L > 0.01) & (L < 0.2)
        phi = np.arctan2(d[m, 1], d[m, 0])
        s4 += float((L[m] * np.sin(4 * phi)).sum())
        c4 += float((L[m] * np.cos(4 * phi)).sum())
    return math.atan2(s4, c4) / 4


def hits_and_rays(ang, scans, idx, P, max_range):
    """Per scan: the sensor position and the hit points (S frame), for the hits that are walls."""
    for i, (x, y, th) in zip(idx, P):
        r = scans[i].astype(float)
        ok = np.isfinite(r) & (r > 0.05) & (r < max_range)
        a = th + ang[ok]
        yield (x, y), np.c_[x + r[ok] * np.cos(a), y + r[ok] * np.sin(a)]


def to_frame(X, T):
    """p_E = R(-yaw) (p_S - (x, y)); T = (x, y, yaw) of E in S."""
    c, s = math.cos(T[2]), math.sin(T[2])
    d = X - np.asarray(T[:2])
    return np.c_[c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]]


def voxel_filter(X, res):
    """One point per voxel: the centroid of the points in it."""
    key = np.floor(X / res).astype(np.int64)
    _, inv, cnt = np.unique(key, axis=0, return_inverse=True, return_counts=True)
    inv = inv.ravel()
    out = np.zeros((len(cnt), 2))
    np.add.at(out, inv, X)
    return out / cnt[:, None]


def write_pcd(path, X):
    pts = np.c_[X, np.zeros(len(X))].astype("<f4")
    head = ("# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
            f"WIDTH {len(pts)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(pts)}\nDATA binary\n")
    with open(path, "wb") as f:
        f.write(head.encode())
        f.write(pts.tobytes())


def write_ply(path, X):
    pts = np.c_[X, np.zeros(len(X))].astype("<f4")
    head = f"ply\nformat binary_little_endian 1.0\nelement vertex {len(pts)}\nproperty float x\nproperty float y\nproperty float z\nend_header\n"
    with open(path, "wb") as f:
        f.write(head.encode())
        f.write(pts.tobytes())


def occupancy(rays, lo, hi, res):
    """Ray-cast counts on the grid [lo, hi) at res: (hits, passes), row 0 at the bottom (y = lo[1])."""
    nx, ny = int(math.ceil((hi[0] - lo[0]) / res)), int(math.ceil((hi[1] - lo[1]) / res))
    hit = np.zeros(nx * ny, np.int32)
    pas = np.zeros(nx * ny, np.int32)
    for (x, y), H in rays:
        if not len(H):
            continue
        d = H - (x, y)
        L = np.hypot(d[:, 0], d[:, 1])
        n = np.maximum(1, (L / res).astype(int))
        bi = np.repeat(np.arange(len(H)), n)
        f = (np.arange(n.sum()) - np.repeat(np.cumsum(n) - n, n)) / np.repeat(n, n)  # along each ray, short of its end
        px, py = x + f * d[bi, 0], y + f * d[bi, 1]
        u, v = ((px - lo[0]) / res).astype(int), ((py - lo[1]) / res).astype(int)
        m = (u >= 0) & (u < nx) & (v >= 0) & (v < ny)
        pas += np.bincount(v[m] * nx + u[m], minlength=nx * ny).astype(np.int32)
        u, v = ((H[:, 0] - lo[0]) / res).astype(int), ((H[:, 1] - lo[1]) / res).astype(int)
        m = (u >= 0) & (u < nx) & (v >= 0) & (v < ny)
        hit += np.bincount(v[m] * nx + u[m], minlength=nx * ny).astype(np.int32)
    return hit.reshape(ny, nx), pas.reshape(ny, nx)


def write_grid(out, hit, pas, lo, res, occ_th=0.65, free_th=0.25):
    """map.pgm (trinary: 0 occupied, 254 free, 205 unknown; row 0 at the top) and map.yaml (map_server)."""
    tot = hit + pas
    p = np.where(tot > 0, hit / np.maximum(tot, 1), -1.0)
    img = np.full(hit.shape, 205, np.uint8)
    img[(p >= 0) & (p <= free_th)] = 254
    img[p >= occ_th] = 0
    img = img[::-1]
    h, w = img.shape
    with open(out / "map.pgm", "wb") as f:
        f.write(f"P5\n# slam-dev map_export\n{w} {h}\n255\n".encode())
        f.write(img.tobytes())
    (out / "map.yaml").write_text(
        f"image: map.pgm\nmode: trinary\nresolution: {res:.6g}\norigin: [{lo[0]:.6f}, {lo[1]:.6f}, 0.0]\nnegate: 0\n"
        f"occupied_thresh: {occ_th}\nfree_thresh: {free_th}\n")
    return img, {"width": int(w), "height": int(h), "occupied": int((img == 0).sum()), "free": int((img == 254).sum()),
                 "unknown": int((img == 205).sum())}


def preview(out, img, lo, res, traj_E, points=None):
    from PIL import Image, ImageDraw

    h, w = img.shape
    rgb = np.full((h, w, 3), 255, np.uint8)
    rgb[img == 254] = (207, 226, 247)
    rgb[img == 0] = (40, 40, 46)
    im = Image.fromarray(rgb)
    scale = min(1.0, 2000 / max(w, h))
    if scale < 1:
        im = im.resize((max(1, int(w * scale)), max(1, int(h * scale))), Image.NEAREST)
    d = ImageDraw.Draw(im)
    if len(traj_E) > 1:
        uv = [((x - lo[0]) / res * scale, (h - (y - lo[1]) / res) * scale) for x, y in traj_E[:: max(1, len(traj_E) // 4000)]]
        d.line(uv, fill=(244, 114, 48), width=2)
    o = ((0 - lo[0]) / res * scale, (h - (0 - lo[1]) / res) * scale)  # E's origin and axes
    d.line([o, (o[0] + 40, o[1])], fill=(220, 38, 38), width=3)
    d.line([o, (o[0], o[1] - 40)], fill=(22, 163, 74), width=3)
    im.save(out / "preview.png")


def export(scans_bin, traj, out, kind="both", voxel=0.05, grid_res=0.05, align=False, origin=(0.0, 0.0, 0.0),
           corner=False, max_range=25.0, every=1, make_zip=False, log=print):
    t0 = time.time()
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    t, ang, scans = read_bin(scans_bin)
    te, E = load_tum(traj)
    idx, P = scan_poses(t, te, E, every)
    if not len(idx):
        raise ValueError("no scan has a trajectory pose (stamps do not match)")
    yaw = math.radians(origin[2])
    alpha = dominant_direction(t, ang, scans, idx, P, max_range) if align else 0.0
    T = [origin[0], origin[1], yaw + alpha]
    # all hits in E (for the extent, the point cloud) and the rays
    hitsE = np.vstack([to_frame(H, T) for _, H in hits_and_rays(ang, scans, idx, P, max_range) if len(H)])
    if corner:  # E's origin at the map's lower-left corner (robust: 0.1 percentile)
        lo_c = np.percentile(hitsE, 0.1, axis=0)
        c, s = math.cos(T[2]), math.sin(T[2])
        T = [T[0] + c * lo_c[0] - s * lo_c[1], T[1] + s * lo_c[0] + c * lo_c[1], T[2]]
        hitsE = hitsE - lo_c
    trajE = to_frame(E[:, :2], T)
    thE = np.angle(np.exp(1j * (E[:, 2] - T[2])))
    info = {"input": {"scans": str(scans_bin), "trajectory": str(traj), "scans_used": int(len(idx)), "every": every,
                      "max_range_m": max_range},
            "frame": {"origin_in_slam": {"x": T[0], "y": T[1], "yaw_deg": math.degrees(T[2])},
                      "align_axes": bool(align), "dominant_direction_deg": math.degrees(alpha), "origin_corner": bool(corner),
                      "slam_to_map": [[math.cos(T[2]), math.sin(T[2]), -(math.cos(T[2]) * T[0] + math.sin(T[2]) * T[1])],
                                      [-math.sin(T[2]), math.cos(T[2]), math.sin(T[2]) * T[0] - math.cos(T[2]) * T[1]],
                                      [0.0, 0.0, 1.0]],
                      "note": "p_map = R(-yaw) (p_slam - (x, y)); slam_to_map is that transform as a 3x3 matrix"},
            "type": kind}
    with open(out / "trajectory.tum", "w") as f:  # the trajectory in E (TUM: t x y z qx qy qz qw)
        for ti, (x, y), th in zip(te, trajE, thE):
            f.write(f"{ti:.6f} {x:.6f} {y:.6f} 0 0 0 {math.sin(th / 2):.9f} {math.cos(th / 2):.9f}\n")
    if kind in ("points", "both"):
        V = voxel_filter(hitsE, voxel)
        write_pcd(out / "map.pcd", V)
        write_ply(out / "map.ply", V)
        info["points"] = {"voxel_m": voxel, "raw_hits": int(len(hitsE)), "points": int(len(V)),
                          "files": ["map.pcd", "map.ply"]}
        log(f"points: {len(hitsE):,} hits -> {len(V):,} points ({voxel} m voxels)")
    lo = np.floor((np.percentile(hitsE, 0.05, axis=0) - 1.0) / grid_res) * grid_res
    hi = np.percentile(hitsE, 99.95, axis=0) + 1.0
    rays = ((tuple(to_frame(np.array([s]), T)[0]), to_frame(H, T)) for s, H in hits_and_rays(ang, scans, idx, P, max_range))
    hit, pas = occupancy(rays, lo, hi, grid_res)
    img, gst = write_grid(out, hit, pas, lo, grid_res) if kind in ("grid", "both") else (None, None)
    if gst:
        info["grid"] = {"resolution_m": grid_res, "origin": [float(lo[0]), float(lo[1]), 0.0], **gst,
                        "files": ["map.pgm", "map.yaml"]}
        log(f"grid: {gst['width']}x{gst['height']} cells at {grid_res} m ({gst['occupied']:,} occupied, {gst['free']:,} free)")
    if img is None:  # a preview from the counts even for points only
        tot = hit + pas
        p = np.where(tot > 0, hit / np.maximum(tot, 1), -1.0)
        img = np.full(hit.shape, 205, np.uint8)
        img[(p >= 0) & (p <= 0.25)] = 254
        img[p >= 0.65] = 0
        img = img[::-1]
    preview(out, img, lo, grid_res, trajE)
    info["elapsed_s"] = round(time.time() - t0, 2)
    (out / "export.json").write_text(json.dumps(info, indent=1))
    if make_zip:
        with zipfile.ZipFile(out / "map_export.zip", "w", zipfile.ZIP_DEFLATED) as z:
            for f in sorted(out.iterdir()):
                if f.name != "map_export.zip":
                    z.write(f, f.name)
    log(f"exported to {out} in {info['elapsed_s']} s")
    return info


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scans")
    ap.add_argument("trajectory")
    ap.add_argument("out")
    ap.add_argument("--type", choices=("points", "grid", "both"), default="both")
    ap.add_argument("--voxel", type=float, default=0.05)
    ap.add_argument("--grid-res", type=float, default=0.05)
    ap.add_argument("--align-axes", action="store_true")
    ap.add_argument("--origin", type=float, nargs=3, default=(0.0, 0.0, 0.0), metavar=("X", "Y", "YAW_DEG"))
    ap.add_argument("--origin-corner", action="store_true")
    ap.add_argument("--max-range", type=float, default=25.0)
    ap.add_argument("--every", type=int, default=1)
    ap.add_argument("--zip", action="store_true")
    a = ap.parse_args()
    export(a.scans, a.trajectory, a.out, a.type, a.voxel, a.grid_res, a.align_axes, tuple(a.origin), a.origin_corner,
           a.max_range, a.every, a.zip)


if __name__ == "__main__":
    main()
