"""Export a SLAM run's map for a localisation program: a point-cloud map and / or an occupancy grid map, in a chosen
frame.

    python3 map_export.py <scans_odom_imu_bt.bin> <trajectory.tum> <out_dir>
        [--type points|grid|both] [--voxel 0.05] [--voxel-min 2] [--grid-res 0.05] [--origin X Y YAW_DEG]
        [--align-axes] [--origin-corner] [--max-range 25] [--every 1] [--margin 0.3] [--min-miss 3] [--see-ratio 4]
        [--zip]

The pipeline, in order:
  1. origin transform: every hit and every sensor position goes into the exported frame E, whose origin is the pose
     --origin X Y YAW_DEG of the SLAM frame S (S starts at the first scan): p_E = R(-yaw) (p_S - (x, y)). The origin
     pose becomes (0, 0, 0). --align-axes first sets the yaw to the dominant wall direction (short wall segments, their
     orientation folded modulo 90 deg), --origin-corner then the position to the map's lower-left corner (suggest()
     gives the same, for an interactive editor)
  2. free space by ray casting, in E: every beam that hit something passes through the cells before its return; per
     cell the hits and the passes (at the point cloud's voxel size and at the grid's cell size; one pass when they
     are equal)
  3. one static-wall test for both maps (map_clean.cc's rule): a voxel is kept when it holds at least --voxel-min hits
     (an isolated return is noise) and later beams did not clearly see through it: misses >= --min-miss (3) and
     misses > --see-ratio (4) x hits, where a miss is a pass more than --margin (0.3 m) before the beam's own return.
     Dropped: people, moved objects, ghost walls of misplaced scans, spikes. The margin matters: counting every pass
     (a plain hits / (hits + passes) >= 0.65 test) dropped the near half of every wall's noise band, so the walls
     moved away from the robot and localization on the map got 2-3x worse (stata/mapsim, true poses).
     Kept voxels at their centroid
  4. point cloud = the kept voxels at --voxel: map.pcd (binary PCD, x y z float32, z = 0: NDT / ICP localisers),
     map.ply. So the point cloud holds the grid's walls, at the voxel size
  5. grid at --grid-res: occupied = a kept voxel at the grid's size; free = a beam passed and it is not occupied;
     unknown otherwise. map.pgm + map.yaml in the ROS map_server format (trinary: 0 occupied,
     254 free, 205 unknown; origin = the pose of the lower-left pixel)

Also: trajectory.tum (the trajectory in E), export.json (the parameters, the S -> E transform, counts), preview.png
and, with --zip, map_export.zip.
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
        r = np.where(ok, r, 0.0)  # no return: masked below (keeps the differences finite)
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


def voxel_filter(X, res, min_pts=1):
    """The voxels (size res) holding at least min_pts points, each at the centroid of its points; and their counts."""
    key = np.floor(X / res).astype(np.int64)
    _, inv, cnt = np.unique(key, axis=0, return_inverse=True, return_counts=True)
    inv = inv.ravel()
    out = np.zeros((len(cnt), 2))
    np.add.at(out, inv, X)
    out /= cnt[:, None]
    keep = cnt >= min_pts
    return out[keep], cnt[keep]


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


def occupancy(rays, lo, hi, res, margin=None):
    """Ray-cast counts on the grid [lo, hi) at res: (hits, passes), row 0 at the bottom (y = lo[1]); with margin (m) also
    the misses: passes more than margin before the beam's own return (a beam that ends a little further, by range
    noise, does not count as seeing through the wall it hit)."""
    nx, ny = int(math.ceil((hi[0] - lo[0]) / res)), int(math.ceil((hi[1] - lo[1]) / res))
    hit = np.zeros(nx * ny, np.int32)
    pas = np.zeros(nx * ny, np.int32)
    mis = np.zeros(nx * ny, np.int32)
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
        if margin is not None:
            m &= (1 - f) * L[bi] > margin
            mis += np.bincount(v[m] * nx + u[m], minlength=nx * ny).astype(np.int32)
        u, v = ((H[:, 0] - lo[0]) / res).astype(int), ((H[:, 1] - lo[1]) / res).astype(int)
        m = (u >= 0) & (u < nx) & (v >= 0) & (v < ny)
        hit += np.bincount(v[m] * nx + u[m], minlength=nx * ny).astype(np.int32)
    if margin is not None:
        return hit.reshape(ny, nx), pas.reshape(ny, nx), mis.reshape(ny, nx)
    return hit.reshape(ny, nx), pas.reshape(ny, nx)


SEE_THROUGH = {"margin": 0.3, "min_miss": 3, "ratio": 4.0}  # map_clean.cc's rule (margin 8 cells at 5 cm there)


class Evidence:
    """Ray-cast counts on a grid of cell size res whose cells line up with voxel_filter's voxels (the grid's lower-left
    corner is a multiple of res), covering the hits (robust extent + 1 m): hits, passes (any part of a beam before its
    return: the free space) and misses (passes more than `margin` before the return: the see-through evidence)."""

    def __init__(self, scansE, hitsE, res, margin=SEE_THROUGH["margin"]):
        self.res = res
        self.lo = np.floor((np.percentile(hitsE, 0.05, axis=0) - 1.0) / res) * res
        self.hi = np.percentile(hitsE, 99.95, axis=0) + 1.0
        self.hit, self.pas, self.mis = occupancy(iter(scansE), self.lo, self.hi, res, margin)

    def counts(self, X):
        """(hits, misses) of the cells holding X (0 outside the grid)."""
        u = np.floor((X[:, 0] - self.lo[0]) / self.res + 1e-9).astype(int)
        v = np.floor((X[:, 1] - self.lo[1]) / self.res + 1e-9).astype(int)
        ok = (u >= 0) & (u < self.hit.shape[1]) & (v >= 0) & (v < self.hit.shape[0])
        h, m = np.zeros(len(X), np.int64), np.zeros(len(X), np.int64)
        h[ok], m[ok] = self.hit[v[ok], u[ok]], self.mis[v[ok], u[ok]]
        return h, m

    def seen_through(self, X, min_miss=SEE_THROUGH["min_miss"], ratio=SEE_THROUGH["ratio"]):
        h, m = self.counts(X)
        return (m >= min_miss) & (m > ratio * h)


def static_voxels(hitsE, ev, voxel_min, min_miss=SEE_THROUGH["min_miss"], ratio=SEE_THROUGH["ratio"]):
    """The static-wall test (step 3): voxels at ev.res with >= voxel_min hits that later beams did not clearly see
    through (misses >= min_miss and misses > ratio x hits), at their centroids; and the counts."""
    V, cnt = voxel_filter(hitsE, ev.res, voxel_min)
    drop = ev.seen_through(V, min_miss, ratio)
    return V[~drop], {"voxels": int(len(V)), "seen_through": int(drop.sum())}


def grid_image(pas, wall):
    """Trinary image (row 0 at the top): 0 occupied (a static voxel: the same cells as the point cloud's at this
    size), 254 free (a beam passed and it is not occupied), 205 unknown."""
    img = np.full(pas.shape, 205, np.uint8)
    img[pas > 0] = 254
    img[wall] = 0
    return img[::-1]


def write_grid(out, img, lo, res, occ_th=0.65, free_th=0.25):
    """map.pgm and map.yaml (map_server)."""
    h, w = img.shape
    with open(out / "map.pgm", "wb") as f:
        f.write(f"P5\n# slam-dev map_export\n{w} {h}\n255\n".encode())
        f.write(img.tobytes())
    (out / "map.yaml").write_text(
        f"image: map.pgm\nmode: trinary\nresolution: {res:.6g}\norigin: [{lo[0]:.6f}, {lo[1]:.6f}, 0.0]\nnegate: 0\n"
        f"occupied_thresh: {occ_th}\nfree_thresh: {free_th}\n")
    return {"width": int(w), "height": int(h), "occupied": int((img == 0).sum()), "free": int((img == 254).sum()),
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


def _load(scans_bin, traj, every):
    t, ang, scans = read_bin(scans_bin)
    te, E = load_tum(traj)
    idx, P = scan_poses(t, te, E, every)
    if not len(idx):
        raise ValueError("no scan has a trajectory pose (stamps do not match)")
    return t, ang, scans, te, E, idx, P


def suggest(scans_bin, traj, what, origin=(0.0, 0.0, 0.0), max_range=25.0, every=5):
    """An origin pose (x, y, yaw_deg in S) for an editor: what = "align" keeps x, y and turns the yaw onto the dominant
    wall direction; "corner" keeps the yaw and moves the position to the map's lower-left corner in that orientation."""
    t, ang, scans, te, E, idx, P = _load(scans_bin, traj, every)
    x, y, yaw = origin[0], origin[1], math.radians(origin[2])
    if what == "align":
        a = dominant_direction(t, ang, scans, idx, P, max_range)
        # the multiple of 90 deg nearest the current yaw: aligning keeps the map's rough orientation
        yaw = a + round((yaw - a) / (math.pi / 2)) * (math.pi / 2)
    elif what == "corner":
        H = np.vstack([to_frame(h, (x, y, yaw)) for _, h in hits_and_rays(ang, scans, idx, P, max_range) if len(h)])
        lo = np.percentile(H, 0.1, axis=0)
        c, s = math.cos(yaw), math.sin(yaw)
        x, y = x + c * lo[0] - s * lo[1], y + s * lo[0] + c * lo[1]
    else:
        raise ValueError("what: align or corner")
    return {"x": float(x), "y": float(y), "yaw_deg": float(math.degrees(yaw))}


def preview_points(scans_bin, traj, res=0.05, max_range=25.0, every=2, max_points=150_000):
    """For an interactive preview: the hits in the SLAM frame binned in voxels of res (centroid, hit count and the
    free-space hit ratio of the voxel's cell, so a viewer can re-bin at a coarser voxel and apply a minimum count and
    the static-wall test), and the trajectory (decimated). If the map would hold more than max_points voxels, res
    grows until it does not."""
    t, ang, scans, te, E, idx, P = _load(scans_bin, traj, every)
    rays = list(hits_and_rays(ang, scans, idx, P, max_range))
    H = np.vstack([h for _, h in rays if len(h)])
    while True:
        V, cnt = voxel_filter(H, res, 1)
        if len(V) <= max_points:
            break
        res *= 1.4
    seen = Evidence(rays, H, res).seen_through(V)
    tr = E[:: max(1, len(E) // 3000), :2]
    return {"res": res, "points": V, "counts": cnt * every, "seen_through": seen, "trajectory": tr,
            "hits": int(len(H)) * every}


def export(scans_bin, traj, out, kind="both", voxel=0.05, grid_res=0.05, align=False, origin=(0.0, 0.0, 0.0),
           corner=False, max_range=25.0, every=1, make_zip=False, voxel_min=2, log=print, margin=SEE_THROUGH["margin"],
           min_miss=SEE_THROUGH["min_miss"], see_ratio=SEE_THROUGH["ratio"]):
    t0 = time.time()
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    o = {"x": origin[0], "y": origin[1], "yaw_deg": origin[2]}
    if align:
        o = suggest(scans_bin, traj, "align", (o["x"], o["y"], o["yaw_deg"]), max_range)
    if corner:
        o = suggest(scans_bin, traj, "corner", (o["x"], o["y"], o["yaw_deg"]), max_range)
    T = (o["x"], o["y"], math.radians(o["yaw_deg"]))
    t, ang, scans, te, E, idx, P = _load(scans_bin, traj, every)
    # 1. the origin transform: every hit and sensor position into E (the origin pose becomes (0, 0, 0))
    scansE = [(tuple(to_frame(np.array([s]), T)[0]), to_frame(h, T)) for s, h in hits_and_rays(ang, scans, idx, P, max_range)]
    hitsE = np.vstack([h for _, h in scansE if len(h)])
    trajE = to_frame(E[:, :2], T)
    thE = np.angle(np.exp(1j * (E[:, 2] - T[2])))
    c, s = math.cos(T[2]), math.sin(T[2])
    info = {"input": {"scans": str(scans_bin), "trajectory": str(traj), "scans_used": int(len(idx)), "every": every,
                      "max_range_m": max_range, "hits": int(len(hitsE))},
            "frame": {"origin_in_slam": {"x": T[0], "y": T[1], "yaw_deg": math.degrees(T[2])}, "align_axes": bool(align),
                      "origin_corner": bool(corner),
                      "slam_to_map": [[c, s, -(c * T[0] + s * T[1])], [-s, c, s * T[0] - c * T[1]], [0.0, 0.0, 1.0]],
                      "note": "p_map = R(-yaw) (p_slam - (x, y)); slam_to_map is that transform as a 3x3 matrix"},
            "type": kind, "voxel_min": int(voxel_min),
            "see_through": {"margin_m": margin, "min_miss": min_miss, "ratio": see_ratio},
            "pipeline": ["origin transform", "ray casting (free space)", "static walls: >= voxel_min hits, not seen "
                         "through (misses >= min_miss and > ratio x hits)", "point cloud", "grid"]}
    with open(out / "trajectory.tum", "w") as f:  # the trajectory in E (TUM: t x y z qx qy qz qw)
        for ti, (x, y), th in zip(te, trajE, thE):
            f.write(f"{ti:.6f} {x:.6f} {y:.6f} 0 0 0 {math.sin(th / 2):.9f} {math.cos(th / 2):.9f}\n")
    # 2. free space by ray casting (one pass per resolution); 3. the static-wall test, shared by both maps
    evg = Evidence(scansE, hitsE, grid_res, margin)
    evp = evg if abs(voxel - grid_res) < 1e-9 else (Evidence(scansE, hitsE, voxel, margin) if kind in ("points", "both") else None)
    # 4. the point cloud
    if kind in ("points", "both"):
        V, st = static_voxels(hitsE, evp, voxel_min, min_miss, see_ratio)
        write_pcd(out / "map.pcd", V)
        write_ply(out / "map.ply", V)
        info["points"] = {"voxel_m": voxel, "voxel_min": int(voxel_min), "raw_hits": int(len(hitsE)),
                          "points": int(len(V)), "dropped_seen_through": st["seen_through"],
                          "files": ["map.pcd", "map.ply"]}
        log(f"points: {len(hitsE):,} hits -> {st['voxels']:,} voxels with >= {voxel_min} hits -> {len(V):,} static "
            f"({st['seen_through']:,} seen through by later beams dropped)")
    # 5. the grid: occupied = a static voxel at the grid's size; free space from the same ray casting
    lo, hit, pas = evg.lo, evg.hit, evg.pas
    G, gst0 = static_voxels(hitsE, evg, voxel_min, min_miss, see_ratio)
    wall = np.zeros(hit.shape, bool)
    u = np.floor((G[:, 0] - lo[0]) / grid_res + 1e-9).astype(int)
    v = np.floor((G[:, 1] - lo[1]) / grid_res + 1e-9).astype(int)
    ok = (u >= 0) & (u < hit.shape[1]) & (v >= 0) & (v < hit.shape[0])
    wall[v[ok], u[ok]] = True
    img = grid_image(pas, wall)
    if kind in ("grid", "both"):
        gst = write_grid(out, img, lo, grid_res)
        info["grid"] = {"resolution_m": grid_res, "voxel_min": int(voxel_min),
                        "origin": [float(lo[0]), float(lo[1]), 0.0], "dropped_seen_through": gst0["seen_through"],
                        **gst, "files": ["map.pgm", "map.yaml"]}
        log(f"grid: {gst['width']}x{gst['height']} cells at {grid_res} m ({gst['occupied']:,} occupied, {gst['free']:,} free)")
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
    ap.add_argument("--voxel-min", type=int, default=2, help="hits a voxel needs to be kept (both maps)")
    ap.add_argument("--grid-res", type=float, default=0.05)
    ap.add_argument("--align-axes", action="store_true")
    ap.add_argument("--origin", type=float, nargs=3, default=(0.0, 0.0, 0.0), metavar=("X", "Y", "YAW_DEG"))
    ap.add_argument("--origin-corner", action="store_true")
    ap.add_argument("--max-range", type=float, default=25.0)
    ap.add_argument("--every", type=int, default=1)
    ap.add_argument("--margin", type=float, default=SEE_THROUGH["margin"],
                    help="see-through test: a beam's last metres before its return are not evidence (m)")
    ap.add_argument("--min-miss", type=int, default=SEE_THROUGH["min_miss"],
                    help="see-through test: misses a voxel needs to be dropped (a large value keeps every voxel)")
    ap.add_argument("--see-ratio", type=float, default=SEE_THROUGH["ratio"], help="see-through test: misses > ratio x hits")
    ap.add_argument("--zip", action="store_true")
    a = ap.parse_args()
    export(a.scans, a.trajectory, a.out, a.type, a.voxel, a.grid_res, a.align_axes, tuple(a.origin), a.origin_corner,
           a.max_range, a.every, a.zip, a.voxel_min, margin=a.margin, min_miss=a.min_miss, see_ratio=a.see_ratio)


if __name__ == "__main__":
    main()
