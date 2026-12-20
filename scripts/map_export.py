"""Export a SLAM run's map for a localisation program: a point-cloud map and / or an occupancy grid map, in a chosen
frame.

    python3 map_export.py <scans_odom_imu_bt.bin> <trajectory.tum> <out_dir>
        [--type points|grid|both] [--voxel 0.05] [--voxel-min 2] [--grid-res 0.05] [--origin X Y YAW_DEG]
        [--align-axes] [--origin-corner] [--max-range 25] [--every 1] [--zip]

The pipeline, in order:
  1. origin transform: every hit and every sensor position goes into the exported frame E, whose origin is the pose
     --origin X Y YAW_DEG of the SLAM frame S (S starts at the first scan): p_E = R(-yaw) (p_S - (x, y)). The origin
     pose becomes (0, 0, 0). --align-axes first sets the yaw to the dominant wall direction (short wall segments, their
     orientation folded modulo 90 deg), --origin-corner then the position to the map's lower-left corner (suggest()
     gives the same, for an interactive editor)
  2. voxel filter, for both maps: the hits (in E) binned in voxels; a voxel with at least --voxel-min hits is kept (an
     isolated return is noise), at its centroid
  3. point cloud = the kept voxels at --voxel: map.pcd (binary PCD, x y z float32, z = 0: NDT / ICP localisers),
     map.ply
  4. grid at --grid-res: the walls are the kept voxels at the grid's own size (the same filter); the free space comes
     from ray casting (every beam that hit something passes through its cells). A cell is occupied when it holds a
     kept voxel and hits / (hits + passes) >= 0.65, free when it was passed and holds no kept voxel (or the ratio is
     <= 0.25), unknown otherwise. map.pgm + map.yaml in the ROS map_server format (trinary: 0 occupied, 254 free, 205
     unknown; origin = the pose of the lower-left pixel)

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


def grid_image(hit, pas, wall, occ_th=0.65, free_th=0.25):
    """Trinary image (row 0 at the top): 0 occupied (a kept voxel and hits / (hits + passes) >= occ_th), 254 free (passed,
    and no kept voxel or a ratio <= free_th), 205 unknown."""
    tot = hit + pas
    p = np.where(tot > 0, hit / np.maximum(tot, 1), -1.0)
    img = np.full(hit.shape, 205, np.uint8)
    img[(pas > 0) & (~wall | (p <= free_th))] = 254
    img[wall & (p >= occ_th)] = 0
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
    """For an interactive preview: the hits in the SLAM frame binned in voxels of res (centroid and hit count, so a
    viewer can re-bin at a coarser voxel and apply a minimum count), and the trajectory (decimated). If the map would
    hold more than max_points voxels, res grows until it does not."""
    t, ang, scans, te, E, idx, P = _load(scans_bin, traj, every)
    H = np.vstack([h for _, h in hits_and_rays(ang, scans, idx, P, max_range) if len(h)])
    while True:
        V, cnt = voxel_filter(H, res, 1)
        if len(V) <= max_points:
            break
        res *= 1.4
    tr = E[:: max(1, len(E) // 3000), :2]
    return {"res": res, "points": V, "counts": cnt * every, "trajectory": tr, "hits": int(len(H)) * every}


def export(scans_bin, traj, out, kind="both", voxel=0.05, grid_res=0.05, align=False, origin=(0.0, 0.0, 0.0),
           corner=False, max_range=25.0, every=1, make_zip=False, voxel_min=2, log=print):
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
            "type": kind, "voxel_min": int(voxel_min), "pipeline": ["origin transform", "voxel filter", "point cloud", "grid"]}
    with open(out / "trajectory.tum", "w") as f:  # the trajectory in E (TUM: t x y z qx qy qz qw)
        for ti, (x, y), th in zip(te, trajE, thE):
            f.write(f"{ti:.6f} {x:.6f} {y:.6f} 0 0 0 {math.sin(th / 2):.9f} {math.cos(th / 2):.9f}\n")
    # 2.-3. the voxel filter; the point cloud
    if kind in ("points", "both"):
        V, cnt = voxel_filter(hitsE, voxel, voxel_min)
        write_pcd(out / "map.pcd", V)
        write_ply(out / "map.ply", V)
        info["points"] = {"voxel_m": voxel, "voxel_min": int(voxel_min), "raw_hits": int(len(hitsE)), "points": int(len(V)),
                          "files": ["map.pcd", "map.ply"]}
        log(f"points: {len(hitsE):,} hits -> {len(V):,} points ({voxel} m voxels with >= {voxel_min} hits)")
    # 4. the grid: walls = the kept voxels at the grid's size, free space by ray casting
    lo = np.floor((np.percentile(hitsE, 0.05, axis=0) - 1.0) / grid_res) * grid_res
    hi = np.percentile(hitsE, 99.95, axis=0) + 1.0
    hit, pas = occupancy(iter(scansE), lo, hi, grid_res)
    G, _ = voxel_filter(hitsE, grid_res, voxel_min)
    wall = np.zeros(hit.shape, bool)
    u, v = ((G[:, 0] - lo[0]) / grid_res).astype(int), ((G[:, 1] - lo[1]) / grid_res).astype(int)
    ok = (u >= 0) & (u < hit.shape[1]) & (v >= 0) & (v < hit.shape[0])
    wall[v[ok], u[ok]] = True
    img = grid_image(hit, pas, wall)
    if kind in ("grid", "both"):
        gst = write_grid(out, img, lo, grid_res)
        info["grid"] = {"resolution_m": grid_res, "voxel_min": int(voxel_min), "origin": [float(lo[0]), float(lo[1]), 0.0],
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
    ap.add_argument("--zip", action="store_true")
    a = ap.parse_args()
    export(a.scans, a.trajectory, a.out, a.type, a.voxel, a.grid_res, a.align_axes, tuple(a.origin), a.origin_corner,
           a.max_range, a.every, a.zip, a.voxel_min)


if __name__ == "__main__":
    main()
