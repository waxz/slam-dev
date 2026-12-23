"""Real data: MOLA's Husky fragment (Ouster OS, wheel odometry, ground truth from map registration).

Source: github.com/MOLAorg/mola_test_datasets, datasets/ual/husky_benches (BSD-3 repository; the data keeps its
authors' licence). 60 sweeps at 2 Hz (every 5th scan of a 10 Hz sensor), 17.8k points each with a per-point time,
platform odometry at 18 Hz, ground truth of base_link in a map frame, one pose per sweep. The robot stands still for
about 18 s, then makes a short manoeuvre.

    python real_husky.py --data /path/to/datasets/ual/husky_benches [--odometry wheel] [--deskew motion]
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
from lidar3d_slam import SlamPipeline, evaluate, se3
from lidar3d_slam.frontend.deskew import MotionDeskew
from lidar3d_slam.frontend.matcher import plane_fit
from lidar3d_slam.frontend.preprocess import voxel_centroid, voxel_first
from lidar3d_slam.types import Frame
from rosbags.highlevel import AnyReader
from scipy.spatial import cKDTree

SWEEP = 0.1  # seconds the Ouster takes for one revolution (10 Hz)


def quat_T(t, q):
    x, y, z, w = q
    R = np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )
    return se3.make(R, t)


def load(data_dir):
    d = Path(data_dir)
    scans, odom, ext = [], [], None
    with AnyReader([d / "husky_benches_fragment.mcap"]) as r:
        for c, _, raw in r.messages():
            m = r.deserialize(raw, c.msgtype)
            if c.topic.endswith("tf_static"):
                for tf in m.transforms:
                    if tf.child_frame_id == "os_lidar":
                        tr, q = tf.transform.translation, tf.transform.rotation
                        ext = quat_T([tr.x, tr.y, tr.z], [q.x, q.y, q.z, q.w])
            elif c.topic.endswith("ouster/points"):
                dt = np.dtype(
                    {
                        "names": [f.name for f in m.fields],
                        "formats": ["<f4", "<f4", "<f4", "<f4", "<u4", "<u2"],
                        "offsets": [f.offset for f in m.fields],
                        "itemsize": m.point_step,
                    }
                )
                a = np.frombuffer(bytes(m.data), dtype=dt)
                st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
                scans.append(
                    (
                        st,
                        np.stack([a["x"], a["y"], a["z"]], 1).astype(float),
                        a["t"].astype(float) * 1e-9,
                    )
                )
            elif c.topic.endswith("platform/odom"):
                p, q = m.pose.pose.position, m.pose.pose.orientation
                odom.append(
                    (
                        m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                        quat_T([p.x, p.y, p.z], [q.x, q.y, q.z, q.w]),
                    )
                )
    gt = np.loadtxt(d / "husky_benches_fragment_gt.tum")
    return scans, odom, ext if ext is not None else np.eye(4), gt


def interp_pose(stamps, poses, t):
    k = int(np.clip(np.searchsorted(stamps, t) - 1, 0, len(stamps) - 2))
    s = np.clip((t - stamps[k]) / max(stamps[k + 1] - stamps[k], 1e-9), 0, 1)
    D = se3.inv(poses[k]) @ poses[k + 1]
    return poses[k] @ se3.interp_delta(D, s)


def consistency(frames, poses, rng, half=12):
    """Median point-to-plane residual (cm) of each sweep against a map of its neighbours under ``poses``.

    Needs no ground truth: a trajectory that places the sweeps consistently makes the walls thin."""
    ds, body = MotionDeskew(), []
    for f in frames:
        r = np.linalg.norm(f.points, axis=1)
        p, fr = f.points[(r > 1) & (r < 25)], f.frac[(r > 1) & (r < 25)]
        k = voxel_first(p, 0.3)
        body.append(ds(p[k], fr[k], f.odom if f.odom is not None else np.eye(4)))
    out = []
    for i in rng:
        W = np.vstack(
            [
                se3.transform(poses[j], body[j])
                for j in range(len(poses))
                if 1 <= abs(j - i) <= half
            ]
        )
        M = voxel_centroid(W, 0.2)
        q = se3.transform(poses[i], body[i])
        d, idx = cKDTree(M).query(q, k=8, distance_upper_bound=1.0)
        ok = np.isfinite(d[:, -1])
        c, n, w = plane_fit(M[idx[ok]])
        pl = w[:, 0] < 0.1 * w[:, 1]
        out.append(np.median(np.abs(np.einsum("mi,mi->m", n[pl], q[ok][pl] - c[pl]))))
    return 100 * float(np.mean(out))


def build(data_dir):
    scans, odom, ext, gt = load(data_dir)
    os_, op = np.array([o[0] for o in odom]), [o[1] for o in odom]
    frames = []
    for i, (st, pts, tt) in enumerate(scans):
        nxt = scans[i + 1][0] if i + 1 < len(scans) else None
        interval = (nxt - st) if nxt else None
        odo = None
        if nxt:
            B0, B1 = interp_pose(os_, op, st), interp_pose(os_, op, nxt)
            odo = (
                se3.inv(ext) @ se3.inv(B0) @ B1 @ ext
            )  # lidar motion over the whole interval
        # the pipeline deskews with a fraction of the interval motion: scale the point times accordingly
        frac = tt / (interval if interval else SWEEP)
        frames.append(Frame(i, st, pts, frac, odo, None))
    gts = np.array(
        [quat_T(g[1:4], g[4:8]) @ ext for g in gt]
    )  # lidar poses in the map frame
    return frames, list(gts)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--data",
        default="/home/user/molaorg/mola_test_datasets/datasets/ual/husky_benches",
    )
    ap.add_argument(
        "--export",
        default="",
        help="write PREFIX.l3s and PREFIX_gt.txt for the C++ slam3d and stop",
    )
    a = ap.parse_args()
    frames, gt = build(a.data)
    if a.export:
        import sys

        sys.path.insert(0, str(Path(__file__).parent / "cpp" / "tools"))
        from export_seq import write_poses, write_sequence

        write_sequence(a.export + ".l3s", frames)
        write_poses(a.export + "_gt.txt", gt)
        raise SystemExit(0)
    moved = np.linalg.norm(gt[-1][:3, 3] - gt[0][:3, 3])
    print(
        f"{len(frames)} sweeps, {np.mean([len(f.points) for f in frames]):.0f} points each, ground truth moves {moved:.2f} m"
    )
    rows = []
    for name, mods in {
        "wheel + deskew": {},
        "wheel, no deskew": {"deskewer": "none"},
        "no odometry (const. velocity)": {"odometry": "constvel"},
        "no odometry, no deskew": {"odometry": "constvel", "deskewer": "none"},
    }.items():
        pipe = SlamPipeline(mods, backend=None)
        for f in frames:
            pipe.process(f)
        f1, r1 = evaluate.ate(pipe.res.poses, gt)
        rt, rr = evaluate.rpe(pipe.res.poses, gt, step=1)
        rows.append(
            (
                name,
                f1,
                r1,
                rt,
                rr,
                np.mean([i["ms"] for i in pipe.res.info]),
                pipe.rejected,
            )
        )
    # the odometry alone, for reference
    P = [gt[0]]
    for f in frames[:-1]:
        P.append(P[-1] @ f.odom)
    f1, r1 = evaluate.ate(P, gt)
    rt, rr = evaluate.rpe(P, gt, step=1)
    rows.append(("wheel odometry alone", f1, r1, rt, rr, 0.0, 0))
    traj = {"wheel + deskew": None}
    pipe = SlamPipeline({}, backend=None)
    for f in frames:
        pipe.process(f)
    traj = {
        "ground truth": gt,
        "wheel odometry alone": P,
        "SLAM, wheel + ICP": pipe.res.poses,
    }
    print(
        f"{'config':32s} {'ATE first':>10s} {'rigid':>8s} {'RPE 0.5s':>10s} {'rot':>7s} {'ms':>6s} rejected"
    )
    for n, f1, r1, rt, rr, ms, rej in rows:
        print(
            f"{n:32s} {f1 * 100:8.1f}cm {r1 * 100:6.1f}cm {rt * 100:8.2f}cm {rr:6.2f}° {ms:6.0f} {rej}"
        )
    print(
        "\nself-consistency of the moving part (sweeps 30-59), median plane residual against the neighbouring sweeps:"
    )
    for n, T in traj.items():
        print(f"  {n:22s} {consistency(frames, T, range(30, 60)):.2f} cm")
