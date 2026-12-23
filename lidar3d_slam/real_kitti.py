"""KITTI odometry (LiDAR only): ground-truth lidar poses, and the scoring of the loops the C++ back end accepted.

    python real_kitti.py gt --seq 06 --out /tmp/kitti06_gt.txt          # lidar poses from the benchmark's camera poses
    python real_kitti.py loops --gt /tmp/kitti06_gt.txt --loops loops.txt   # are the accepted loops real revisits?

Data: the benchmark's velodyne zip is read file by file over HTTP range requests (see the download helper in the
README); the poses and calibration zips are small. KITTI is CC BY-NC-SA 3.0.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
from lidar3d_slam import se3


def lidar_poses(root, seq):
    """Lidar pose of every scan in the first camera's initial frame: P_cam @ Tr (Tr: velodyne -> camera 0)."""
    calib = {}
    for ln in (
        Path(root, "dataset/sequences", seq, "calib.txt").read_text().splitlines()
    ):
        k, v = ln.split(":")
        calib[k] = np.array(v.split(), float)
    Tr = np.vstack([calib["Tr"].reshape(3, 4), [0, 0, 0, 1]])
    P = np.loadtxt(Path(root, "dataset/poses", seq + ".txt")).reshape(-1, 3, 4)
    return [np.vstack([p, [0, 0, 0, 1]]) @ Tr for p in P]


def score_loops(gt, rows, near=5.0):
    """A loop is real when the two sweeps are within ``near`` m in the ground truth; also report its pose error."""
    out = []
    for tag, i, j, T in rows:
        rel = se3.inv(gt[i]) @ gt[j]  # pose of j in i: what the edge measures
        err = se3.inv(rel) @ T
        out.append(
            (
                tag,
                i,
                j,
                float(np.linalg.norm(rel[:3, 3])),
                float(np.linalg.norm(err[:3, 3])),
                float(np.degrees(np.linalg.norm(se3.log_so3(err[:3, :3])))),
            )
        )
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["gt", "drift", "loops"])
    ap.add_argument("--root", default="/tmp/claude-0/s/840028564401/scratchpad/kitti")
    ap.add_argument("--seq", default="06")
    ap.add_argument("--out", default="")
    ap.add_argument("--gt", default="")
    ap.add_argument("--loops", default="")
    ap.add_argument(
        "--scale", type=float, default=1.01, help="odometry translation scale error"
    )
    ap.add_argument(
        "--yaw-bias", type=float, default=0.005, help="odometry yaw bias, deg per sweep"
    )
    ap.add_argument(
        "--stride", type=int, default=1, help="stride the scans were run with"
    )
    a = ap.parse_args()
    if a.cmd == "drift":
        # dead-reckoning odometry from the ground-truth motion with scale error, yaw bias and noise
        import sys

        sys.path.insert(0, str(Path(__file__).parent / "cpp" / "tools"))
        from export_seq import write_poses

        rng = np.random.default_rng(0)
        G = np.loadtxt(a.gt).reshape(-1, 4, 4)
        P = [G[0]]
        for k in range(len(G) - 1):
            D = se3.inv(G[k]) @ G[k + 1]
            w = (
                se3.log_so3(D[:3, :3])
                + rng.normal(0, np.radians(0.03), 3)
                + np.array([0, 0, np.radians(a.yaw_bias)])
            )
            t = D[:3, 3] * a.scale + rng.normal(0, 0.01, 3)
            P.append(P[-1] @ se3.make(se3.exp_so3(w), t))
        write_poses(a.out, P)
        e = np.linalg.norm(P[-1][:3, 3] - G[-1][:3, 3])
        print(
            f"odometry drift: end position error {e:.1f} m over {np.sum(np.linalg.norm(np.diff(G[:, :3, 3], axis=0), axis=1)):.0f} m"
        )
    elif a.cmd == "gt":
        sys_path = Path(__file__).parent / "cpp" / "tools"
        import sys

        sys.path.insert(0, str(sys_path))
        from export_seq import write_poses

        G = lidar_poses(a.root, a.seq)[:: a.stride]
        G = [
            se3.inv(G[0]) @ g for g in G
        ]  # in the first sweep's lidar frame (z up), like every SLAM output here
        write_poses(a.out, G)
        print(f"wrote {len(G)} lidar poses to {a.out}")
    else:
        G = np.loadtxt(a.gt).reshape(-1, 4, 4)
        rows = []
        for ln in Path(a.loops).read_text().splitlines():
            t = ln.split()
            rows.append(
                (t[0], int(t[1]), int(t[2]), np.array(t[3:19], float).reshape(4, 4))
            )
        res = score_loops(G, rows)
        for tag in ("accepted", "dropped"):
            r = [x for x in res if x[0] == tag]
            if not r:
                continue
            good = [x for x in r if x[3] < 5.0]
            print(
                f"{tag}: {len(r)} edges, {len(good)} between sweeps within 5 m in the ground truth, {len(r) - len(good)} false"
            )
            if good:
                print(
                    f"   pose error of the real ones: median {np.median([x[4] for x in good]) * 100:.1f} cm, max {max(x[4] for x in good) * 100:.1f} cm, rotation median {np.median([x[5] for x in good]):.2f} deg"
                )
