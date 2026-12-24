"""Chapter 31: a stereo visual odometry in 170 lines, on a real handheld fisheye pair. Needs OpenCV (pip install opencv-python-headless).

    python ch31_stereo_vo.py REC.cam --calib camchain-imucam.yaml [--fix RX RY RZ] [--gyro] [--gt GT.csv] [--out poses.txt]

REC.cam: made from a bag by github.com/waxz/orbslam3-dev tools/make_cam.py. --calib: Kalibr's file. --fix: a correction (degrees) of the
rotation between the cameras. Newer College 2021: quads and stairs --fix -0.302 -0.007 0.009, math --fix -0.010 0.0755 0.022.

Per frame: predict, track the corners (Lucas-Kanade, there and back), solve the pose from their 3-D points (RANSAC, then Huber Gauss-Newton).
When few corners are left: a keyframe, new corners in every cell, 3-D points from the stereo pair. No map, no loops, no accelerometer."""
import argparse
import struct
import time

import cv2
import numpy as np
from lie import Exp, inv, pose, umeyama

LK = dict(winSize=(21, 21), maxLevel=4, criteria=(3, 30, 0.01))


class Stereo:
    def __init__(self, path, fix):
        import yaml
        c = [yaml.safe_load(open(path))[k] for k in ("cam0", "cam1")]
        self.K = [np.array([[f, 0, u], [0, g, v], [0, 0, 1]]) for f, g, u, v in (q["intrinsics"] for q in c)]
        self.D = [np.array(q["distortion_coeffs"]) for q in c]
        self.T10, self.T_ci, self.shift = np.array(c[1]["T_cn_cnm1"]), np.array(c[0]["T_cam_imu"]), c[0]["timeshift_cam_imu"]
        self.T10[:3, :3] = Exp(np.radians(fix)) @ self.T10[:3, :3]
        self.f = self.K[0][0, 0]

    def rays(self, p, i):
        return cv2.fisheye.undistortPoints(p.reshape(-1, 1, 2).astype(float), self.K[i], self.D[i]).reshape(-1, 2)

    def pixels(self, X):
        return cv2.fisheye.projectPoints(X.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), self.K[0], self.D[0])[0].reshape(-1, 2).astype(np.float32)

    def points(self, left, right, p):
        """3-D points (camera 0) of the corners p of the left image, and which are good: both reprojections within 1.5 pixels together."""
        q, ok = track(left, right, p)
        a, b = self.rays(p, 0), self.rays(q, 1)
        X = cv2.triangulatePoints(np.eye(3, 4), self.T10[:3], a.T, b.T)
        X = (X[:3] / X[3]).T
        Y = X @ self.T10[:3, :3].T + self.T10[:3, 3]
        e = np.linalg.norm(X[:, :2] / X[:, 2:] - a, axis=1) + np.linalg.norm(Y[:, :2] / Y[:, 2:] - b, axis=1)
        return X, ok & (e * self.f < 1.5) & (X[:, 2] > 0.2) & (X[:, 2] < 60)


def track(A, B, p, guess=None):
    """Lucas-Kanade from A to B and back: a corner that does not return to its place is dropped."""
    q, s, _ = cv2.calcOpticalFlowPyrLK(A, B, p, p.copy() if guess is None else guess.copy(), flags=cv2.OPTFLOW_USE_INITIAL_FLOW, **LK)
    r, s2, _ = cv2.calcOpticalFlowPyrLK(B, A, q, p.copy(), flags=cv2.OPTFLOW_USE_INITIAL_FLOW, **LK)
    h, w = A.shape
    return q, (s.ravel() == 1) & (s2.ravel() == 1) & (np.linalg.norm(p - r, axis=1) < 0.7) & (q > 8).all(1) & (q[:, 0] < w - 8) & (q[:, 1] < h - 8)


def corners(im):
    """At most 5 per cell, so that one tree does not take all."""
    h, w = im.shape[0] // 8, im.shape[1] // 10
    c = [(cv2.goodFeaturesToTrack(im[y * h:(y + 1) * h, x * w:(x + 1) * w], 5, 0.02, 10, blockSize=5), x * w, y * h) for y in range(8) for x in range(10)]
    return np.concatenate([q.reshape(-1, 2) + [x, y] for q, x, y in c if q is not None] or [np.zeros((0, 2))]).astype(np.float32)


def refine(X, n, T, f):
    """Pose T (points -> camera) from points X and their rays n: Huber at 1 pixel. Chapter 15's PnP with a left perturbation."""
    for _ in range(8):
        Y = X @ T[:3, :3].T + T[:3, 3]
        x, y, z = Y[:, 0], Y[:, 1], 1 / Y[:, 2]
        r = np.c_[x * z - n[:, 0], y * z - n[:, 1]] * f
        e = np.linalg.norm(r, axis=1)
        o = 0 * x
        J = f * np.stack([np.stack([z, o, -x * z * z, -x * y * z * z, 1 + x * x * z * z, -y * z], 1),
                          np.stack([o, z, -y * z * z, -1 - y * y * z * z, x * y * z * z, x * z], 1)], 1)
        w = np.minimum(1, 1 / np.maximum(e, 1e-9))
        d = -np.linalg.solve(np.einsum("nki,n,nkj->ij", J, w, J) + 1e-6 * np.eye(6), np.einsum("nki,n,nk->i", J, w, r))
        T = pose(Exp(d[3:]), d[:3]) @ T
    U, _, Vt = np.linalg.svd(T[:3, :3])  # a true rotation again: each frame starts from the last, and rounding errors would grow until they explode
    T[:3, :3] = U @ Vt
    return T, e


def records(path):
    """(stamp, image 0, image 1, gyro samples so far) of a CAM1 file."""
    gyro, im = [], {}
    with open(path, "rb") as f:
        assert f.read(8)[:4] == b"CAM1"
        while len(h := f.read(16)) == 16:
            kind, cam, _, size, t = struct.unpack("<BBHId", h)
            d = f.read(size)
            if kind == 2:
                gyro.append((t, *struct.unpack("<3d", d[:24])))
                continue
            im[cam] = t, d
            if len(im) == 2 and im[0][0] == im[1][0]:
                yield t, *(cv2.imdecode(np.frombuffer(im[k][1], np.uint8), 0) for k in (0, 1)), gyro


def odometry(cam, frames, use_gyro):
    """Per frame: stamp, pose of camera 0 (world: the first one), tracked?, corners in image 0, frames each was followed, and at a new
    keyframe its 3-D points in the world, else None."""
    T_wk, T, step, X, p, prev, g = np.eye(4), np.eye(4), np.eye(4), np.zeros((0, 3)), np.zeros((0, 2), np.float32), None, 0
    age = np.zeros(0)
    for t, L, R, gyro in frames:
        good, new_points = prev is None, None
        dR = np.eye(3)  # turn of the IMU since the last frame; also counted when that frame had no points
        while g + 1 < len(gyro) and gyro[g + 1][0] < t + cam.shift:
            dR = dR @ Exp(np.array(gyro[g][1:]) * (gyro[g + 1][0] - gyro[g][0]))
            g += 1
        if prev is not None and len(X):
            guess = step @ T  # as fast as in the last frame; the rotation from the gyro, if wanted
            if use_gyro:
                C = cam.T_ci[:3, :3] @ dR.T @ cam.T_ci[:3, :3].T
                guess = pose(C @ T[:3, :3], C @ T[:3, 3] + step[:3, 3])
            Y = X @ guess[:3, :3].T + guess[:3, 3]
            Y[:, 2] = np.maximum(Y[:, 2], 0.05)
            q, ok = track(prev, L, p, cam.pixels(Y))
            if ok.sum() >= 8:
                n = cam.rays(q[ok], 0)
                s, _, _, i = cv2.solvePnPRansac(X[ok], n, np.eye(3), None, cv2.Rodrigues(guess[:3, :3])[0], guess[:3, 3].copy(), True, 100, 2 / cam.f, 0.999, flags=cv2.SOLVEPNP_ITERATIVE)
                if s and i is not None and len(i) >= 8:
                    j = np.where(ok)[0][i.ravel()]
                    # only the inliers are taken: with good inliers OpenCV 5.1's own final pose was at times 1e9 m away
                    new, e = refine(X[j], cam.rays(q[j], 0), guess, cam.f)
                    d = new @ inv(T)
                    if np.linalg.norm(d[:3, 3]) < 0.5:  # 15 m/s: nobody walks that fast
                        good, step, T, X, p, age = True, d, new, X[j][e < 2], q[j][e < 2], age[j][e < 2] + 1
            if not good:
                T, X, p, age = guess, X[:0], p[:0], age[:0]
        if prev is None or len(X) < 120:
            T_wk, T = T_wk @ inv(T), np.eye(4)
            p = corners(L)
            X, ok = cam.points(L, R, p) if len(p) else (np.zeros((0, 3)), np.zeros(0, bool))
            X, p, age = X[ok], p[ok], np.zeros(ok.sum())
            new_points = X @ T_wk[:3, :3].T + T_wk[:3, 3]
        prev = L
        yield t, T_wk @ inv(T), good, p, age, new_points


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("rec"), a.add_argument("--calib", required=True), a.add_argument("--fix", type=float, nargs=3, default=(0, 0, 0))
    a.add_argument("--gyro", action="store_true"), a.add_argument("--gt"), a.add_argument("--out")
    a.add_argument("--gt-shift", type=float, default=0.0, help="seconds to add to our stamps (stairs: -0.05)")
    a = a.parse_args()
    cam, t0 = Stereo(a.calib, a.fix), time.time()
    out = [(t, T, ok, X is not None) for t, T, ok, _, _, X in odometry(cam, records(a.rec), a.gyro)]
    print(f"{len(out)} frames, {sum(q[3] for q in out)} keyframes, {sum(not q[2] for q in out)} without a pose, {1e3 * (time.time() - t0) / len(out):.1f} ms per frame")
    t, P = np.array([q[0] for q in out]), np.array([q[1] for q in out])
    if a.out:
        np.savetxt(a.out, np.c_[t, P.reshape(-1, 16)])
    if a.gt:
        G = np.array([[float(x) for x in l.replace(",", " ").split()] for l in open(a.gt) if l.strip() and l[0] != "#"])
        if G.shape[1] == 9:  # seconds, nanoseconds, position, quaternion; else TUM: one stamp
            G = np.c_[G[:, 0] + 1e-9 * G[:, 1], G[:, 2:]]
        tg = G[:, 0]
        T_bi = pose(np.diag([1.0, -1, -1]), (0.038, -0.008, 0.065))  # the rig's base <- the camera's IMU
        X, s = (P @ cam.T_ci @ inv(T_bi))[:, :3, 3], t + cam.shift + a.gt_shift
        m = (s > tg[0]) & (s < tg[-1])
        Y = np.stack([np.interp(s[m], tg, G[:, k]) for k in (1, 2, 3)], 1)
        path = np.linalg.norm(np.diff(Y[::10], axis=0), axis=1).sum()
        for scale in (False, True):
            R, c, k = umeyama(X[m], Y, scale)
            e = np.linalg.norm(k * X[m] @ R.T + c - Y, axis=1)
            print(f"ATE {'with free scale' if scale else 'rigid':16s}{np.sqrt((e**2).mean()):.3f} m ({100 * np.sqrt((e**2).mean()) / path:.2f} % of {path:.0f} m), max {e.max():.2f} m, scale {k:.3f}")


if __name__ == "__main__":
    main()
