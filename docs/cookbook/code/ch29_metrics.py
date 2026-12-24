"""Chapter 29: the scores of the benchmarks, from scratch, and three systems that each win one.

ATE            rms position error after the best rigid alignment                    (TUM RGB-D, EuRoC, Newer College)
RPE, 1 frame   rms error of the motion between neighbouring poses                   (TUM RGB-D)
KITTI          mean error of the motion over 100, 200, ... 800 m of path, per metre  (KITTI odometry)
Score          points per position: 100 for < 1 cm, 0 for > 40 cm, ...               (in the style of the Hilti challenge)
"""
import numpy as np
from lie import Exp6, inv, umeyama

LENGTHS = np.arange(100, 801, 100)


def errors(est, gt):
    R, t = umeyama(est[:, :3, 3], gt[:, :3, 3])[:2]
    return np.linalg.norm(est[:, :3, 3] @ R.T + t - gt[:, :3, 3], axis=1)


def ate(est, gt):
    return np.sqrt(np.mean(errors(est, gt) ** 2))


def rpe(est, gt, step=1):
    e = [np.linalg.norm((inv(inv(gt[i]) @ gt[i + step]) @ inv(est[i]) @ est[i + step])[:3, 3]) for i in range(len(gt) - step)]
    return np.sqrt(np.mean(np.square(e)))


def kitti(est, gt, every=10):
    """Translation error in %, rotation error in deg per 100 m."""
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(gt[:, :3, 3], axis=0), axis=1))]
    t, r = [], []
    for i in range(0, len(gt), every):
        for L in LENGTHS:
            j = np.searchsorted(s, s[i] + L)
            if j >= len(gt):
                break
            E = inv(inv(est[i]) @ est[j]) @ inv(gt[i]) @ gt[j]
            t.append(np.linalg.norm(E[:3, 3]) / L)
            r.append(np.arccos(np.clip((np.trace(E[:3, :3]) - 1) / 2, -1, 1)) / L)
    return 100 * np.mean(t), 100 * np.degrees(np.mean(r))


def points(est, gt, table=((.01, 100), (.03, 60), (.06, 30), (.10, 15), (.40, 5))):
    """Mean of the points per position. The table is an example, not an official one."""
    e = errors(est, gt)
    p = np.zeros(len(e))
    for limit, value in reversed(table):
        p[e < limit] = value
    return p.mean()


def chain(steps):
    T = [np.eye(4)]
    for d in steps:
        T.append(T[-1] @ d)
    return np.array(T)


def drive(n=3000, v=1.0):
    """A car: 1 m per frame round a block of 750 m, four times."""
    steps = []
    for i in range(n):
        turn = np.pi / 2 / 20 if (i % 187) >= 167 else 0.0
        steps.append(Exp6(np.array([v, 0, 0, 0, 0, turn])))
    return steps


def noisy(steps, rng, trans=0.0, yaw=0.0, bias=0.0):
    return [d @ Exp6(np.r_[rng.normal(0, trans, 3) if trans else np.zeros(3), 0, 0, bias + (rng.normal(0, yaw) if yaw else 0)]) for d in steps]


def systems(rng):
    steps = drive()
    gt = chain(steps)
    smooth = chain(noisy(steps, rng, trans=0.002, bias=np.radians(0.004)))    # very smooth, slowly turning away
    looped = gt @ np.array([Exp6(np.r_[rng.normal(0, 0.10, 3), 0, 0, rng.normal(0, np.radians(0.1))]) for _ in gt])    # never drifts, but jitters
    local = chain(noisy(steps, rng, trans=0.02, yaw=np.radians(0.02)))        # an ordinary odometry
    return gt, {"smooth, with a yaw bias": smooth, "no drift, jitters 10 cm": looped, "ordinary odometry": local}


if __name__ == "__main__":
    gt, sys_ = systems(np.random.default_rng(1))
    print(f"{'':26s} ATE (m)  RPE 1 frame (m)  KITTI (%)  KITTI (deg/100 m)")
    rows = {}
    for name, est in sys_.items():
        rows[name] = (ate(est, gt), rpe(est, gt), *kitti(est, gt))
        print(f"{name:26s} {rows[name][0]:7.2f} {rows[name][1]:12.4f} {rows[name][2]:12.3f} {rows[name][3]:12.3f}")
    first = [min(rows, key=lambda k: rows[k][c]) for c in range(4)]
    print("winners:", dict(zip(("ATE", "RPE", "KITTI %", "KITTI deg"), first)))

    # the order of errors matters to ATE: one wrong turn of 1 degree, early, in the middle or late, on a straight road
    road = [Exp6(np.array([1.0, 0, 0, 0, 0, 0]))] * 1000
    g = chain(road)
    for at in (10, 500, 990):
        s = list(road)
        s[at] = s[at] @ Exp6(np.array([0, 0, 0, 0, 0, np.radians(1.0)]))
        e = chain(s)
        print(f"one degree at {at:3d} m: ATE {ate(e, g):5.2f} m, end error without alignment {np.linalg.norm(e[-1][:3, 3] - g[-1][:3, 3]):5.2f} m, KITTI {kitti(e, g)[0]:.3f} %")

    # mean and points punish differently: 5 cm everywhere, or perfect with one bad tenth
    n = 1000
    G = np.tile(np.eye(4), (n, 1, 1)); G[:, 0, 3] = np.linspace(0, 100, n); G[:, 1, 3] = 10 * np.sin(G[:, 0, 3] / 10)
    rng = np.random.default_rng(2)
    even, burst = G.copy(), G.copy()
    d = rng.normal(size=(n, 3)); d /= np.linalg.norm(d, axis=1)[:, None]
    even[:, :3, 3] += 0.05 * d
    burst[:, :3, 3] += 0.005 * d; burst[450:550, 2, 3] += 0.6
    for name, e in (("5 cm everywhere", even), ("5 mm, one tenth lost", burst)):
        print(f"{name:22s} ATE {100*ate(e, G):5.1f} cm, points {points(e, G):5.1f}")
    assert rpe(gt, gt) < 1e-9 and ate(gt, gt) < 1e-9 and kitti(gt, gt)[0] < 1e-6
    assert len(set(first)) > 1
