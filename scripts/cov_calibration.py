"""Is the learned uncertainty consistent with the physics of the scan?

For held-out synthetic samples, compare the network's predicted sigma with the analytic
point-to-line Gauss-Newton covariance  sigma_r^2 * (sum J J^T)^-1  of the same scan
(J = [n_x, n_y, p x n]); and check z-score calibration of both.
"""

import sys
from pathlib import Path

import numpy as np
import torch
from scipy.stats import spearmanr

sys.path.insert(0, str(Path(__file__).parent))
import learned_matcher as lm

CAP = {}
_orig = lm.make_input


def spy(sub, scan_w, prior):
    CAP["scan"] = lm.to_frame(scan_w, prior)
    return _orig(sub, scan_w, prior)


lm.make_input = spy


def analytic(pts, sigma=0.04, w=4):
    H = np.zeros((3, 3))
    for i in range(w, len(pts) - w, 2):
        q = pts[i - w : i + w + 1]
        if np.linalg.norm(q[-1] - q[0]) > 1.0 or np.linalg.norm(q[-1] - q[0]) < 0.1:
            continue
        c = q.mean(0)
        _, s, vt = np.linalg.svd(q - c, full_matrices=False)
        if s[1] > 0.03 * np.sqrt(len(q)):
            continue
        n = vt[1]
        c = pts[i]
        j = np.r_[n, c[0] * n[1] - c[1] * n[0]]
        H += np.outer(j, j)
    H += np.diag([1e-3, 1e-3, 1e-3])
    C = sigma**2 * np.linalg.inv(H)
    return np.sqrt(np.diag(C))


def main(model, n=400):
    net = lm.Net()
    net.load_state_dict(torch.load(model))
    net.eval()
    rows = []
    for seed in range(50000, 50000 + n):
        x, y = lm.sample(seed)
        with torch.no_grad():
            mu, ls = net(torch.tensor(x[None]).float())
        mu, ls = mu[0].numpy(), ls[0].numpy()
        sig_l = np.exp(ls) * lm.SCALE
        err = (mu - y) * lm.SCALE
        sig_a = analytic(CAP["scan"])
        rows.append(np.r_[err, sig_l, sig_a])
    R = np.array(rows)
    err, sl, sa = R[:, :3], R[:, 3:6], R[:, 6:9]
    names = ["x", "y", "yaw"]
    print(
        "axis  | z-std learned | z-std analytic | rank-corr(log sigma_learned, log sigma_analytic) | median sigma learned / analytic"
    )
    for k in range(3):
        zl = err[:, k] / sl[:, k]
        za = err[:, k] / sa[:, k]
        rho = spearmanr(np.log(sl[:, k]), np.log(sa[:, k]))[0]
        print(
            f"{names[k]:5s} | {zl.std():13.2f} | {za.std():14.2f} | {rho:12.2f} | "
            f"{np.median(sl[:, k]):.4f} / {np.median(sa[:, k]):.4f}"
        )
    # degenerate frames: top-10% analytic xy sigma
    deg = np.hypot(sa[:, 0], sa[:, 1]) > np.percentile(np.hypot(sa[:, 0], sa[:, 1]), 90)
    print(
        f"\nmost degenerate 10 % by physics: mean |err| xy {np.hypot(err[deg, 0], err[deg, 1]).mean() * 100:.1f} cm, "
        f"others {np.hypot(err[~deg, 0], err[~deg, 1]).mean() * 100:.1f} cm; "
        f"learned sigma_xy {np.hypot(sl[deg, 0], sl[deg, 1]).mean() * 100:.1f} vs {np.hypot(sl[~deg, 0], sl[~deg, 1]).mean() * 100:.1f} cm"
    )


if __name__ == "__main__":
    main(sys.argv[1])
