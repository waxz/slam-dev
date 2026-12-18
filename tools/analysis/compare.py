"""Our runs against published results on the Freiburg relations (Kuemmerle et al. 2009, Eq. 4; Hess et al. 2016).

Eq. 4: for each relation (i, j), the estimate's relative pose delta_ij and the reference delta*_ij; the error
delta_ij (-) delta*_ij split into translation (norm, m) and rotation (abs, deg); averaged over all relations ("abs"),
or their squares ("sqr"); +- the standard deviation; and the maximum over relations.
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[2] / "scripts"))
import eval_relations as ER  # noqa: E402

RAW = Path("/mnt/disk-1/datasets/freiburg/raw")
# published: (abs m mean, std, max m, abs deg mean, std, max deg). None: not given
PUB = {
    "aces": {"Scan matching [K09]": (0.173, 0.614, 4.869, 1.2, 1.5, 12.1), "RBPF 50 [K09]": (0.060, 0.049, 0.433, 1.2, 1.3, 7.9),
             "Graph mapping [K09]": (0.044, 0.044, 0.347, 0.4, 0.4, 3.5), "Cartographer [H16]": (0.0375, 0.0426, None, 0.373, 0.469, None)},
    "intel": {"Scan matching [K09]": (0.220, 0.296, 1.168, 1.7, 4.8, 4.5), "RBPF 50 [K09]": (0.070, 0.083, 0.698, 3.0, 5.3, 34.7),
              "Graph mapping [K09]": (0.031, 0.026, 0.229, 1.3, 4.7, 6.4), "Cartographer [H16]": (0.0229, 0.0239, None, 0.453, 1.335, None),
              "Graph FLIRT [via H16]": (0.02, 0.02, None, 0.3, 0.3, None)},
    "mit-killian": {"Scan matching [K09]": (1.651, 4.138, 19.467, 2.3, 4.5, 21.6), "RBPF 50 [K09]": (0.122, 0.3861, 2.5131, 0.8, 0.81, 7.41),
                    "Graph mapping [K09]": (0.050, 0.056, 0.765, 0.5, 0.5, 5.4), "Cartographer [H16]": (0.0395, 0.0488, None, 0.352, 0.353, None)},
    "mit-csail": {"Scan matching [K09]": (0.106, 0.325, 3.570, 1.4, 4.5, 26.3), "RBPF 50 [K09]": (0.049, 0.0491, 0.5081, 0.6, 1.21, 18.21),
                  "Graph mapping [K09]": (0.004, 0.009, 0.096, 0.05, 0.08, 0.8), "Cartographer [H16]": (0.0319, 0.0363, None, 0.369, 0.365, None)},
    "fr079": {"Scan matching [K09]": (0.258, 0.427, 2.280, 1.7, 2.1, 9.9), "RBPF 50 [K09]": (0.061, 0.0441, 0.8561, 0.6, 0.61, 6.41),
              "Graph mapping [K09]": (0.056, 0.042, 0.459, 0.6, 0.6, 5.4), "Cartographer [H16]": (0.0452, 0.0354, None, 0.538, 0.718, None),
              "Graph FLIRT [via H16]": (0.06, 0.09, None, 0.8, 1.1, None)},
}


def ours(ds, tum):
    R = np.loadtxt(RAW / f"{ds}.relations", ndmin=2)
    te, E = ER.load_tum(str(tum))

    def idx(tq):
        k = np.clip(np.searchsorted(te, tq), 1, len(te) - 1)
        return np.where(np.abs(te[k - 1] - tq) < np.abs(te[k] - tq), k - 1, k)

    r = ER.rel(E, idx(R[:, 0]), idx(R[:, 1]))
    c, s = np.cos(R[:, 7]), np.sin(R[:, 7])
    dx, dy = r[:, 0] - R[:, 2], r[:, 1] - R[:, 3]
    et = np.hypot(c * dx + s * dy, -s * dx + c * dy)
    er = np.degrees(np.abs(ER.wrap(r[:, 2] - R[:, 7])))
    return et, er, len(R)


def fmt(v, k=3):
    return "–" if v is None else f"{v:.{k}f}"


runs = dict(a.split("=", 1) for a in sys.argv[1:])  # name:dataset=path
by_ds = {}
for key, path in runs.items():
    name, ds = key.split(":")
    by_ds.setdefault(ds, []).append((name, path))
for ds in ("aces", "intel", "mit-killian", "mit-csail", "fr079"):
    if ds not in by_ds and ds not in PUB:
        continue
    print(f"\n{ds}   (translation m: abs mean ± std, max | rotation deg: abs mean ± std, max)")
    for name, v in PUB.get(ds, {}).items():
        print(f"  {name:28s} {fmt(v[0], 4)} ± {fmt(v[1], 4)}  max {fmt(v[2], 3):>6s} | {fmt(v[3], 2)} ± {fmt(v[4], 2)}  max {fmt(v[5], 1):>5s}")
    for name, path in by_ds.get(ds, []):
        if not Path(path).exists():
            print(f"  {name:28s} (no result yet)")
            continue
        et, er, n = ours(ds, path)
        print(f"  {name:28s} {et.mean():.4f} ± {et.std():.4f}  max {et.max():6.3f} | {er.mean():.2f} ± {er.std():.2f}  max "
              f"{er.max():5.1f}   (sqr: {np.mean(et**2):.4f} m², {np.mean(er**2):.2f} deg²; {n} relations)")
