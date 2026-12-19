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
from published_results import PUB  # noqa: E402  (published results: scripts/published_results.py)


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
