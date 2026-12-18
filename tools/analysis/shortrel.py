import sys, numpy as np
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[2] / "scripts"))
import eval_relations as ER
rel, files = sys.argv[1], sys.argv[2:]
R = np.loadtxt(rel, ndmin=2); w = lambda a: (a + np.pi) % (2 * np.pi) - np.pi
sh = np.abs(R[:, 1] - R[:, 0]) < 3
for f in files:
    te, P = ER.load_tum(f); k = lambda tq: (lambda j: np.where(np.abs(te[np.maximum(j - 1, 0)] - tq) < np.abs(te[j] - tq), np.maximum(j - 1, 0), j))(np.clip(np.searchsorted(te, tq), 0, len(te) - 1))  # the nearest scan
    r = ER.rel(P, k(R[:, 0]), k(R[:, 1])); d = np.degrees(np.abs(w(r[:, 2] - R[:, 7])))[sh]
    c, s = np.cos(R[sh, 7]), np.sin(R[sh, 7]); et = np.hypot(r[sh, 0] - R[sh, 2], r[sh, 1] - R[sh, 3])
    print(f"  {f:22s} short relations: dθ mean {d.mean():.3f}° p99 {np.percentile(d,99):.2f}° max {d.max():5.1f}° (>3°: {(d>3).sum():3d}) | dt mean {et.mean()*100:.2f} cm")
