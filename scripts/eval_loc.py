"""Localization against a prior map, scored with exact truth (simulator built from the map).

    python3 eval_loc.py <seq_dir> est.tum:label [--cov est.cov] [...]

global    localized pose against the true pose, no alignment (both in the map frame)
aligned   global error after the best rigid 2-D transform (Umeyama, no scale): what remains is map deformation, the
          rest of the global error is a rigid frame offset of the map (harmless for navigating inside the map)
relative  for pose pairs dt = 1 s, 10 s, 60 s apart: the localized relative pose against the true relative pose
          (insensitive to a global offset: what local navigation needs)
NEES      (honest: median 1.39, 95 % inside the 95 % ellipse) if a --cov file (ct_frontend --cov-out: the scan match information H) is given: the global error's
          normalised squared error under H^-1 (honest = 2 for translation). Reported with the factor by which the
          covariance would have to be inflated to be honest (beams are not independent, so H is optimistic).
          With --loc-map-cov the cov file also carries the map term (mean covariance of the map points the scan hits):
          NEES is then also given for the map term and for H^-1 + map.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np


def load_tum(p):
    a = np.loadtxt(p, ndmin=2)
    a = a[np.argsort(a[:, 0])]
    return a[:, 0], np.c_[a[:, 1], a[:, 2], np.unwrap(2 * np.arctan2(a[:, 6], a[:, 7]))]


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def rel(P, i, j):
    c, s = np.cos(P[i, 2]), np.sin(P[i, 2])
    dx, dy = P[j, 0] - P[i, 0], P[j, 1] - P[i, 1]
    return np.c_[c * dx + s * dy, -s * dx + c * dy, wrap(P[j, 2] - P[i, 2])]


def rigid_aligned_error(a, b):
    """Position error of a against b after the least-squares rotation + translation of a onto b."""
    ma, mb = a.mean(0), b.mean(0)
    U, _, Vt = np.linalg.svd((a - ma).T @ (b - mb))
    D = np.diag([1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    return np.hypot(*((a - ma) @ R.T + mb - b).T)


def score(seq, est, cov=None):
    tg, G = load_tum(Path(seq) / "gt.tum")
    te, E = load_tum(est)
    m = (tg >= te[0]) & (tg <= te[-1])
    tg, G = tg[m], G[m]
    Ei = np.c_[np.interp(tg, te, E[:, 0]), np.interp(tg, te, E[:, 1]), np.interp(tg, te, E[:, 2])]
    e = np.hypot(*(Ei[:, :2] - G[:, :2]).T)
    ey = np.abs(wrap(Ei[:, 2] - G[:, 2]))
    out = {
        "global_cm_p50_p95_max": [float(np.percentile(e, 50) * 100), float(np.percentile(e, 95) * 100), float(e.max() * 100)],
        "global_yaw_deg_p50_p95": [float(np.degrees(np.percentile(ey, 50))), float(np.degrees(np.percentile(ey, 95)))],
        "lost_pct": float(np.mean(e > 0.5) * 100),
    }
    ea = rigid_aligned_error(Ei[:, :2], G[:, :2])
    out["aligned_cm_p50_p95"] = [float(np.percentile(ea, 50) * 100), float(np.percentile(ea, 95) * 100)]
    for dt in (1.0, 10.0, 60.0):
        j = np.searchsorted(tg, tg + dt)
        ok = j < len(tg)
        i, j = np.flatnonzero(ok), j[ok]
        if len(i) < 10:
            continue
        d = rel(Ei, i, j) - rel(G, i, j)
        dt_ = np.hypot(d[:, 0], d[:, 1])
        out[f"relative_{int(dt)}s_cm_p50_p95"] = [float(np.percentile(dt_, 50) * 100), float(np.percentile(dt_, 95) * 100)]
        out[f"relative_{int(dt)}s_yaw_deg_p50"] = float(np.degrees(np.percentile(np.abs(wrap(d[:, 2])), 50)))
    if cov:
        C = np.loadtxt(cov, ndmin=2)
        tc = C[:, 0]
        k = np.clip(np.searchsorted(tg, tc), 0, len(tg) - 1)
        good = np.abs(tg[k] - tc) < 1e-3
        terms = {"H": [], "map": [], "H+map": []} if C.shape[1] >= 10 else {"H": []}
        for row, kk in zip(C[good], k[good], strict=True):
            H = np.array([[row[1], row[2], row[3]], [row[2], row[4], row[5]], [row[3], row[5], row[6]]])
            r = Ei[kk, :2] - G[kk, :2]
            try:
                SH = np.linalg.inv(H)[:2, :2]
            except np.linalg.LinAlgError:
                continue
            Sm = np.array([[row[7], row[8]], [row[8], row[9]]]) if "map" in terms else None
            for name, S in (("H", SH), ("map", Sm), ("H+map", None if Sm is None else SH + Sm)):
                if name in terms and np.linalg.det(S) > 0:
                    terms[name].append(float(r @ np.linalg.solve(S, r)))
        for name, v in terms.items():
            v = np.array(v)
            if not len(v):
                continue
            tag = "" if name == "H" else "_" + name.replace("+", "_")
            out["nees_translation_median" + tag] = float(np.median(v))  # honest: 1.39 = median of chi2(2)
            out["within_95_pct" + tag] = float(np.mean(v < 5.99) * 100)  # honest: 95
        out["cov_inflation_for_honesty"] = out["nees_translation_median"] / 1.39
        if "map" in terms and len(terms["map"]):
            sm = C[good][:, [7, 9]].sum(1)
            out["map_sigma_cm_p50"] = float(np.median(np.sqrt(np.maximum(sm, 0))) * 100)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("seq")
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--cov", action="append", default=[], help="label=file")
    a = ap.parse_args()
    covs = dict(c.rsplit("=", 1) for c in a.cov)  # labels may contain "="
    for r in a.runs:
        f, lab = [*r.split(":", 1), Path(r).stem][:2]
        s = score(a.seq, f, covs.get(lab))
        g = s["global_cm_p50_p95_max"]
        al = s["aligned_cm_p50_p95"]
        line = (f"{lab:26s} global {g[0]:5.2f}/{g[1]:5.2f}/{g[2]:6.1f} cm (yaw p50 {s['global_yaw_deg_p50_p95'][0]:.3f} deg)"
                f" | aligned {al[0]:.2f}/{al[1]:.2f}")
        for dt in (1, 10, 60):
            if f"relative_{dt}s_cm_p50_p95" in s:
                rr = s[f"relative_{dt}s_cm_p50_p95"]
                line += f" | rel {dt}s {rr[0]:.2f}/{rr[1]:.2f}"
        if "nees_translation_median" in s:
            line += f" | NEES med {s['nees_translation_median']:.1f} (inflate x{s['cov_inflation_for_honesty']:.1f})"
        if "nees_translation_median_H_map" in s:
            line += (f" | +map (sigma {s['map_sigma_cm_p50']:.1f} cm): NEES med {s['nees_translation_median_H_map']:.2f},"
                     f" in 95% ellipse {s['within_95_pct_H_map']:.0f}%")
        print(line, flush=True)
        print(json.dumps({lab: s}))


if __name__ == "__main__":
    main()
