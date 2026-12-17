"""Validate the ground-truth-free metrics of map_verify.py against ground truth across many runs.

    python3 verify_summary.py <report.json> [...] --out summary.md

For every run with a tier-2 score (ATE or relation error), the tier-1 metrics are compared by rank (Spearman) with the
ground-truth error over all runs, and per run the verdict is listed next to the ground-truth error. A useful tier-1
metric ranks runs the way ground truth does; its pass / fail should agree with "the map is good".
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.stats import spearmanr

KEYS = ["revisit_p90_cm", "revisit_p90_deg", "revisit_failed_pct", "local_p90_cm", "thickness_ratio", "contradiction_pct",
        "odom_yaw_disagree_deg_per_m_p95"]


def gt_err(r):
    t2 = r.get("tier2", {})
    if "relations_trans_m" in t2:
        return t2["relations_trans_m"] * 100, "relations cm"
    if "ate_rigid_cm_rmse" in t2:
        return t2["ate_rigid_cm_rmse"], "ATE rigid cm"
    return None, None


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("reports", nargs="+")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    R = [json.loads(Path(f).read_text()) for f in a.reports]
    rows = []
    for r in R:
        e, kind = gt_err(r)
        rows.append((r["label"], e, kind, r["verdict"], r["values"]))
    L = ["# Ground-truth-free verification against ground truth", "",
         "| run | ground-truth error | verdict (tier 1) | " + " | ".join(KEYS) + " |",
         "|---|---|---|" + "---|" * len(KEYS)]
    for lab, e, kind, v, vals in rows:
        cells = ["n/a" if vals.get(k) is None or not np.isfinite(vals.get(k)) else f"{vals[k]:.2f}" for k in KEYS]
        L.append(f"| {lab} | {e:.2f} ({kind}) | {v} | " + " | ".join(cells) + " |" if e is not None else
                 f"| {lab} | n/a | {v} | " + " | ".join(cells) + " |")
    L += ["", ("Rank correlation (Spearman) of each tier-1 metric with the ground-truth error, over all runs with "
               "ground truth:"), "", "| metric | rho | runs |", "|---|---|---|"]
    for k in KEYS:
        xy = [(e, vals.get(k)) for _, e, _, _, vals in rows if e is not None and vals.get(k) is not None
              and np.isfinite(vals.get(k))]
        if len(xy) >= 4:
            rho = spearmanr([x for x, _ in xy], [y for _, y in xy])[0]
            L.append(f"| {k} | {rho:.2f} | {len(xy)} |")
    Path(a.out).write_text("\n".join(L) + "\n")
    print("\n".join(L))


if __name__ == "__main__":
    main()
