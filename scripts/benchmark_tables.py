"""The benchmark's result tables, laid out as in Kuemmerle et al. 2009 (Tables 1-2) and Hess et al. 2016 (Table 1): one
table for the translational error and one for the rotational error, a column per method, every cell
"mean ± standard deviation" over the relations in the same unit (metres, degrees); then the worst relation; then the
datasets with a ground-truth trajectory. From docs/figures/benchmark/metrics.json (benchmark_figures.py) and
published_results.py.

    python3 benchmark_tables.py            # rewrites the README's tables between their markers

Markdown for the README (render_md) and HTML for the site (render_html, used by benchmark_site.py).
"""

from __future__ import annotations

import json
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from published_results import PUB  # noqa: E402

LOGS = ["intel", "aces", "mit-killian", "mit-csail", "fr079"]
GT = [("office_ring", "sim: office_ring"), ("rooms", "sim: rooms"), ("hub", "sim: hub"), ("corridor", "sim: corridor"),
      ("cafe1-1", "OpenLORIS cafe1-1"), ("cafe1-2", "OpenLORIS cafe1-2")]
# columns: ours first, then the published methods (their key in published_results.PUB)
METHODS = [("Ours", None), ("Cartographer [H16]", "Cartographer [H16]"), ("Graph mapping [K09]", "Graph mapping [K09]"),
           ("RBPF, 50 particles [K09]", "RBPF 50 [K09]"), ("Scan matching [K09]", "Scan matching [K09]")]


def load(metrics_path):
    return json.loads(Path(metrics_path).read_text())


def freiburg(M):
    """Per log, per method: (trans mean, std, max m, rot mean, std, max deg); None where not given."""
    out = {}
    for log in LOGS:
        row = {}
        m = M.get(log)
        for col, key in METHODS:
            if key is None:
                row[col] = None if not m else (m["trans_m_mean_std"][0], m["trans_m_mean_std"][1], m["trans_m_max"],
                                               m["rot_deg_mean_std"][0], m["rot_deg_mean_std"][1], m["rot_deg_max"])
            else:
                row[col] = PUB.get(log, {}).get(key)
        out[log] = (m["relations"] if m else None, row)
    return out


def num(v, k, idx, published):
    """k decimals. Published degrees (idx 3) lose trailing zeros down to one decimal, so a published 1.3 is not shown
    as 1.30 (no digits added to what the authors gave); our own values keep k decimals."""
    s = f"{v:.{k}f}"
    if published and idx == 3:
        while s.endswith("0") and len(s.split(".")[1]) > 1:
            s = s[:-1]
    return s


def _cells(F, idx, k):
    """Per log: the formatted 'mean ± std' per method, and the method with the lowest mean (bold)."""
    rows = []
    for log, (n, row) in F.items():
        vals = {c: v for c, v in row.items() if v is not None}
        best = min(vals, key=lambda c: vals[c][idx]) if vals else None
        cells = []
        for col, _ in METHODS:
            v = row[col]
            cells.append(("–", False) if v is None else (f"{num(v[idx], k, idx, col != 'Ours')} ± {num(v[idx + 1], k, idx, col != 'Ours')}", col == best))
        rows.append((log, n, cells))
    return rows


def _worst(F):
    rows = []
    for log, (n, row) in F.items():
        cells = []
        for col, _ in METHODS:
            v = row[col]
            cells.append("–" if v is None or v[2] is None else f"{v[2]:.3f} m, {v[5]:.1f}°")
        rows.append((log, cells))
    return rows


def gt_rows(M):
    rows = []
    for key, lab in GT:
        m = M.get(key)
        if not m:
            continue
        r1, r10 = m.get("rpe_1m", {}), m.get("rpe_10m", {})
        rows.append((lab, f"{m['poses']:,}", f"{100 * m['ate_rmse_m']:.1f}", f"{100 * m['ate_max_m']:.1f}",
                     f"{100 * r1['trans_m']:.1f}", f"{r1['rot_deg']:.2f}", f"{100 * r10['trans_m']:.1f}", f"{r10['rot_deg']:.2f}"))
    return rows


NOTE = ("Mean ± standard deviation over all relations of each log (Kümmerle et al. 2009, Eq. 4). The errors are "
        "non-negative with a long tail, so the standard deviation can exceed the mean, as in the published tables. "
        "Bold: the lowest mean in the row. Published values as reported by their authors (translation rounded to 1 mm).")
GT_HEAD = ["dataset", "poses", "ATE RMSE (cm)", "ATE max (cm)", "RPE 1 m: translation (cm)", "RPE 1 m: rotation (°)",
           "RPE 10 m: translation (cm)", "RPE 10 m: rotation (°)"]


def render_md(M):
    F = freiburg(M)
    head = "| log | relations | " + " | ".join(c for c, _ in METHODS) + " |\n|---|---:|" + "---:|" * len(METHODS) + "\n"

    def table(idx, k, title):
        s = f"**{title}**\n\n" + head
        for log, n, cells in _cells(F, idx, k):
            s += f"| {log} | {n:,} | " + " | ".join(f"**{t}**" if b else t for t, b in cells) + " |\n"
        return s

    s = table(0, 3, "Translational error (m), mean ± std") + "\n" + table(3, 2, "Rotational error (deg), mean ± std")
    s += "\n**Worst relation (translation, rotation)**\n\n| log | " + " | ".join(c for c, _ in METHODS) + " |\n|---|" + "---:|" * len(METHODS) + "\n"
    for log, cells in _worst(F):
        s += f"| {log} | " + " | ".join(cells) + " |\n"
    s += f"\n{NOTE} Cartographer [H16] reports no maxima.\n"
    return s


def render_gt_md(M):
    s = "| " + " | ".join(GT_HEAD) + " |\n|---|" + "---:|" * (len(GT_HEAD) - 1) + "\n"
    for r in gt_rows(M):
        s += "| " + " | ".join(r) + " |\n"
    return s


def render_html(M):
    F = freiburg(M)

    def table(idx, k, title):
        h = f"<h3>{title}</h3><table><tr><th>log</th><th>relations</th>" + "".join(f"<th>{c}</th>" for c, _ in METHODS) + "</tr>"
        for log, n, cells in _cells(F, idx, k):
            h += f"<tr><td>{log}</td><td>{n:,}</td>" + "".join(f"<td>{'<b>' + t + '</b>' if b else t}</td>" for t, b in cells) + "</tr>"
        return h + "</table>"

    h = table(0, 3, "Translational error (m), mean ± std") + table(3, 2, "Rotational error (deg), mean ± std")
    h += "<h3>Worst relation (translation, rotation)</h3><table><tr><th>log</th>" + "".join(f"<th>{c}</th>" for c, _ in METHODS) + "</tr>"
    for log, cells in _worst(F):
        h += f"<tr><td>{log}</td>" + "".join(f"<td>{c}</td>" for c in cells) + "</tr>"
    h += f"</table><p class=\"note\">{NOTE} Cartographer [H16] reports no maxima.</p>"
    return h


def render_gt_html(M):
    h = "<table><tr>" + "".join(f"<th>{c}</th>" for c in GT_HEAD) + "</tr>"
    for r in gt_rows(M):
        h += "<tr>" + "".join(f"<td>{c}</td>" for c in r) + "</tr>"
    return h + "</table>"


def replace_between(text, name, body):
    a, b = f"<!-- tables:{name} -->", f"<!-- /tables:{name} -->"
    pat = re.compile(re.escape(a) + r".*?" + re.escape(b), re.S)
    if not pat.search(text):
        raise SystemExit(f"no {a} ... {b} markers in the README")
    return pat.sub(lambda _m: a + "\n" + body + b, text)


def main():
    root = Path(__file__).resolve().parent.parent
    M = load(root / "docs/figures/benchmark/metrics.json")
    readme = root / "README.md"
    t = readme.read_text()
    t = replace_between(t, "freiburg", render_md(M))
    t = replace_between(t, "gt", render_gt_md(M))
    readme.write_text(t)
    print("README tables updated")


if __name__ == "__main__":
    main()
