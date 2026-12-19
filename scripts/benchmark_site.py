"""The benchmark's GitHub Pages site (docs/index.html, served from /docs on main): the run GIFs, the results with the
error definitions, and per dataset the full-resolution map and its interactive page. Generated from
docs/figures/benchmark/metrics.json (benchmark_figures.py), so the numbers are the measured ones.

    python3 benchmark_site.py [--docs docs] [--commit 17a7607] [--date 2026-12-20]
"""

from __future__ import annotations

import argparse
import html
import json
from pathlib import Path

ORDER = ["intel", "aces", "mit-killian", "mit-csail", "fr079", "office_ring", "rooms", "hub", "corridor", "cafe1-1", "cafe1-2"]
LABEL = {"office_ring": "sim: office_ring", "rooms": "sim: rooms", "hub": "sim: hub", "corridor": "sim: corridor",
         "cafe1-1": "OpenLORIS cafe1-1", "cafe1-2": "OpenLORIS cafe1-2"}
# published results on the Freiburg logs (translation cm / rotation deg): Cartographer [H16], graph mapping and RBPF [K09]
PUBLISHED = {"intel": ("2.29 / 0.45", "3.1 / 1.3", "7.0 / 3.0"), "aces": ("3.75 / 0.37", "4.4 / 0.40", "6.0 / 1.2"),
             "mit-killian": ("3.95 / 0.35", "5.0 / 0.50", "12.2 / 0.8"), "mit-csail": ("3.19 / 0.37", "0.4 / 0.05", "4.9 / 0.6"),
             "fr079": ("4.52 / 0.54", "5.6 / 0.60", "6.1 / 0.6")}

CSS = """
:root { --ink:#191919; --muted:#666; --line:#e5e7eb; --soft:#f6f7f9; --accent:#f47230; --gt:#15803d; }
* { box-sizing: border-box; }
body { margin: 0; font: 15px/1.55 system-ui, -apple-system, Segoe UI, sans-serif; color: var(--ink); background: #fff; }
main { max-width: 1180px; margin: 0 auto; padding: 28px 22px 60px; }
h1 { font-size: 28px; margin: 0 0 4px; } h2 { font-size: 21px; margin: 38px 0 10px; } h3 { font-size: 16px; margin: 22px 0 6px; }
.sub { color: var(--muted); margin: 0 0 18px; }
.gifs { display: grid; grid-template-columns: 1fr 1fr; gap: 14px; }
.gifs figure, .card { margin: 0; border: 1px solid var(--line); border-radius: 8px; background: #fff; overflow: hidden; }
.gifs img { width: 100%; display: block; }
figcaption { font-size: 13px; color: var(--muted); padding: 8px 12px; border-top: 1px solid var(--line); }
table { border-collapse: collapse; width: 100%; font-size: 14px; margin: 6px 0 4px; }
th, td { padding: 6px 9px; border-bottom: 1px solid var(--line); text-align: right; white-space: nowrap; }
th { background: var(--soft); font-weight: 600; } td:first-child, th:first-child { text-align: left; }
td b { color: var(--ink); } .note { color: var(--muted); font-size: 13px; }
.grid { display: grid; grid-template-columns: repeat(auto-fill, minmax(260px, 1fr)); gap: 14px; }
.card img { width: 100%; height: 190px; object-fit: contain; background: #fff; display: block; border-bottom: 1px solid var(--line); }
.card .b { padding: 9px 12px; } .card .n { font-weight: 600; } .card .m { color: var(--muted); font-size: 13px; }
.card a { color: #1d4ed8; text-decoration: none; font-size: 13px; margin-right: 12px; } .card a:hover { text-decoration: underline; }
code { background: var(--soft); padding: 1px 5px; border-radius: 4px; font-size: 13px; }
dl dt { font-weight: 600; margin-top: 10px; } dl dd { margin: 2px 0 0 0; color: #333; }
a { color: #1d4ed8; }
@media (max-width: 760px) { .gifs { grid-template-columns: 1fr; } }
"""


def cm(v):  # cm with one decimal, as in the README
    return f"{100 * v:.1f}"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--docs", default=str(Path(__file__).resolve().parent.parent / "docs"))
    ap.add_argument("--commit", default="17a7607")
    ap.add_argument("--date", default="2026-12-20")
    ap.add_argument("--repo", default="https://github.com/waxz/slam-dev")
    a = ap.parse_args()
    docs = Path(a.docs)
    M = json.loads((docs / "figures/benchmark/metrics.json").read_text())
    fb = "figures/benchmark"

    rel_rows, gt_rows, cards = [], [], []
    for n in ORDER:
        m = M.get(n)
        if not m:
            continue
        lab = html.escape(LABEL.get(n, n))
        if m["reference"] == "relations":
            p = PUBLISHED.get(n, ("–", "–", "–"))
            rel_rows.append(f"<tr><td>{lab}</td><td>{m['relations']:,}</td><td><b>{100 * m['trans_m_mean_std'][0]:.2f}</b> ± "
                            f"{100 * m['trans_m_mean_std'][1]:.2f}</td><td><b>{m['rot_deg_mean_std'][0]:.2f}</b> ± "
                            f"{m['rot_deg_mean_std'][1]:.2f}</td><td>{100 * m['trans_m_max']:.1f} cm, {m['rot_deg_max']:.1f}°</td>"
                            f"<td>{p[0]}</td><td>{p[1]}</td><td>{p[2]}</td></tr>")
            metric = f"relations: {100 * m['trans_m_mean_std'][0]:.2f} cm / {m['rot_deg_mean_std'][0]:.2f}°"
        else:
            r1, r10 = m.get("rpe_1m", {}), m.get("rpe_10m", {})
            gt_rows.append(f"<tr><td>{lab}</td><td>{m['poses']:,}</td><td><b>{cm(m['ate_rmse_m'])}</b></td><td>{cm(m['ate_max_m'])}</td>"
                           f"<td>{cm(r1['trans_m'])} ({r1['pct']:.1f} %) / {r1['rot_deg']:.2f}</td>"
                           f"<td>{cm(r10['trans_m'])} ({r10['pct']:.1f} %) / {r10['rot_deg']:.2f}</td></tr>")
            metric = f"ATE {cm(m['ate_rmse_m'])} cm · RPE 1 m {cm(r1['trans_m'])} cm"
        cards.append(f'<div class="card"><a href="{fb}/html/{n}.html"><img src="{fb}/{n}.png" alt="{lab} map" loading="lazy"></a>'
                     f'<div class="b"><div class="n">{lab}</div><div class="m">{html.escape(metric)}</div>'
                     f'<a href="{fb}/html/{n}.html">interactive map</a><a href="{fb}/{n}.png">full image</a></div></div>')

    page = f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>slam-dev · 2-D lidar SLAM benchmark</title><style>{CSS}</style></head>
<body><main>
<h1>2-D lidar SLAM: benchmark</h1>
<p class="sub">A continuous-time scan-to-map front end with a keyframe / submap pose graph (C++, no ROS), scored on the
Freiburg logs, simulations and OpenLORIS. One build (commit <code>{a.commit}</code>), rerun {a.date}.
Source and method: <a href="{a.repo}">{a.repo.split('github.com/')[-1]}</a>.</p>

<div class="gifs">
<figure><img src="{fb}/aces_run.gif" alt="aces run"><figcaption>aces: the run as it happened. Replayed from its event log:
the map growing, submaps placed by the poses known at that moment (loop closures correct it); light blue clear area,
dark walls, orange trajectory, red live scan.</figcaption></figure>
<figure><img src="{fb}/mit-killian_run.gif" alt="mit-killian run"><figcaption>mit-killian: 17,480 scans, 504 submaps,
about 3,000 accepted loops; the same rendering.</figcaption></figure>
</div>

<h2>Maps</h2>
<p class="note">Ray-cast occupancy grids (5 cm cells) along our SLAM trajectory (orange): light blue where beams passed,
dark where they ended; the ground truth in green after the best rigid fit where the dataset has one. Click a map for its
interactive page (zoom to the cells, hover readouts).</p>
<div class="grid">{''.join(cards)}</div>

<h2>Freiburg logs: relation error</h2>
<p class="note">No ground-truth trajectory exists for these logs: the reference is a set of manually verified relative
poses between pairs of scans (Kümmerle et al. 2009). Translation in cm, rotation in degrees.</p>
<table><tr><th>log</th><th>relations</th><th>ours: translation</th><th>ours: rotation</th><th>worst</th>
<th>Cartographer [H16]</th><th>graph mapping [K09]</th><th>RBPF [K09]</th></tr>{''.join(rel_rows)}</table>
<p class="note">[K09] Kümmerle et al., <i>On Measuring the Accuracy of SLAM Algorithms</i>, Autonomous Robots 2009 (graph
mapping and RBPF used scan matching to preprocess the odometry). [H16] Hess et al., <i>Real-Time Loop Closure in 2D LIDAR
SLAM</i>, ICRA 2016 (tuned per dataset). Our settings were developed on these logs: not a held-out test.</p>

<h2>Datasets with a ground-truth trajectory</h2>
<table><tr><th>dataset</th><th>poses</th><th>ATE RMSE (cm)</th><th>ATE max (cm)</th><th>RPE 1 m: cm (%) / °</th>
<th>RPE 10 m: cm (%) / °</th></tr>{''.join(gt_rows)}</table>
<p class="note">The simulations have an exact ground truth but are our own environments. OpenLORIS's ground truth comes from
offline laser SLAM on the same scans. These sources have timely odometry and run without <code>--odom-tau</code> /
<code>--rot-search</code> (with them: office_ring 142 cm, hub 58 cm, cafe1-2 571 cm).</p>

<h2>Error metrics</h2>
<dl>
<dt>Relation error (Kümmerle et al. 2009, Eq. 4)</dt>
<dd>For each reference relation δ*<sub>ij</sub> between stamps t<sub>i</sub>, t<sub>j</sub> and the estimate's
δ<sub>ij</sub> = x<sub>i</sub>⁻¹ ⊕ x<sub>j</sub>: e<sub>ij</sub> = δ*<sub>ij</sub>⁻¹ ⊕ δ<sub>ij</sub>; translation
|e<sub>xy</sub>| and rotation |e<sub>θ</sub>|, mean ± std over all relations, and the worst. No alignment needed.</dd>
<dt>ATE: absolute trajectory error</dt>
<dd>The estimate interpolated at the reference stamps, aligned by the best rigid 2-D transform (no scale);
RMSE of the position error. Global consistency, loops included.</dd>
<dt>RPE: relative pose error over a path length d</dt>
<dd>For every pair whose reference path between them is d (1 m, 10 m): |(x<sub>i</sub>⁻¹x<sub>j</sub>)<sub>xy</sub> −
(g<sub>i</sub>⁻¹g<sub>j</sub>)<sub>xy</sub>|, as a mean, as % of d, and the rotation. Drift, independent of the alignment.</dd>
</dl>
<p class="note">Metrics planned for future benchmarks (loop-closure precision / recall, map quality, robustness, timing,
reproducibility): <a href="{a.repo}#metrics-for-future-benchmarks">README</a>.</p>
</main></body></html>
"""
    (docs / "index.html").write_text(page)
    (docs / ".nojekyll").write_text("")
    print(docs / "index.html")


if __name__ == "__main__":
    main()
