"""Summary plot, CAD map vs point map: storage on the seven real runs (log scale), and localization on OpenLORIS
(cafe1-1's map localizing cafe1-2; scripts/bench/q4_localize_on_map.py) as small multiples, one per measure.

    cad_vs_points_summary.py <docs/figures/cad_vs_points/summary.json> <out.png>
"""
import json, sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

POINT, CAD = "#2563eb", "#7c3aed"
rows = json.load(open(sys.argv[1]))
# localization, OpenLORIS cafe1-1 -> cafe1-2 (Q4 protocol; quick_tests.md Q12-Q14; cad_cv defaults)
LOC = [("loop closure (%)", 90, 98, "higher"), ("relocalization (%)", 82, 82, "higher"), ("tracking median (cm)", 6.1, 5.0, "lower"),
       ("tracking p95 (cm)", 25.3, 18.6, "lower"), ("ATE (cm)", 9.4, 7.4, "lower"), ("scans lost (%)", 0.0, 0.6, "lower")]
fig = plt.figure(figsize=(15, 8.2))
gs = fig.add_gridspec(2, 6, height_ratios=[1.15, 1], hspace=0.85, wspace=0.55)
ax = fig.add_subplot(gs[0, :])
names = [r["name"] for r in rows]
x = range(len(rows))
pb = ax.bar([i - 0.2 for i in x], [r["points_MB"] * 1e3 for r in rows], 0.38, color=POINT, label="point map")
cb = ax.bar([i + 0.2 for i in x], [r["cad_kB"] for r in rows], 0.38, color=CAD, label="CAD map")
ax.set_yscale("log"); ax.set_ylabel("storage (kB, log scale)")
ax.set_xticks(list(x)); ax.set_xticklabels(names, fontsize=9)
for i, r in enumerate(rows):
    ax.text(i, r["points_MB"] * 1e3 * 1.5, f"{r['points_MB'] * 1e3 / r['cad_kB']:,.0f}× smaller", ha="center", fontsize=8, color="#374151")
    ax.text(i + 0.2, r["cad_kB"] * 1.25, f"{r['walls']} walls", ha="center", fontsize=7, color="#374151")
ax.set_ylim(1, 1e5 * 2)
ax.grid(axis="y", color="#e5e7eb", lw=0.6); ax.set_axisbelow(True)
for sp in ("top", "right"): ax.spines[sp].set_visible(False)
ax.legend(frameon=False, loc="upper left", ncol=2)
ax.set_title("Storage: the CAD map keeps the structure in kilobytes (points as 2 × float32, walls as 4 × float32)", fontsize=11, loc="left")
low = []
for k, (lab, p, c, better) in enumerate(LOC):
    a = fig.add_subplot(gs[1, k]); low.append(a)
    a.bar([0, 1], [p, c], 0.6, color=[POINT, CAD])
    top = max(p, c) * 1.25 + 1e-6
    a.set_ylim(0, top if "%" not in lab or "lost" in lab else 105)
    for i, v in enumerate((p, c)):
        a.text(i, v + (a.get_ylim()[1]) * 0.02, f"{v:g}", ha="center", fontsize=9)
    a.set_xticks([0, 1]); a.set_xticklabels(["points", "CAD"], fontsize=8)
    a.set_title(f"{lab}\n({better} is better)", fontsize=8.5)
    a.tick_params(axis="y", labelsize=7)
    a.grid(axis="y", color="#e5e7eb", lw=0.6); a.set_axisbelow(True)
    for sp in ("top", "right"): a.spines[sp].set_visible(False)
fig.text(low[0].get_position().x0 - 0.04, low[0].get_position().y1 + 0.075, "Localization on real data: OpenLORIS cafe1-1's map localizing cafe1-2 (another run), odometry prior, same protocol for both maps",
         fontsize=11)
fig.savefig(sys.argv[2], dpi=90, bbox_inches="tight")
print("written", sys.argv[2])
