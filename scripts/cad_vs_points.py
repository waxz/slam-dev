"""CAD map vs point map on real runs: the point map, the CAD map (cad_cv, lines), and both overlaid with the point labels.

    cad_vs_points.py <out_dir> name=<scans.bin>:<trajectory.tum> [...]

Per run: <name>.png (three panels), <name>.dxf and <name>.svg (the CAD map), and a row in summary.json / summary.md:
points, walls, wall length, storage (points as float32 x, y; walls as four float32), label shares, cad_cv's time.
"""
import json, subprocess, sys, time
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
import walls as W
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection

CAD_CV = Path(__file__).resolve().parent.parent / "cpp_frontend" / "build" / "cad_cv"
LABELS = ["other", "structure", "clutter", "transient"]
COLS = {"other": "#93c5fd", "structure": "#9ca3af", "clutter": "#f59e0b", "transient": "#ef4444"}


def one(out: Path, name: str, scans: str, traj: str, extra=()):
    pre = out / name
    t0 = time.perf_counter()
    subprocess.run([str(CAD_CV), scans, traj, str(pre), *extra], check=True, capture_output=True)
    t_cad = time.perf_counter() - t0
    J = json.loads((pre.with_suffix(".json")).read_text())
    P = np.fromfile(str(pre) + ".pts", np.float32).reshape(-1, 2)
    L = np.fromfile(str(pre) + ".labels", np.uint8)
    segs = [{"p0": w["p0"], "p1": w["p1"], "len": w["len"], "angle": w["angle"], "thickness": w["thickness"]} for w in J["walls"]]
    W.write_dxf(out / f"{name}.dxf", segs, [])
    S = np.array([w["p0"] + w["p1"] for w in J["walls"]]).reshape(-1, 2, 2)
    lo, hi = P.min(0), P.max(0)
    span = hi - lo
    fig, ax = plt.subplots(1, 3, figsize=(24, 24 * span[1] / span[0] / 3 + 1.2) if span[0] > span[1] else (3 * 8 * span[0] / span[1], 9.5))
    step = max(1, len(P) // 400000)
    Ps = P[::step]
    ax[0].scatter(Ps[:, 0], Ps[:, 1], s=0.15, c="#374151", linewidths=0)
    ax[0].set_title(f"point map: {len(P):,} points, {len(P) * 8 / 1e6:.1f} MB")
    ax[1].add_collection(LineCollection(S, colors="#111827", linewidths=1.6))
    # CAD knowledge: virtual lines (collinear walls) through their gaps; doors green, occluded grey, blocked orange
    gcol = {"door": "#16a34a", "opening": "#bbf7d0", "occluded": "#9ca3af", "blocked": "#f59e0b"}
    ngap = {"door": 0, "opening": 0, "occluded": 0, "blocked": 0}
    for v in J.get("virtual_lines", []):
        t = np.radians(v["theta_deg"]); dk = np.array([np.cos(t), np.sin(t)]); nk = np.array([np.sin(t), -np.cos(t)])
        for g in v["gaps"]:
            a_, b_ = nk * v["rho"] + dk * g["u0"], nk * v["rho"] + dk * g["u1"]
            ax[1].plot([a_[0], b_[0]], [a_[1], b_[1]], color=gcol[g["type"]], lw=2.2 if g["type"] == "door" else 1.0,
                       ls="-" if g["type"] == "door" else ":")
            ngap[g["type"]] += 1
    ax[1].set_title(f"CAD map: {len(S)} walls, {J['length_m']:.0f} m, {len(S) * 16 / 1e3:.1f} kB; "
                    f"{len(J.get('virtual_lines', []))} virtual lines, doors {ngap['door']} (green)")
    for k, lab in enumerate(LABELS):
        m = L[::step] == k
        ax[2].scatter(Ps[m, 0], Ps[m, 1], s=0.15, c=COLS[lab], linewidths=0, label=f"{lab} {100 * (L == k).mean():.0f} %")
    ax[2].add_collection(LineCollection(S, colors="#7c3aed", linewidths=1.2))
    ax[2].legend(markerscale=30, loc="lower right", fontsize=9)
    ax[2].set_title("overlay: walls on the points, points by label")
    for a in ax:
        a.set_xlim(lo[0] - 1, hi[0] + 1), a.set_ylim(lo[1] - 1, hi[1] + 1), a.set_aspect("equal")
        a.tick_params(labelsize=7)
    fig.suptitle(f"{name}: CAD map vs point map (cad_cv {t_cad:.1f} s)", fontsize=13)
    fig.savefig(out / f"{name}.png", dpi=70, bbox_inches="tight")
    plt.close(fig)
    # an SVG of the CAD map alone
    sc = 40.0
    with open(out / f"{name}.svg", "w") as f:
        w_, h_ = (span + 2) * sc
        f.write(f'<svg xmlns="http://www.w3.org/2000/svg" width="{w_:.0f}" height="{h_:.0f}" viewBox="0 0 {w_:.0f} {h_:.0f}">\n'
                f'<rect width="100%" height="100%" fill="white"/>\n')
        for (x0, y0), (x1, y1) in S:
            X0, Y0 = (x0 - lo[0] + 1) * sc, (hi[1] - y0 + 1) * sc
            X1, Y1 = (x1 - lo[0] + 1) * sc, (hi[1] - y1 + 1) * sc
            f.write(f'<line x1="{X0:.1f}" y1="{Y0:.1f}" x2="{X1:.1f}" y2="{Y1:.1f}" stroke="black" stroke-width="3"/>\n')
        f.write("</svg>\n")
    n = len(L)
    return {"name": name, "points": int(len(P)), "points_MB": round(len(P) * 8 / 1e6, 2), "walls": len(S),
            "wall_length_m": round(J["length_m"], 1), "cad_kB": round(len(S) * 16 / 1e3, 2),
            "labels_pct": {lab: round(100 * float((L == k).mean()), 1) for k, lab in enumerate(LABELS)},
            "snapped_ends": J.get("snapped_ends"), "cad_cv_s": round(t_cad, 2),
            "directions": len(J.get("directions_deg", [])), "perpendicular_pairs": J.get("perpendicular_pairs"),
            "virtual_lines": len(J.get("virtual_lines", [])), "gaps": J.get("gaps")}


def main():
    out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
    rows = []
    for arg in sys.argv[2:]:
        name, rest = arg.split("=", 1)
        scans, traj = rest.split(":", 1)
        rows.append(one(out, name, scans, traj))
        print(json.dumps(rows[-1]))
    (out / "summary.json").write_text(json.dumps(rows, indent=1))
    with open(out / "summary.md", "w") as f:
        f.write("| run | point map | CAD map | size ratio | labels: structure / clutter / transient / other | cad_cv |\n|---|---|---|---|---|---|\n")
        for r in rows:
            lp = r["labels_pct"]
            f.write(f"| {r['name']} | {r['points']:,} points, {r['points_MB']} MB | {r['walls']} walls, {r['wall_length_m']} m, {r['cad_kB']} kB | "
                    f"{r['points_MB'] * 1e3 / max(r['cad_kB'], 1e-9):.0f}x | {lp['structure']} / {lp['clutter']} / {lp['transient']} / {lp['other']} % | {r['cad_cv_s']} s |\n")
    print((out / "summary.md").read_text())


if __name__ == "__main__":
    main()
