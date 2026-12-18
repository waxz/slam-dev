"""The quick test: mit-killian with and without corridor matches (--lc-degenerate), on the same build."""
import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[2] / "scripts"))
sys.path.insert(0, str(Path(__file__).parent))
import eval_relations as ER  # noqa: E402
import map_quality as MQ  # noqa: E402
from map_verify import load_tum  # noqa: E402
from score import errs  # noqa: E402

O = Path(__file__).parent
D = Path("/mnt/disk-1/datasets/freiburg/mit-killian")
REL = "/mnt/disk-1/datasets/freiburg/raw/mit-killian.relations"
RUNS = [("fefix_live", "A + front-end fixes", "#d97706"), ("qa_adaptive", "A: adaptive", "#257de0"), ("qb_degenerate", "B: adaptive + corridor matches", "#f47230"),
        ("qd_side", "D: adaptive + free side", "#00a884"),
        ("qc_degen_side", "C: adaptive + corridor matches + free side", "#9b59b6")]
R = np.loadtxt(REL, ndmin=2)
with np.load(D / "data.npz") as z:
    d = {k: z[k] for k in ("t", "scans", "angles", "beam_time")}
t0 = d["t"][0]


def pass3(tum):
    te, E = ER.load_tum(tum)

    def idx(tq):
        k = np.clip(np.searchsorted(te, tq), 1, len(te) - 1)
        return np.where(np.abs(te[k - 1] - tq) < np.abs(te[k] - tq), k - 1, k)

    lo, hi = np.minimum(R[:, 0], R[:, 1]) - t0, np.maximum(R[:, 0], R[:, 1]) - t0
    S = R[(hi > 6704) & (hi < 7198) & (lo < 5740) & (hi - lo > 10)]
    r = ER.rel(E, idx(S[:, 0]), idx(S[:, 1]))
    c, s = np.cos(S[:, 7]), np.sin(S[:, 7])
    dx, dy = r[:, 0] - S[:, 2], r[:, 1] - S[:, 3]
    return np.hypot(c * dx + s * dy, -s * dx + c * dy)


runs = [(t, lab, col) for t, lab, col in RUNS if (O / f"mit-killian_{t}.tum").exists() and (O / f"mit-killian_{t}.tum").stat().st_size]
for tag, lab, _ in runs:
    f = O / f"mit-killian_{tag}.tum"
    et, er, lng = errs(REL, f)
    p3 = pass3(f)
    try:
        st = json.loads((O / f"mit-killian_{tag}.json").read_text())
    except (OSError, ValueError):
        st = {}
    g = lambda k: st.get(k, "-")  # noqa: E731
    print(f"{lab:34s} mean {et.mean()*100:5.1f} cm {er.mean():4.2f}° | revisits within 1 m {np.mean(et[lng] <= 1)*100:5.1f}%, "
          f"p99 {np.percentile(et[lng], 99)*100:6.1f} cm, max {et[lng].max()*100:6.1f} cm | pass 3 vs earlier: mean "
          f"{p3.mean()*100:6.1f} cm, max {p3.max()*100:6.1f} cm | loops {g('loops')} degen kept {g('degen_kept')} "
          f"ridges {g('ridge_kept')} degen too big {g('rej_degen_big')} rej ambiguous {g('rej_ambiguous')} "
          f"rej degenerate {g('rej_degenerate')} | loop {g('loop_s')} s opt {g('opt_s')} s")

# maps: whole, and the bottom-left region the user marked
fig, axs = plt.subplots(2, len(runs), figsize=(6.2 * len(runs), 10.5), squeeze=False)
rng = np.random.default_rng(0)
for k, (tag, lab, col) in enumerate(runs):
    T = load_tum(O / f"mit-killian_{tag}.tum")
    P = MQ.build_map(d, T, 4, 20.0, None)
    et, er, lng = errs(REL, O / f"mit-killian_{tag}.tum")
    for row, box in ((0, None), (1, (-225, -90, 10, 135))):
        ax = axs[row, k]
        Q = P if box is None else P[(P[:, 0] > box[0]) & (P[:, 0] < box[1]) & (P[:, 1] > box[2]) & (P[:, 1] < box[3])]
        Q = Q if len(Q) < 700_000 else Q[rng.choice(len(Q), 700_000, replace=False)]
        ax.scatter(Q[:, 0], Q[:, 1], s=0.03 if box is None else 0.06, color="#191919", alpha=0.45, lw=0, rasterized=True)
        ax.plot(T[:, 1], T[:, 2], color=col, lw=0.6)
        if box is not None:
            ax.set_xlim(box[0], box[1])
            ax.set_ylim(box[2], box[3])
        ax.set_aspect("equal")
        ax.tick_params(labelsize=6, colors="#666666")
        ax.set_title((f"{lab}\nrelations {et.mean()*100:.1f} cm · revisits within 1 m {np.mean(et[lng] <= 1)*100:.0f}% · "
                      f"pass 3 {pass3(O / f'mit-killian_{tag}.tum').mean()*100:.0f} cm") if box is None else
                     f"{lab}: the bottom-left region (the doubled corridor)", fontsize=8.5, loc="left")
fig.tight_layout()
fig.savefig(O / "killian_quicktest.png", dpi=115)
print("wrote", O / "killian_quicktest.png")
