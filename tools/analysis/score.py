import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[2] / "scripts"))
import eval_relations as ER  # noqa: E402

O = Path("work/adapt")
D = Path("/mnt/disk-1/datasets/freiburg")


def errs(rel, tum):
    R = np.loadtxt(rel, ndmin=2)
    te, E = ER.load_tum(tum)

    def idx(tq):
        k = np.clip(np.searchsorted(te, tq), 1, len(te) - 1)
        return np.where(np.abs(te[k - 1] - tq) < np.abs(te[k] - tq), k - 1, k)

    r = ER.rel(E, idx(R[:, 0]), idx(R[:, 1]))
    c, s = np.cos(R[:, 7]), np.sin(R[:, 7])
    dx, dy = r[:, 0] - R[:, 2], r[:, 1] - R[:, 3]
    et = np.hypot(c * dx + s * dy, -s * dx + c * dy)
    er = np.degrees(np.abs(ER.wrap(r[:, 2] - R[:, 7])))
    return et, er, np.abs(R[:, 1] - R[:, 0]) > 10


def main():
  for n in ("intel", "fr079", "aces", "mit-csail", "mit-killian"):
      for tag in ("default", "adaptive", "repaired_default", "repaired_adaptive"):
          f = O / f"{n}_{tag}.tum"
          if not f.exists() or f.stat().st_size == 0:
              continue
          et, er, lng = errs(D / "raw" / f"{n}.relations", f)
          try:
              st = json.loads((O / f"{n}_{tag}.json").read_text())
          except (OSError, ValueError):
              st = {}
          g = lambda k, d="-": st.get(k, d)  # noqa: E731
          print(f"{n:12s} {tag:18s} mean {et.mean()*100:7.1f} cm {er.mean():5.2f}° | short {et[~lng].mean()*100:5.1f} cm | "
                f"revisits {et[lng].mean()*100:7.1f} cm, within 1 m {np.mean(et[lng] <= 1)*100:5.1f}% | loops {g('loops')} "
                f"cand r/o/p {g('cand_radius')}/{g('cand_overlap')}/{g('cand_place')} places {g('places')} "
                f"wide {g('wide_checks')} big held/ok/exp {g('big_held')}/{g('big_confirmed')}/{g('big_expired')} "
                f"max big {g('max_big_t')} m {g('max_big_r_deg')}° win {g('max_win_t')} m {g('max_win_r_deg')}° | "
                f"loop {g('loop_s')} s opt {g('opt_s')} s")


if __name__ == "__main__":
    main()
