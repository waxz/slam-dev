"""Ground truth for every loop event of a run, and pairing rules for the big ones replayed on the logged sequence.

    loop_truth.py <events.jsonl> <reference.tum> [--t0 a --t1 b]

A match says where query keyframe i lies in the frame of the matched submap's origin (scan oi): z = inv(O) q. The
reference trajectory gives the same relative pose: inv(R[oi]) R[i]. The difference, in the origin's frame, rotated into
the match's own axes (across / along the corridor for a corridor match), is the match's error. Correct: across (or both
directions for a normal match) < 0.3 m and heading < 1 deg.

Pairing rules (a big correction is accepted only when a second, independent big match agrees):
  current   agree in position (0.5 m) and heading (3 deg), held candidates only
  info      agree only in the directions each match constrains: across + heading for corridor matches (along ignored),
            position + heading otherwise
  info+     as info, and corridor matches too big to keep ("degen_big") and neighbourhood-rejected ones may pair
"""
import json
import sys

import numpy as np

sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[2] / "scripts"))
import eval_relations as ER  # noqa: E402

ev_path, ref_path = sys.argv[1], sys.argv[2]
args = sys.argv[3:]
T0 = float(args[args.index("--t0") + 1]) if "--t0" in args else -1e18
T1 = float(args[args.index("--t1") + 1]) if "--t1" in args else 1e18
wrap = lambda a: (a + np.pi) % (2 * np.pi) - np.pi  # noqa: E731


def comp(a, b):
    c, s = np.cos(a[2]), np.sin(a[2])
    return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2])])


def inv(a):
    c, s = np.cos(a[2]), np.sin(a[2])
    return np.array([-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]])


_, Ref = ER.load_tum(ref_path)
t0 = None
L = []
bad = 0
for line in open(ev_path):
    try:
        e = json.loads(line)
    except ValueError:  # a torn line (a run still writing)
        bad += 1
        continue
    if e["e"] == "start":
        t0 = e["t0"]
    if e["e"] == "loop" and "oi" in e:
        e["tt"] = e["t"] - t0
        L.append(e)
print(f"{len(L)} loop events with origin scans")

rows = []
for n, e in enumerate(L):
    O, q, p = np.array(e["o"]), np.array(e["q"]), np.array(e["p"])
    zm = comp(inv(O), q)
    zr = comp(inv(Ref[e["oi"]]), Ref[e["i"]])
    d = comp(inv(zr), zm)  # the match's error, in the reference keyframe's frame ~ the origin's frame rotated
    err_xy = np.array([zm[0] - zr[0], zm[1] - zr[1]])  # in the origin's frame
    ax = e.get("ax", 0.0) if e.get("dg") else None
    if ax is not None:
        u = np.array([np.cos(ax), np.sin(ax)])
        along, across = float(err_xy @ u), float(err_xy @ np.array([-u[1], u[0]]))
    else:
        along, across = None, float(np.hypot(*err_xy))
    eth = float(np.degrees(wrap(zm[2] - zr[2])))
    ok = abs(across) < 0.3 and abs(eth) < 1.0
    corr = float(np.hypot(q[0] - p[0], q[1] - p[1]))
    D = comp(q, inv(p))  # the global correction: D p = q
    rows.append(dict(n=n, k=e["k"], src=e["src"], i=e["i"], t=e["tt"], sm=e["sm"], ok=ok, across=across, along=along,
                     eth=eth, corr=corr, cth=float(np.degrees(wrap(q[2] - p[2]))), D=D, p=p, dg=bool(e.get("dg")),
                     ax=ax, O=O))

sel = [r for r in rows if T0 <= r["t"] <= T1]
print(f"\n=== events {T0 if T0 > -1e17 else 0:.0f}-{T1 if T1 < 1e17 else 'end'} s: correctness by outcome (correct: "
      f"across < 0.3 m, heading < 1 deg) ===")
for k in ("ok", "degen", "held", "big", "nb", "degen_big"):
    R = [r for r in sel if r["k"] == k]
    if R:
        print(f"  {k:9s} {len(R):5d}  correct {sum(r['ok'] for r in R):5d} ({100 * np.mean([r['ok'] for r in R]):5.1f}%)"
              f"  correction median {np.median([r['corr'] for r in R]):6.2f} m")

big = [r for r in sel if r["k"] in ("held", "big", "nb", "degen_big")]
print("\n=== the big candidates (held, big, nb, degen_big) ===")
print("     t s  kind      src      scan    sm  corr m  corr°  | correct? across m  along m  heading° | corridor")
for r in big:
    al = "" if r["along"] is None else f"{r['along']:8.2f}"
    print(f"{r['t']:8.1f}  {r['k']:9s} {r['src']:8s} {r['i']:6d} {r['sm']:5d} {r['corr']:6.2f} {r['cth']:6.2f}  |"
          f"   {'YES' if r['ok'] else 'no ':3s}  {r['across']:7.2f} {al:>8s} {r['eth']:8.2f} | {'yes' if r['dg'] else ''}")


def agree(a, b, rule):
    """Do two big candidates agree? Both corrections applied to the later keyframe's pose, compared."""
    later = a if a["t"] >= b["t"] else b
    KP = later["p"]
    a1, a2 = comp(a["D"], KP), comp(b["D"], KP)
    dth = abs(np.degrees(wrap(a1[2] - a2[2])))
    dxy = a1[:2] - a2[:2]
    if rule == "current":
        return np.hypot(*dxy) <= 0.5 and dth <= 3.0
    # information: drop the along-corridor direction of any corridor match (in world frame: origin heading + axis)
    for r in (a, b):
        if r["dg"]:
            w = r["O"][2] + r["ax"]
            u = np.array([np.cos(w), np.sin(w)])
            dxy = dxy - (dxy @ u) * u
    return np.hypot(*dxy) <= 0.5 and dth <= 3.0


def independent(a, b):
    return abs(a["sm"] - b["sm"]) >= 2 or abs(a["t"] - b["t"]) > 3.0


print("\n=== pairing rules replayed (window: the earlier candidate waits up to 120 s) ===")
for rule, pool in (("current", ("held", "big")), ("info", ("held", "big")), ("info+", ("held", "big", "nb", "degen_big"))):
    C = [r for r in big if r["k"] in pool]
    conf, first = [], {}
    waiting = []
    for r in C:
        hit = None
        for h in waiting:
            if r["t"] - h["t"] <= 120 and independent(r, h) and agree(r, h, rule):
                hit = h
                break
        if hit is not None:
            conf.append((hit, r))
            waiting.remove(hit)
        else:
            waiting.append(r)
        waiting = [h for h in waiting if r["t"] - h["t"] <= 120]
    tp = sum(1 for a, b in conf if a["ok"] and b["ok"])
    fp = len(conf) - tp
    # delay: from each correct candidate to the first confirmation after it
    delays = []
    for r in C:
        if r["ok"]:
            later = [b["t"] for a, b in conf if b["t"] >= r["t"]]
            delays.append(min(later) - r["t"] if later else np.inf)
    fin = [d for d in delays if np.isfinite(d)]
    print(f"  {rule:8s} candidates {len(C):4d} (correct {sum(r['ok'] for r in C):4d}) | confirmed pairs {len(conf):3d}: "
          f"both correct {tp:3d}, with a wrong one {fp:3d} | correct candidates never confirmed within the run: "
          f"{sum(1 for d in delays if not np.isfinite(d))}, median wait {np.median(fin) if fin else float('nan'):.0f} s")
    for a, b in conf:
        if not (a["ok"] and b["ok"]):
            print(f"      WRONG pair: {a['t']:.0f} s ({a['k']}, across {a['across']:.2f} m, {a['eth']:.1f} deg) + {b['t']:.0f} s"
                  f" ({b['k']}, across {b['across']:.2f} m, {b['eth']:.1f} deg)")
