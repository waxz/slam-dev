#!/usr/bin/env python3
"""Root-cause analysis of lidar-inertial estimates: one case file in, a report out (docs/diagnosis.md).

    python lio/tools/analyze.py CASE.json --out DIR [--data DATA_DIR] [--refresh]

A case is one recording (with ground truth), the estimates made on it (eval_ref.py output folders: every run, the
configuration used), and control recordings where things work. The stages, each one a section of DIR/report.md:

  0 error gap     first, before anything is explained: each estimate's distance to the best one (and to its published
                  value when the case gives "reference_ate_m"), against the runs' own spread. A gap inside the noise is
                  not a failure and is not diagnosed.
  1 audit         the recording's own health (timing, IMU, clocks and IMU rotation from the lidar's motion), next to the
                  controls'. A data fault here outranks every estimator finding.
  2 accuracy      each estimate's ATE over its runs (spread = non-determinism), and a status: ok, degraded, failed,
                  diverged (against the best estimate on the recording and the path length).
  3 localise      each failing estimate: the error component that fails (horizontal, vertical, heading, tilt), from when,
                  in which intervals.
  4 describe      every frame, without any estimator: ranges, planar points, how much each direction is constrained;
                  motion and IMU from the ground truth and the IMU; the front end's own counts when it records them.
                  The same for the controls: what is normal.
  5 attribute     for each failing component, the descriptors that differ most between the failing windows and the rest
                  (standardised difference), with where the controls lie. A descriptor ranked high for estimators of
                  different design is a property of the scene.
  6 config vs data  each estimate's effective configuration checked against what the data measured: range cut-offs
                  against the scene's ranges, matching resolution against the scene's scale, configured clock offset and
                  extrinsic rotation against the audit.
  7 differential  pairs of estimates of one system that differ in a few configuration keys and a lot in outcome: the
                  change is evidence for (or against) a cause.
  8 conclusion    candidate causes, each with its mechanism (a rule table), the knobs that act on it, its evidence
                  (5, 6, 7) and a confidence: suspected, supported, confirmed (a differential pair that acted on it).

The case file (paths relative to "data", or --data):
  {"name": "stairs", "data": "/path", "recording": "stairs.lid", "gt": "ground_truth/gt.csv",
   "controls": [{"name": "quad-easy", "recording": "quad-easy.lid", "gt": "ground_truth/gt-q.csv"}],
   "estimates": [{"name": "GLIM GPU, stock", "dir": "eval/odomcmp/stairs_glim_gpu"}, ...]}
Each estimate "dir" is an eval_ref.py output (result.json; run<k>/ or the trajectory at the top level).
"""
from __future__ import annotations

import argparse
import glob
import itertools
import json
import re
import shlex
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ate  # noqa: E402
import diagnose  # noqa: E402
import lid  # noqa: E402

TRAJ = {"fastlio": "traj.tum", "glim": "dump/traj_imu.txt", "glim_odom": "odom_marg.txt", "l3d": "traj_front.tum"}
FAMILY = {"fastlio": "FAST-LIO2", "glim": "GLIM", "glim_odom": "GLIM", "l3d": "lidar3d_slam"}

# ---------------------------------------------------------------- the rule table: descriptor -> mechanism, knobs
# knobs: configuration keys (flattened, as effective_config() names them) that act on the mechanism; a differential pair
# that changed one of them and changed the outcome confirms (or refutes) the candidate.
RULES = {
    "vertical_info_share": {
        "mechanism": "the scene constrains height weakly: the surfaces seen are mostly vertical, and horizontal "
                     "structures (steps, floors) are few or smaller than the matching resolution",
        "low_is_bad": True,
        "knobs": {"lidar3d_slam": ["pre.voxel", "map.voxel", "map.res", "map.nearby", "match.planarity"],
                  "GLIM": ["odometry_estimation.voxel_resolution", "odometry_estimation.voxel_resolution_dmin",
                           "odometry_estimation.voxel_resolution_dmax", "odometry_estimation.voxel_resolution_max",
                           "preprocess.downsample_resolution"],
                  "FAST-LIO2": ["filter_size_surf", "filter_size_map", "point_filter_num"]}},
    "weak_strong_ratio": {
        "mechanism": "geometric degeneracy: one direction is far less constrained than the others",
        "low_is_bad": True,
        "knobs": {"lidar3d_slam": ["pre.voxel", "map.voxel", "map.res", "match.degen_remap"],
                  "GLIM": ["odometry_estimation.voxel_resolution", "odometry_estimation.voxel_resolution_dmin",
                           "odometry_estimation.voxel_resolution_dmax", "preprocess.downsample_resolution"],
                  "FAST-LIO2": ["filter_size_surf", "filter_size_map"]}},
    "planar_points": {
        "mechanism": "few planar surfaces in view: a small or cluttered space",
        "low_is_bad": True,
        "knobs": {"lidar3d_slam": ["pre.voxel", "pre.rmax", "match.planarity"],
                  "GLIM": ["preprocess.downsample_resolution", "preprocess.random_downsample_target",
                           "preprocess.distance_near_thresh"],
                  "FAST-LIO2": ["preprocess.blind", "point_filter_num", "filter_size_surf"]}},
    "median_range_m": {
        "mechanism": "a small space: short ranges, where range cut-offs and coarse resolutions remove most structure",
        "low_is_bad": True,
        "knobs": {"lidar3d_slam": ["pre.voxel", "pre.rmax", "map.voxel"],
                  "GLIM": ["preprocess.distance_near_thresh", "odometry_estimation.voxel_resolution",
                           "odometry_estimation.voxel_resolution_dmin"],
                  "FAST-LIO2": ["preprocess.blind", "filter_size_surf", "filter_size_map"]}},
    "frontend_effective": {
        "mechanism": "the front end matched few points: its input filters, or its map, leave it starved",
        "low_is_bad": True,
        "knobs": {"FAST-LIO2": ["preprocess.blind", "point_filter_num", "filter_size_surf", "filter_size_map"]}},
    "frontend_points_in": {
        "mechanism": "few points pass the front end's input filters",
        "low_is_bad": True,
        "knobs": {"FAST-LIO2": ["preprocess.blind", "point_filter_num"]}},
    "frontend_points_down": {
        "mechanism": "few points left after the front end's downsampling",
        "low_is_bad": True,
        "knobs": {"FAST-LIO2": ["filter_size_surf", "point_filter_num"]}},
    "frontend_res_mean": {
        "mechanism": "the front end accepted matches that fit the map worse than usual (residual up): a poor match is "
                     "trusted, so a wrong local minimum is kept",
        "low_is_bad": False,
        "knobs": {"lidar3d_slam": ["rescue_deg", "rescue_q", "rescue_t", "match.max_iter", "match.d0", "match.d1", "match.d2"]}},
    "frontend_iters": {
        "mechanism": "the matcher needed many iterations: the prediction was far from the fit",
        "low_is_bad": False,
        "knobs": {"lidar3d_slam": ["rescue_deg", "rescue_q", "odometry", "odo.bias_gain", "match.max_iter"]}},
    "turn_rate_deg_s": {
        "mechanism": "fast rotation: de-skewing, the IMU-lidar time offset and the lever arm matter most here",
        "low_is_bad": False,
        "knobs": {"lidar3d_slam": ["rescue_deg", "rescue_q", "turn_tau", "desk.ref", "deskewer", "odo.bias_gain", "odometry"],
                  "GLIM": ["args.imu_offset", "sensors.T_lidar_imu"],
                  "FAST-LIO2": ["common.time_offset_lidar_to_imu", "mapping.extrinsic_T", "mapping.extrinsic_R"]}},
    "imu_jolt_m_s2": {
        "mechanism": "impacts on the IMU: its noise model (or saturation) matters",
        "low_is_bad": False,
        "knobs": {"lidar3d_slam": ["rescue_deg", "rescue_q", "odo.bias_gain", "odometry"],
                  "GLIM": ["sensors.imu_acc_noise", "sensors.imu_gyro_noise"], "FAST-LIO2": ["mapping.acc_cov", "mapping.gyr_cov"]}},
    "vertical_speed_m_s": {
        "mechanism": "vertical motion (stairs, ramps, lifts): height must be observable while it changes",
        "low_is_bad": False, "knobs": {}},
    "speed_m_s": {"mechanism": "fast translation", "low_is_bad": False, "knobs": {"lidar3d_slam": ["rescue_deg", "rescue_q", "odometry"]}},
}
for _x in diagnose.RANGE_SHARES:
    RULES[f"share_within_{_x:g}m"] = {"mechanism": f"many returns within {_x:g} m: a near-range scene",
                                      "low_is_bad": False,
                                      "knobs": {"GLIM": ["preprocess.distance_near_thresh"], "FAST-LIO2": ["preprocess.blind"]}}


# ---------------------------------------------------------------- configuration
def _strip_json_comments(s):
    s = re.sub(r"/\*.*?\*/", "", s, flags=re.S)
    return "\n".join(re.sub(r"(^|[^:\"])//.*$", r"\1", line) for line in s.splitlines())


def _flatten(d, prefix=""):
    out = {}
    for k, v in d.items():
        key = f"{prefix}{k}"
        if isinstance(v, dict):
            out.update(_flatten(v, key + "."))
        else:
            out[key] = v
    return out


def effective_config(res, est_dir, meta):
    """the configuration a run actually used, flattened (keys as in RULES), plus normalised values:
    imu_time_offset (s added to the IMU stamps), range_min (m), T_imu_lidar_t (lidar in IMU), resolution(d)"""
    kind, cfg_path = res.get("kind", "fastlio"), res.get("config")
    args = shlex.split(res.get("fe_args") or "")
    flat = {}
    if kind == "l3d":  # lidar3d_slam (l3d_eval.py): the --set key=value list, numbers as numbers
        for kv in res.get("set", []):
            k, _, v = kv.partition("=")
            try:
                flat[k] = float(v)
            except ValueError:
                flat[k] = v
        T = np.asarray(meta["extrinsics"]["T_imu_lidar"], float).reshape(4, 4)
        flat["_T_imu_lidar_t"], flat["_T_imu_lidar_R"] = T[:3, 3].tolist(), T[:3, :3].tolist()
        flat["_imu_time_offset"] = 0.0
        flat["_range_min"] = float(flat.get("pre.rmin", 0.0))
        flat["_resolution_at"] = {"kind": "fixed", "value": float(flat.get("pre.voxel", 0.3))}
    elif kind == "fastlio":
        import yaml

        flat = _flatten(yaml.safe_load(Path(cfg_path).expanduser().read_text()))
        off = float(flat.get("common.time_offset_lidar_to_imu", 0.0) or 0.0)
        flat["_imu_time_offset"] = -off  # FAST-LIO2 subtracts it from every IMU stamp
        if "--extrinsic" in args and args[args.index("--extrinsic") + 1] == "config":
            t = flat.get("mapping.extrinsic_T", [0, 0, 0])
            R = np.asarray(flat.get("mapping.extrinsic_R", np.eye(3).ravel().tolist()), float).reshape(3, 3)
        else:  # lio_ref's default: the recording's extrinsic
            T = np.asarray(meta["extrinsics"]["T_imu_lidar"], float).reshape(4, 4)
            t, R = T[:3, 3].tolist(), T[:3, :3]
            flat["mapping.extrinsic_T"] = [round(x, 6) for x in t]
        flat["_T_imu_lidar_t"], flat["_T_imu_lidar_R"] = list(map(float, t)), R.tolist()
        flat["_range_min"] = float(flat.get("preprocess.blind", 0.0))
        fs = float(flat.get("filter_size_surf", 0.5))
        flat["_resolution_at"] = {"kind": "fixed", "value": fs}
    else:
        runs = sorted(glob.glob(str(est_dir / "run*" / "config"))) or [str(est_dir / "config")]
        cdir = Path(runs[0]) if Path(runs[0]).exists() else Path(cfg_path).expanduser()
        top = json.loads(_strip_json_comments((cdir / "config.json").read_text())).get("global", {})
        for role in ("config_sensors", "config_preprocess", "config_odometry", "config_sub_mapping", "config_global_mapping"):
            f = cdir / top.get(role, f"{role}.json")
            if f.exists():
                flat.update(_flatten(json.loads(_strip_json_comments(f.read_text()))))
        off = float(args[args.index("--imu-offset") + 1]) if "--imu-offset" in args else 0.0
        flat["args.imu_offset"] = off
        flat["_imu_time_offset"] = off
        tl = flat.get("sensors.T_lidar_imu", [0, 0, 0, 0, 0, 0, 1])
        q = np.asarray(tl[3:7], float)
        x, y, z, w = q / np.linalg.norm(q)
        R_li = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                         [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                         [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        R_il = R_li.T
        flat["_T_imu_lidar_t"] = (-(R_il @ np.asarray(tl[:3], float))).tolist()
        flat["_T_imu_lidar_R"] = R_il.tolist()
        flat["_range_min"] = float(flat.get("preprocess.distance_near_thresh", 0.0))
        if kind in ("glim", "glim_odom") and "odometry_estimation.voxel_resolution" in flat:
            r0 = float(flat["odometry_estimation.voxel_resolution"])
            flat["_resolution_at"] = {"kind": "adaptive", "min": r0,
                                     "max": float(flat.get("odometry_estimation.voxel_resolution_max", r0)),
                                     "dmin": float(flat.get("odometry_estimation.voxel_resolution_dmin", 4.0)),
                                     "dmax": float(flat.get("odometry_estimation.voxel_resolution_dmax", 12.0))}
    flat["_args"] = args
    return flat


def resolution(spec, d):
    if not spec:
        return np.nan
    if spec["kind"] == "fixed":
        return spec["value"]
    p = np.clip((d - spec["dmin"]) / max(spec["dmax"] - spec["dmin"], 1e-9), 0, 1)
    return spec["min"] + p * (spec["max"] - spec["min"])


def config_diff(a, b):
    """the keys that differ; a module swapped (its so_name differs) is one change, its own keys left out"""
    keys = sorted(k for k in set(a) | set(b) if not k.startswith("_"))
    swapped = {k.rsplit(".", 1)[0] for k in keys if k.endswith(".so_name") and a.get(k) != b.get(k)}
    out = {}
    for k in keys:
        mod = k.rsplit(".", 1)[0] if "." in k else ""
        if mod in swapped and not k.endswith(".so_name"):
            continue
        va, vb = a.get(k), b.get(k)
        if isinstance(va, float) and isinstance(vb, float) and abs(va - vb) < 1e-9:
            continue
        if va != vb:
            out[k] = (va, vb)
    return out


# ---------------------------------------------------------------- stages
def load_estimate(e, data):
    d = (data / e["dir"]) if not Path(e["dir"]).is_absolute() else Path(e["dir"])
    res = json.loads((d / "result.json").read_text())
    kind = res.get("kind", "fastlio")
    traj = e.get("traj") or TRAJ[kind]
    runs = sorted(glob.glob(str(d / "run*" / traj))) or [str(d / traj)]
    states = [str(Path(r).parent / "state.csv") for r in runs if (Path(r).parent / "state.csv").exists()]
    return {"name": e["name"], "dir": d, "res": res, "kind": kind, "family": FAMILY[kind], "runs": runs, "states": states,
            "reference_ate_m": e.get("reference_ate_m")}


def scene_cached(rec, gt, cache):
    if cache.exists():
        z = np.load(cache)
        if list(z["names"]) and "share_within_1m" in list(z["names"]):
            return z["S"], list(z["names"])
    return diagnose.scene(argparse.Namespace(rec=str(rec), gt=str(gt), traj=None, every=5, out=str(cache)), quiet=True)


def audit_cached(rec, gt, cache):
    if cache.exists():
        return json.loads(cache.read_text())
    r = diagnose.audit(argparse.Namespace(rec=str(rec), gt=str(gt), pairs=300, inject_imu_shift=0.0, inject_gyro_rot=0.0, quiet=True))
    cache.write_text(json.dumps(r, indent=1))
    return r


def status_of(ate_m, best, path_len):
    if ate_m > 0.2 * path_len:
        return "diverged"
    if ate_m > 3 * best and ate_m > 0.1:
        return "failed"
    if ate_m > 1.5 * best and ate_m > 0.03:
        return "degraded"
    return "ok"


def error_gap(ests, noise_floor=0.03, min_ratio=1.1):
    """The error gap, before any diagnosis: how far is each estimate from the best one on this recording (and from its
    published value, when the case gives one as "reference_ate_m"), measured against the runs' own spread.

    A gap is *significant* when the estimate's best run is worse than the best estimate's worst run by more than the
    noise floor (the larger spread of the two, at least `noise_floor` of the best ATE) and the ratio exceeds
    `min_ratio`. Anything else is non-determinism or protocol, not a finding: nothing to diagnose."""
    best = min(ests, key=lambda e: e["ate_mean"])
    b_spread = max(best["ate_runs"]) - min(best["ate_runs"])
    for e in ests:
        spread = max(e["ate_runs"]) - min(e["ate_runs"])
        floor = max(spread, b_spread, noise_floor * best["ate_mean"])
        gap = min(e["ate_runs"]) - max(best["ate_runs"])
        ratio = e["ate_mean"] / best["ate_mean"] if best["ate_mean"] > 0 else float("inf")
        g = {"best": best["name"], "gap_m": e["ate_mean"] - best["ate_mean"], "ratio": ratio, "spread_m": spread,
             "noise_floor_m": floor, "gap_in_floors": (e["ate_mean"] - best["ate_mean"]) / floor if floor > 0 else float("inf"),
             "significant": e is not best and gap > floor and ratio > min_ratio}
        ref = e.get("reference_ate_m")
        if ref:
            g["reference_ate_m"] = ref
            g["vs_reference"] = e["ate_mean"] / ref
            g["reproduces_reference"] = abs(e["ate_mean"] - ref) <= max(spread, 0.1 * ref)
        e["gap"] = g
    return best


def window_descriptors(t, S, snames, gt, imu, states):
    desc = {n: np.interp(t, S[:, 0], S[:, k]) for k, n in enumerate(snames) if k}
    desc.update(diagnose.motion(gt, *imu, t))
    if states:
        st = np.genfromtxt(states[0], delimiter=",", names=True)
        for col in ("points_in", "points_down", "effective", "res_mean", "iters"):
            if col in st.dtype.names:
                desc[f"frontend_{col}"] = np.interp(t, st["stamp"], st[col])
    return desc


FLOORS = {"horizontal_m": 0.05, "vertical_m": 0.05, "heading_deg": 1.0, "tilt_deg": 1.0}


def localise_and_attribute(est_runs, gt, S, snames, imu, states, win, controls_desc):
    """run 0 localised; components and ranked descriptors (with the controls' median for each descriptor)"""
    E, enames = diagnose.decompose(ate.load(Path(est_runs[0])), gt, win)
    t = E[:, 0]
    desc = window_descriptors(t, S, snames, gt, imu, states)
    calm = t < t[0] + 20
    comps = {}
    for k, cn in enumerate(enames[1:], 1):
        x = E[:, k]
        thr = max(3 * np.median(x[calm]), FLOORS[cn])
        bad = x > thr
        c = {"threshold": float(thr), "share_failing": float(bad.mean()), "max": float(x.max()), "mean": float(x.mean())}
        if bad.any() and not bad.all():
            c["onset_s"] = float(t[np.argmax(bad)] - gt[0][0])
            b = np.flatnonzero(bad)
            cuts = np.flatnonzero(np.diff(t[b]) > 2 * win)
            c["intervals_s"] = [[round(float(t[b[s0]] - gt[0][0]), 1), round(float(t[b[s1]] - gt[0][0]), 1)]
                                for s0, s1 in zip(np.r_[0, cuts + 1], np.r_[cuts, len(b) - 1])][:6]
            ranked = []
            for dn, dv in desc.items():
                ok = np.isfinite(dv)
                if ok.sum() < 10 or not (ok & bad).any() or not (ok & ~bad).any():
                    continue
                va, vb = dv[ok & bad], dv[ok & ~bad]
                eff = (va.mean() - vb.mean()) / (np.sqrt(0.5 * (va.var() + vb.var())) + 1e-12)
                ranked.append({"descriptor": dn, "failing": float(va.mean()), "elsewhere": float(vb.mean()),
                               "controls": controls_desc.get(dn), "effect": float(eff),
                               "corr": float(np.corrcoef(dv[ok], x[ok])[0, 1])})
            ranked.sort(key=lambda r: -abs(r["effect"]))
            c["candidates"] = ranked[:8]
        comps[cn] = c
    # the dominant component: the most failing, weighted by how far over its threshold
    dom = max(comps, key=lambda cn: comps[cn]["share_failing"] * comps[cn]["max"] / comps[cn]["threshold"])
    return {"components": comps, "dominant": dom, "E": E, "enames": enames, "desc": desc}


def control_descriptors(controls, data, out):
    """the controls' medians of every scene and motion descriptor: what normal looks like"""
    med = {}
    for c in controls:
        rec, gtp = data / c["recording"], data / c["gt"]
        S, snames = scene_cached(rec, gtp, out / f"scene_{c['name']}.npz")
        gt = ate.load(gtp)
        L = lid.LidFile(rec)
        imu = diagnose.read_imu(L)
        t = S[:, 0]
        d = {n: S[:, k] for k, n in enumerate(snames) if k}
        d.update(diagnose.motion(gt, *imu, t))
        for k, v in d.items():
            med.setdefault(k, []).append(float(np.nanmedian(v)))
    return {k: float(np.median(v)) for k, v in med.items()}


def config_checks(cfg, family, S, snames, audit, fail_t, win_t):
    """the configuration against the data. fail_t: the failing windows' times (None: whole recording)"""
    out = []
    t = S[:, 0]
    sel = np.ones(len(t), bool)
    if fail_t is not None and len(fail_t):
        sel = np.zeros(len(t), bool)
        for a in fail_t:
            sel |= np.abs(t - a) < win_t
    # range cut-off: the share of returns it removes (interpolated over the recorded shares)
    xs = np.array(diagnose.RANGE_SHARES)
    shares = np.c_[[S[:, snames.index(f"share_within_{x:g}m")] for x in xs]].T
    rmin = cfg.get("_range_min", 0.0)
    if rmin > 0:
        removed = np.array([np.interp(rmin, np.r_[0, xs], np.r_[0, row]) for row in shares])
        r_fail, r_all = float(np.mean(removed[sel])), float(np.mean(removed))
        out.append({"check": "range cut-off", "configured": f"{rmin:g} m",
                    "measured": f"removes {100 * r_fail:.0f} % of returns where it fails ({100 * r_all:.0f} % overall)",
                    "flag": r_fail > 0.5, "keys": ["preprocess.blind", "preprocess.distance_near_thresh"]})
    # matching resolution against the scene's scale
    spec = cfg.get("_resolution_at")
    if spec:
        mr = S[:, snames.index("median_range_m")]
        res = np.array([resolution(spec, d) for d in mr])
        rel = res / np.maximum(mr, 1e-3)
        out.append({"check": "matching resolution / median range",
                    "configured": json.dumps(spec),
                    "measured": f"{np.median(res[sel]):.2f} m at a median range of {np.median(mr[sel]):.2f} m "
                                f"(ratio {np.median(rel[sel]):.2f} where it fails, {np.median(rel):.2f} overall)",
                    "flag": float(np.median(rel[sel])) > 0.15,
                    "keys": ["odometry_estimation.voxel_resolution", "odometry_estimation.voxel_resolution_dmin",
                             "odometry_estimation.voxel_resolution_dmax", "filter_size_surf", "filter_size_map"]})
    # clock: the measured IMU offset (IMU stamps late by o) plus the configured shift leaves o + s
    if audit:
        o = audit["clocks"]["imu_vs_lidar_ms"] / 1e3
        s = cfg.get("_imu_time_offset", 0.0)
        out.append({"check": "IMU clock", "configured": f"IMU stamps shifted by {1e3 * s:+.0f} ms",
                    "measured": f"IMU {1e3 * o:+.0f} ms off the lidar; after the shift {1e3 * (o + s):+.0f} ms",
                    "flag": abs(o + s) > 0.02, "keys": ["args.imu_offset", "common.time_offset_lidar_to_imu"]})
        R_cfg = np.asarray(cfg.get("_T_imu_lidar_R", np.eye(3).tolist()))
        R_meas = np.asarray(diagnose.rot_from_rpy_deg(audit["clocks"]["R_lidar_imu_measured_rpy_deg"])).T
        d = float(np.degrees(np.linalg.norm(diagnose.log_r(R_cfg.T @ R_meas))))
        prec = audit["clocks"].get("R_precision_deg_p95", 2.0)
        out.append({"check": "IMU-lidar rotation", "configured": "from the configuration",
                    "measured": f"{d:.1f}° from the rotation measured from the data (precision {prec:.1f}°)",
                    "flag": d > max(2.0, 2 * prec), "keys": ["mapping.extrinsic_R", "sensors.T_lidar_imu"]})
        out.append({"check": "IMU-lidar translation", "configured": f"lidar at {np.round(cfg.get('_T_imu_lidar_t', [0, 0, 0]), 3).tolist()} m in the IMU",
                    "measured": "not measurable from rotation rates: judged by the differential runs only",
                    "flag": False, "keys": ["mapping.extrinsic_T", "sensors.T_lidar_imu"]})
    return out


def differential(ests):
    """pairs of one system's estimates: the configuration keys that differ, and the outcome"""
    pairs = []
    for a, b in itertools.combinations(ests, 2):
        if a["family"] != b["family"] or a["kind"] != b["kind"]:
            continue
        diff = config_diff(a["cfg"], b["cfg"])
        ratio = b["ate_mean"] / a["ate_mean"]
        if not diff:
            continue
        pairs.append({"a": a["name"], "b": b["name"], "family": a["family"], "changed": diff, "n_changed": len(diff),
                      "ate_a": a["ate_mean"], "ate_b": b["ate_mean"], "ratio": ratio, "status_a": a["status"],
                      "status_b": b["status"], "decisive": len(diff) <= 4 and (ratio > 2 or ratio < 0.5)})
    pairs.sort(key=lambda p: (not p["decisive"], p["n_changed"], -abs(np.log(p["ratio"]))))
    return pairs


def explain_each(ests):
    """for every estimate that is not ok:
    - the nearest better run of the same system (fewest configuration changes, at least 2x better): its difference
      explains this failure relative to it;
    - each configuration flag, tested: the run of the same system that differs only in the flagged keys, if any"""
    out = {}
    for e in ests:
        if e["status"] == "ok":
            continue
        sib = [s for s in ests if s is not e and s["kind"] == e["kind"]]
        better = []
        for s in sib:
            d = config_diff(e["cfg"], s["cfg"])
            if d and s["ate_mean"] < 0.5 * e["ate_mean"]:
                better.append((len(d), s["ate_mean"], s, d))
        r = {"nearest_better": None, "flag_tests": []}
        if better:
            n, _, s, d = min(better, key=lambda x: (x[0], x[1]))
            r["nearest_better"] = {"name": s["name"], "ate": s["ate_mean"], "changes": d}
        for chk in [c for c in e.get("checks", []) if c["flag"]]:
            keys = set(chk["keys"])
            for s in sib:
                d = config_diff(e["cfg"], s["cfg"])
                if d and set(d) <= keys:
                    ratio = s["ate_mean"] / e["ate_mean"]
                    verdict = ("the flagged setting is decisive" if ratio < 0.5 else
                               "the other value is worse" if ratio > 2 else "not what makes it fail")
                    r["flag_tests"].append({"check": chk["check"], "other": s["name"], "ate_other": s["ate_mean"],
                                            "changes": {k: [str(v[0]), str(v[1])] for k, v in d.items()}, "verdict": verdict})
        out[e["name"]] = r
    return out


def big_change(va, vb):
    """is this change of one knob a real intervention (the setting switched on or off, a different module or value, or a
    number changed by a factor of 2 or more), not a fine adjustment of a setting that already acts? Fine adjustments
    are not evidence against a cause: an unchanged outcome between rescue_q 1.5 and 2.0 says nothing about rescue."""
    off = lambda v: v is None or v is False or v == 0 or (isinstance(v, str) and v.lower() in ("none", "off", "0", ""))
    if off(va) != off(vb):
        return True
    if off(va):
        return False
    try:
        a, b = abs(float(va)), abs(float(vb))
        return max(a, b) / max(min(a, b), 1e-12) >= 2.0
    except (TypeError, ValueError):
        return va != vb


def conclude(ests, pairs):
    """candidate causes: (descriptor, mechanism) from the failing estimates' rankings, with their evidence"""
    cands = {}
    for e in ests:
        if e["status"] == "ok" or "loc" not in e:
            continue
        dom = e["loc"]["dominant"]
        for r in e["loc"]["components"][dom].get("candidates", [])[:4]:
            rule = RULES.get(r["descriptor"])
            if not rule or abs(r["effect"]) < 0.5:
                continue
            bad_dir = (r["effect"] < 0) == rule["low_is_bad"]
            if not bad_dir:  # it differs, but in the harmless direction for this mechanism
                continue
            c = cands.setdefault(r["descriptor"], {"descriptor": r["descriptor"], "mechanism": rule["mechanism"],
                                                   "estimates": [], "families": set(), "effects": [], "controls": r.get("controls"),
                                                   "failing_values": [], "config_flags": [], "confirmations": [], "refutations": [],
                                                   "confirm_pairs": set(), "names": set()})
            c["names"].add(e["name"])
            c["estimates"].append(f"{e['name']} ({dom})")
            c["families"].add(e["family"])
            c["effects"].append(r["effect"])
            c["failing_values"].append(r["failing"])
            for chk in e.get("checks", []):
                if chk["flag"]:
                    c["config_flags"].append(f"{e['name']}: {chk['check']}: {chk['measured']}")
    for c in cands.values():
        rule = RULES[c["descriptor"]]
        for p in pairs:
            knobs = set(rule["knobs"].get(p["family"], []))
            touched = [k for k in p["changed"] if k in knobs]
            if not touched or p["n_changed"] > 4:
                continue
            changed_a_lot = p["ratio"] > 2 or p["ratio"] < 0.5
            # orient the pair: worse run -> better run. Evidence is about the failure being explained, so the worse run
            # must be one the cause was seen in, and the change must take it to a better outcome class (3,470 m -> 285 m
            # is still diverged); with other keys changed as well, only a run that is ok afterwards counts.
            worse, better = (p["b"], p["a"]) if p["ratio"] > 1 else (p["a"], p["b"])
            sw, sb = (p["status_b"], p["status_a"]) if p["ratio"] > 1 else (p["status_a"], p["status_b"])
            aw, ab = (p["ate_b"], p["ate_a"]) if p["ratio"] > 1 else (p["ate_a"], p["ate_b"])
            flip = p["ratio"] > 1  # the dict holds (value in a, value in b): the worse run's value comes first
            if changed_a_lot:
                order = ("ok", "degraded", "failed", "diverged")
                if (order.index(sb) >= order.index(sw) or worse not in c["names"]
                        or (len(touched) < p["n_changed"] and sb != "ok")):
                    continue
            no_change = (0.67 < p["ratio"] < 1.5 and len(touched) == p["n_changed"]
                         and all(big_change(*p["changed"][k]) for k in touched))
            if not (changed_a_lot or no_change):
                continue
            more = f" (and {p['n_changed'] - len(touched)} more)" if p["n_changed"] > len(touched) else ""
            if changed_a_lot:  # worse run's setting -> better run's setting
                ch = ", ".join(f"{k} {p['changed'][k][1 if flip else 0]} → {p['changed'][k][0 if flip else 1]}" for k in touched)
                line = f"{p['family']}: {worse} fixed by changing {ch}{more}: ATE {aw:.3g} → {ab:.3g} m"
            else:
                ch = ", ".join(f"{k} {p['changed'][k][0]} → {p['changed'][k][1]}" for k in touched)
                line = f"{p['family']}: {p['a']} → {p['b']}: changed {ch}: ATE {p['ate_a']:.3g} → {p['ate_b']:.3g} m, no change"
            (c["confirmations"] if changed_a_lot else c["refutations"]).append(line)
            if changed_a_lot:
                c["confirm_pairs"].add((p["a"], p["b"]))
        score = np.mean(np.abs(c["effects"])) + 0.5 * (len(c["families"]) - 1) + 0.5 * bool(c["config_flags"]) + \
            1.0 * bool(c["confirmations"]) - 1.0 * bool(c["refutations"])
        c["score"] = float(score)
        c["confidence"] = "confirmed" if c["confirmations"] and not c["refutations"] else \
            "supported" if (len(c["families"]) > 1 or c["config_flags"]) else "suspected"
        c["families"] = sorted(c["families"])
        c["knobs"] = rule["knobs"]
    return sorted(cands.values(), key=lambda c: -c["score"])


def merge_causes(cs):
    """candidates that the same runs confirm, with overlapping knobs, are one cause measured several ways"""
    merged = []
    for c in sorted(cs, key=lambda c: -c["score"]):
        key = c["confirm_pairs"]
        for m in merged:
            mk = m["confirm_pairs"]
            kn_c = {k for v in c["knobs"].values() for k in v}
            kn_m = {k for v in m["knobs"].values() for k in v}
            if key and (key <= mk or mk <= key) and kn_c & kn_m:
                m["also_measured_as"].append(f"`{c['descriptor']}` {np.mean(c['failing_values']):.3g}"
                                             + (f" (controls {c['controls']:.3g})" if c.get("controls") is not None else ""))
                m["config_flags"] = sorted(set(m["config_flags"]) | set(c["config_flags"]))
                break
        else:
            c["also_measured_as"] = []
            merged.append(c)
    return merged


def conclude_by_system(ests, pairs):
    """causes ranked per system (its failing estimates, its own differential pairs); a cause in the top three of
    systems of different design is shared: a property of the scene, not of one estimator"""
    out = {}
    for fam in sorted({e["family"] for e in ests}):
        out[fam] = merge_causes(conclude([e for e in ests if e["family"] == fam], [p for p in pairs if p["family"] == fam]))
    tops = {}
    for fam, cs in out.items():
        for c in cs[:3]:
            tops.setdefault(c["descriptor"], set()).add(fam)
    shared = {d for d, f in tops.items() if len(f) > 1}
    for fam, cs in out.items():
        for c in cs:
            c["shared"] = c["descriptor"] in shared
            if c["shared"]:
                c["score"] += 0.5
                if c["confidence"] == "suspected":
                    c["confidence"] = "supported"
        cs.sort(key=lambda c: -c["score"])
    return out, sorted(shared)


# ---------------------------------------------------------------- figures
def fig_accuracy(ests, path):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    col = {"ok": "#16a34a", "degraded": "#d97706", "failed": "#dc2626", "diverged": "#7f1d1d"}
    fig, ax = plt.subplots(figsize=(10, 0.45 * len(ests) + 1.2))
    for i, e in enumerate(ests):
        ax.barh(i, e["ate_mean"], color=col[e["status"]], alpha=0.8)
        ax.plot(e["ate_runs"], [i] * len(e["ate_runs"]), "k.", ms=4)
    ax.set_yticks(range(len(ests)), [e["name"] for e in ests], fontsize=8)
    ax.set_xscale("log"), ax.set_xlabel("ATE RMSE (m, log); dots: runs"), ax.invert_yaxis()
    from matplotlib.patches import Patch

    ax.legend(handles=[Patch(color=c, alpha=0.8, label=s) for s, c in col.items()], fontsize=8, loc="lower right")
    fig.tight_layout(), fig.savefig(path, dpi=100), plt.close(fig)


def fig_contrast(c, ests, path):
    """a candidate's descriptor: failing windows vs the rest, per failing estimate, and the controls' median"""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    d = c["descriptor"]
    rows = [(e, e["loc"]) for e in ests if "loc" in e and d in e["loc"]["desc"]]
    fig, ax = plt.subplots(figsize=(9.5, 0.5 * len(rows) + 1.4))
    for i, (e, loc) in enumerate(rows):
        dom = loc["dominant"]
        k = loc["enames"].index(dom)
        x = loc["E"][:, k]
        bad = x > loc["components"][dom]["threshold"]
        v = loc["desc"][d]
        ax.boxplot([v[~bad & np.isfinite(v)], v[bad & np.isfinite(v)]], positions=[3 * i, 3 * i + 1],
                   widths=0.7, showfliers=False, orientation="horizontal")
    if c.get("controls") is not None:
        ax.axvline(c["controls"], color="#16a34a", ls="--", lw=1, label="controls' median")
        ax.legend(fontsize=8)
    ax.set_yticks([p for i in range(len(rows)) for p in (3 * i, 3 * i + 1)],
                  [f"{e['name'][:44]}: {lab}" for e, _ in rows for lab in ("elsewhere", "failing")], fontsize=7)
    ax.set_xlabel(d)
    fig.tight_layout(), fig.savefig(path, dpi=100), plt.close(fig)


# ---------------------------------------------------------------- report
def fmt(v):
    if v is None:
        return "–"
    if isinstance(v, float):
        return f"{v:.3g}"
    return str(v)


def write_report(case, out, audit, ctrl_audits, ests, pairs, cands, timing, shared=(), explain=None):
    explain = explain or {}
    L = []
    w = L.append
    w(f"# Root-cause analysis: {case['name']}\n")
    w(f"Recording `{case['recording']}`, ground truth `{case['gt']}`; controls: "
      f"{', '.join(c['name'] for c in case.get('controls', [])) or 'none'}. Made by `lio/tools/analyze.py` in {timing:.0f} s.\n")
    # summary
    w("## Summary\n")
    failing = [e for e in ests if e["status"] != "ok"]
    w(f"- {len(ests)} estimates: " + ", ".join(f"{sum(e['status'] == s for e in ests)} {s}"
                                              for s in ("ok", "degraded", "failed", "diverged") if any(e['status'] == s for e in ests)) + ".")
    sig = [e for e in ests if e["gap"]["significant"]]
    b = ests[0]["gap"]["best"]
    w(f"- **Error gap (checked first):** best is {b} at {min(e['ate_mean'] for e in ests):.3g} m; "
      + (f"{len(sig)} of {len(ests)} estimates are beyond the run-to-run noise (up to "
         f"{max(e['gap']['ratio'] for e in sig):.3g}× the best)." if sig else "no estimate is beyond the run-to-run noise: nothing to diagnose.")
      )
    for e in ests:
        g = e["gap"]
        if "vs_reference" in g and not g["reproduces_reference"]:
            r = g["vs_reference"]
            hint = ("better than published: check that the setting or the protocol is comparable" if r < 0.9 else
                    "a few tens of percent: the protocol (lever arm, alignment, interpolation) is the first suspect" if r < 1.5 else
                    "too large for the protocol: the estimator, its settings or the scene differ from the published run")
            w(f"  - {e['name']}: {e['ate_mean']:.3g} m against the published {g['reference_ate_m']:.3g} m ({r:.2g}×): not reproduced; {hint}.")
    if audit["verdict"] != ["no problem found"]:
        w(f"- **Recording:** {'; '.join(audit['verdict'])}.")
    else:
        w("- **Recording:** no problem found by the audit.")
    if not failing:
        w("- **No failure to explain.**")
    for fam, cs in cands.items():
        if not cs:
            continue
        c = cs[0]
        w(f"- **{fam}: {c['mechanism']}** ({c['confidence']}{', shared with other systems: a property of the scene' if c['shared'] else ''}). "
          f"Measured as `{c['descriptor']}` {np.mean(c['failing_values']):.3g} where it fails" +
          (f" (controls: {c['controls']:.3g})" if c.get("controls") is not None else "") + ".")
        if c["confirmations"]:
            w(f"  - acted on: {c['confirmations'][0]}")
        for c2 in cs[1:3]:
            w(f"  - also: {c2['mechanism']} ({c2['confidence']}; `{c2['descriptor']}`)")
    if shared:
        w(f"- **Shared by systems of different design:** {', '.join(f'`{d}`' for d in shared)}.")
    w("")
    w("![accuracy](accuracy.png)\n")
    # 1 audit
    w("## 1. The recording\n")
    w("| | " + " | ".join([case["name"]] + [c["name"] for c in case.get("controls", [])]) + " |")
    w("|---|" + "---|" * (1 + len(ctrl_audits)))
    A = [audit] + ctrl_audits
    rows = [("frames / IMU", lambda a: f"{a['timing']['frames']} / {a['timing']['imu']}"),
            ("frame gap (ms)", lambda a: "{:.1f}–{:.1f}".format(a["timing"]["frame_gap_ms"][0], a["timing"]["frame_gap_ms"][2])),
            ("IMU dt (ms)", lambda a: "{:.2f}–{:.2f}".format(a["timing"]["imu_dt_ms"][0], a["timing"]["imu_dt_ms"][2])),
            ("IMU at an axis's extreme (samples)", lambda a: str(max(a["imu"]["acc_samples_at_max"] + a["imu"]["gyro_samples_at_max"]))),
            ("IMU vs lidar clock (ms)", lambda a: f"{a['clocks']['imu_vs_lidar_ms']:+.0f} ± {a['clocks'].get('clock_precision_ms_p95', float('nan')):.0f} (corr {a['clocks']['corr']:.2f})"),
            ("IMU rotation vs metadata (°)", lambda a: f"{a['clocks']['R_lidar_imu_measured_deg_from_meta']:.1f} ± {a['clocks'].get('R_precision_deg_p95', float('nan')):.1f}"),
            ("ground truth vs lidar clock (ms)", lambda a: f"{a['clocks'].get('gt_vs_lidar_ms', float('nan')):+.0f}"),
            ("verdict", lambda a: "; ".join(a["verdict"]))]
    for name, f in rows:
        w(f"| {name} | " + " | ".join(f(a) for a in A) + " |")
    w("")
    # 2 accuracy
    w("## 2. Accuracy\n")
    w("The error gap comes first: the distance to the best estimate, in units of the noise (the larger run-to-run spread, "
      "at least 3 % of the best ATE). Inside the noise there is nothing to explain.\n")
    w("| estimate | system | runs | ATE (m): mean | runs | gap to best (m) | ratio | gap / noise | published | status | dominant failure |")
    w("|---|---|---|---|---|---|---|---|---|---|---|")
    for e in ests:
        dom = e["loc"]["dominant"] if "loc" in e else "–"
        g = e["gap"]
        pub = f"{g['reference_ate_m']:.3g} ({g['vs_reference']:.2g}×)" if "vs_reference" in g else "–"
        w(f"| {e['name']} | {e['family']} ({e['kind']}) | {len(e['ate_runs'])} | {e['ate_mean']:.3g} | "
          f"{' / '.join(f'{x:.3g}' for x in e['ate_runs'])} | {g['gap_m']:+.3g} | {g['ratio']:.2g}× | "
          f"{g['gap_in_floors']:.1f}{' **gap**' if g['significant'] else ''} | {pub} | {e['status']} | {dom} |")
    # differences beyond the run-to-run spread, within one system
    sep = []
    for a, b in itertools.combinations(ests, 2):
        if a["kind"] != b["kind"] or len(a["ate_runs"]) < 2 or len(b["ate_runs"]) < 2:
            continue
        lo, hi = (a, b) if a["ate_mean"] < b["ate_mean"] else (b, a)
        if max(lo["ate_runs"]) < min(hi["ate_runs"]) and hi["ate_mean"] < 1.5 * lo["ate_mean"] * 10:
            d = config_diff(hi["cfg"], lo["cfg"])
            if d and hi["status"] == "ok":
                sep.append((lo, hi, d))
    if sep:
        w("\nDifferences beyond the run-to-run spread (no run of one reaches the other), among estimates that are ok:\n")
        for lo, hi, d in sep[:8]:
            w(f"- **{lo['name']}** ({min(lo['ate_runs']):.3g}–{max(lo['ate_runs']):.3g} m) is better than **{hi['name']}** "
              f"({min(hi['ate_runs']):.3g}–{max(hi['ate_runs']):.3g} m); {hi['name']} differs in "
              + "; ".join(f"`{k}` {fmt(v[0])} (vs {fmt(v[1])})" for k, v in list(d.items())[:4]) + (" …" if len(d) > 4 else "") + ".")
    w(f"\nStatus: diverged above 20 % of the path ({ests[0]['path_len']:.0f} m); failed above 3× the best estimate "
      f"({min(e['ate_mean'] for e in ests):.3g} m) and 0.1 m; degraded above 1.5×. The spread over runs is the "
      f"estimate's own non-determinism: a difference smaller than it is not a finding.\n")
    # 3 + 5 localise and attribute
    w("## 3. Where and what fails\n")
    for e in failing:
        if "loc" not in e:
            continue
        w(f"### {e['name']} ({e['status']})\n")
        w("| component | failing windows | max per window | from | intervals (s) |")
        w("|---|---|---|---|---|")
        for cn, c in e["loc"]["components"].items():
            w(f"| {cn}{' **(dominant)**' if cn == e['loc']['dominant'] else ''} | {100 * c['share_failing']:.0f} % | "
              f"{c['max']:.3g} | {fmt(c.get('onset_s'))} | {c.get('intervals_s', '–')} |")
        dom = e["loc"]["components"][e["loc"]["dominant"]]
        if dom.get("candidates"):
            w("\nConditions that differ where it fails (standardised difference; the controls show what is normal):\n")
            w("| descriptor | where it fails | elsewhere | controls | effect | corr |")
            w("|---|---|---|---|---|---|")
            for r in dom["candidates"][:6]:
                w(f"| {r['descriptor']} | {r['failing']:.3g} | {r['elsewhere']:.3g} | {fmt(r['controls'])} | {r['effect']:+.1f} | {r['corr']:+.2f} |")
        w("")
    if any("loc" in e for e in failing):
        w("![timeline](timeline.png)\n")
    # each failing estimate, explained relative to its nearest better sibling
    w("## 3b. Each failure, against its nearest better run\n")
    w("| estimate | ATE (m) | nearest better run of the same system | what differs | flags tested |")
    w("|---|---|---|---|---|")
    for e in ests:
        x = explain.get(e["name"])
        if x is None:
            continue
        nb = x["nearest_better"]
        nb_s = f"{nb['name']} ({nb['ate']:.3g})" if nb else "none (its best run)"
        ch = "; ".join(f"`{k}` {fmt(v[0])} → {fmt(v[1])}" for k, v in nb["changes"].items()) if nb else "see the causes below"
        ft = "; ".join(f"{t['check']}: {t['other']} differs only there ({', '.join(f'{k} → {v[1]}' for k, v in t['changes'].items())}): "
                       f"{t['ate_other']:.3g} m, " + (f"**{t['verdict']}**" if t['verdict'] == 'not what makes it fail' else t['verdict'])
                       for t in x["flag_tests"]) or "–"
        w(f"| {e['name']} | {e['ate_mean']:.3g} | {nb_s} | {ch} | {ft} |")
    w("")
    # 6 config vs data
    w("## 4. Configuration against the data\n")
    for e in ests:
        if not e.get("checks"):
            continue
        flags = [c for c in e["checks"] if c["flag"]]
        w(f"- **{e['name']}** ({e['status']}): " + ("; ".join(f"**{c['check']}**: {c['measured']} (configured {c['configured']})" for c in flags)
                                                   if flags else "nothing flagged"))
    w("")
    # 7 differential
    w("## 5. Differential evidence: one system, a few changes, a different outcome\n")
    dec = [p for p in pairs if p["decisive"]]
    if not dec:
        w("No pair of runs differs in few configuration keys and a lot in outcome.\n")
    else:
        w("| system | from | to | changed | ATE (m) |")
        w("|---|---|---|---|---|")
        for p in dec[:12]:
            ch = "; ".join(f"`{k}` {fmt(v[0])} → {fmt(v[1])}" for k, v in p["changed"].items())
            w(f"| {p['family']} | {p['a']} | {p['b']} | {ch} | {p['ate_a']:.3g} → {p['ate_b']:.3g} |")
        w("")
    # 8 conclusion
    w("## 6. Candidate causes, by system\n")
    if not any(cands.values()):
        w("None: no failing estimate, or no descriptor differs enough where it fails.\n")
    for fam, cs in cands.items():
      if cs:
        w(f"### {fam}\n")
      for i, c in enumerate(cs[:4], 1):
        w(f"#### {i}. {c['mechanism']} ({c['confidence']}, score {c['score']:.1f})\n")
        w(f"- **Measured as** `{c['descriptor']}`: {np.mean(c['failing_values']):.3g} where it fails"
          + (f", {c['controls']:.3g} in the controls" if c.get("controls") is not None else "") +
          f"; effect {np.mean(c['effects']):+.1f} (mean over {len(c['estimates'])} failing estimates).")
        w(f"- **Seen in:** {'; '.join(c['estimates'])}." + (" Also among the top causes of another system: a property of the scene."
                                                             if c.get('shared') else ""))
        if c.get("also_measured_as"):
            w(f"- **The same cause, also measured as:** {'; '.join(c['also_measured_as'])}.")
        if c["config_flags"]:
            w(f"- **Configuration against the data:** {'; '.join(sorted(set(c['config_flags']))[:4])}.")
        if c["confirmations"]:
            w("- **Confirmed by acting on it:** " + "; ".join(c["confirmations"][:4]) + ".")
        if c["refutations"]:
            w("- **Against it:** " + "; ".join(c["refutations"][:3]) + ".")
        kn = "; ".join(f"{fam}: {', '.join(f'`{k}`' for k in ks)}" for fam, ks in c["knobs"].items() if ks)
        if kn:
            w(f"- **Knobs that act on it:** {kn}.")
        if i == 1 and (out / f"contrast_{c['descriptor']}.png").exists():
            w(f"\n![{c['descriptor']}](contrast_{c['descriptor']}.png)\n")
        w("")
    w("## Method\n")
    w("Every stage is an outside view: no estimator internals beyond what it records (`state.csv`). Descriptors come from "
      "the scans (`diagnose.py scene`: PCA normals of a 0.1 m voxel cloud, the translation information Σ n nᵀ in the world "
      "frame), the ground truth (turn rate, speed) and the IMU. Failing windows: a component's drift over 2 s above 3× its "
      "median over the first 20 s (at least 5 cm / 1°). Confidence: *suspected* (one system's ranking), *supported* (shared "
      "by systems of different design, or the configuration contradicts the data), *confirmed* (a run that changed a knob "
      "acting on it turned the outcome around, with no run against it). The rule table (`RULES` in `analyze.py`) maps "
      "descriptors to mechanisms and knobs; it is the part to extend with each new case.\n")
    (out / "report.md").write_text("\n".join(L))


# ---------------------------------------------------------------- main
def run(case, out, data, refresh=False):
    t0 = time.time()
    out.mkdir(parents=True, exist_ok=True)
    rec, gtp = data / case["recording"], data / case["gt"]
    if refresh:
        for f in out.glob("*.npz"):
            f.unlink()
        for f in out.glob("audit_*.json"):
            f.unlink()
    L = lid.LidFile(rec)
    gt = ate.load(gtp)
    # the error gap first: how far apart are the estimates, beyond their own noise? Cheap, and it frames the rest.
    path_len = float(np.sum(np.linalg.norm(np.diff(gt[1][:, :3, 3], axis=0), axis=1)))
    ests = [load_estimate(e, data) for e in case["estimates"]]
    for e in ests:
        e["ate_runs"] = [ate.evaluate(ate.load(Path(r)), gt, None, 0.02, 0.0, rpe_s=(), interp=True)["ate"]["rmse_m"] for r in e["runs"]]
        e["ate_mean"] = float(np.mean(e["ate_runs"]))
        e["path_len"] = path_len
    error_gap(ests, case.get("noise_floor", 0.03), case.get("min_ratio", 1.1))
    print(f"error gap: best {min(e['ate_mean'] for e in ests):.3g} m; "
          f"{sum(e['gap']['significant'] for e in ests)} of {len(ests)} estimates beyond the noise", flush=True)
    imu = diagnose.read_imu(L)
    audit = audit_cached(rec, gtp, out / "audit_case.json")
    ctrl_audits = [audit_cached(data / c["recording"], data / c["gt"], out / f"audit_{c['name']}.json") for c in case.get("controls", [])]
    S, snames = scene_cached(rec, gtp, out / "scene_case.npz")
    controls_desc = control_descriptors(case.get("controls", []), data, out)
    for e in ests:
        e["cfg"] = effective_config(e["res"], e["dir"], L.meta)
    best = min(e["ate_mean"] for e in ests)
    for e in ests:
        e["status"] = status_of(e["ate_mean"], best, path_len)
        if not e["gap"]["significant"] and e["status"] in ("degraded", "failed"):
            e["status"] = "ok"  # within the runs' own noise: not a finding
        if e["status"] != "ok":
            e["loc"] = localise_and_attribute(e["runs"], gt, S, snames, imu, e["states"], case.get("window_s", 2.0), controls_desc)
            dom = e["loc"]["dominant"]
            k = e["loc"]["enames"].index(dom)
            bad = e["loc"]["E"][:, k] > e["loc"]["components"][dom]["threshold"]
            fail_t = e["loc"]["E"][bad, 0]
        else:
            fail_t = None
        e["checks"] = config_checks(e["cfg"], e["family"], S, snames, audit, fail_t, case.get("window_s", 2.0))
    pairs = differential(ests)
    cands, shared = conclude_by_system(ests, pairs)
    explain = explain_each(ests)
    fig_accuracy(ests, out / "accuracy.png")
    failing = [e for e in ests if "loc" in e]
    if failing:
        # the timeline: up to three failing estimates of different systems, and the best estimate
        pick, fams = [], set()
        for e in sorted(failing, key=lambda e: -e["ate_mean"]):
            if e["family"] not in fams and e["status"] != "diverged":
                pick.append(e), fams.add(e["family"])
        best_e = min(ests, key=lambda e: e["ate_mean"])
        figs = []
        for e in pick + [best_e]:
            E, en = diagnose.decompose(ate.load(Path(e["runs"][0])), gt, case.get("window_s", 2.0))
            figs.append((e["name"], E, en, None))
        diagnose.plot_timeline(figs, S, snames, gt, out / "timeline.png")
    for fam, cs in cands.items():
        if cs:
            fig_contrast(cs[0], [e for e in ests if e["family"] == fam] + [e for e in ests if e["family"] != fam],
                         out / f"contrast_{cs[0]['descriptor']}.png")
    timing = time.time() - t0
    write_report(case, out, audit, ctrl_audits, ests, pairs, cands, timing, shared, explain)
    js = {"case": case, "audit": audit, "estimates": [{k: v for k, v in e.items() if k in ("name", "kind", "family", "ate_runs", "ate_mean", "status", "checks", "gap")}
                                                      | ({"localised": {cn: {k: v for k, v in c.items()} for cn, c in e["loc"]["components"].items()},
                                                          "dominant": e["loc"]["dominant"]} if "loc" in e else {}) for e in ests],
          "pairs": [p | {"changed": {k: [str(v[0]), str(v[1])] for k, v in p["changed"].items()}} for p in pairs],
          "causes": {f: [{k: v for k, v in c.items() if k != "confirm_pairs"} for c in cs] for f, cs in cands.items()},
          "shared": shared, "per_estimate": explain, "seconds": timing}
    (out / "report.json").write_text(json.dumps(js, indent=1, default=str))
    return js


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("case"), ap.add_argument("--out", required=True), ap.add_argument("--data")
    ap.add_argument("--refresh", action="store_true", help="recompute the cached audits and scenes")
    a = ap.parse_args(argv)
    case = json.loads(Path(a.case).read_text())
    data = Path(a.data or case.get("data", ".")).expanduser()
    js = run(case, Path(a.out), data, a.refresh)
    print(f"{Path(a.out) / 'report.md'}: {len(js['estimates'])} estimates, "
          f"{sum(e['status'] != 'ok' for e in js['estimates'])} not ok, {js['seconds']:.0f} s")
    for fam, cs in js["causes"].items():
        for c in cs[:2]:
            print(f"  {fam:10s} {c['confidence']:9s} {c['descriptor']}{' (shared)' if c['shared'] else ''}: {c['mechanism']}")


if __name__ == "__main__":
    sys.exit(main())
