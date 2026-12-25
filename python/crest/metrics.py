"""Python recomputation of the metrics of a `crest_estimate` output.

`recompute(results)` reads `estimates.bin`, the dataset named in `run.resolved.json`, and the
metric definitions below (those of [Ticozzi2026, Tables II and III]):

- simulated data: position error $\\|\\hat p(s) - p(s)\\|$ and rotation error $\\|\\mathrm{Log}(\\hat R^\\top R)\\|$
  at every GT sample (the estimate file holds the estimate at every GT arclength); per-run average
  and maximum; tip position error at the last sample, absolute and relative to $L$ (the arclength of
  the run's last GT sample);
- experimental data: position error at every disk, taken from the dense output sample at the disk
  arclength (the disks lie on dense samples when they lie on estimation nodes);
  per-run average and maximum, average relative to $L$ in percent; tip-direction error for runs
  with a measured direction;
- aggregates: means and population standard deviations of the per-run averages, maxima of the
  per-run maxima.

The rotation metric restates the `SO3::Logmap` of the GTSAM build that produced the output
(`crest.lie`). Timings are not recomputed; iteration counts are checked between
`metrics.json` and `states.json`.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Dict, List, Optional, Union

import numpy as np

from crest import lie
from crest.io import binary

PathLike = Union[str, Path]
EVALUATION_SCHEMA = "crest/evaluation/v1"
TOL = 1e-12          # m and rad
DISK_MATCH_TOL = 1e-9  # m: a disk is evaluated at a dense sample only if it lies this close to it


def _pop_std(x: List[float]) -> float:
    return float(np.std(np.asarray(x, dtype=float))) if x else float("nan")


def _resolved(results: Path) -> dict:
    return json.loads((results / "run.resolved.json").read_text())


def recompute(results: PathLike) -> dict:
    """Metrics recomputed in Python, in the layout of `metrics.json` (accuracy fields only)."""
    results = Path(results)
    res = _resolved(results)
    variant = lie.variant_of_gtsam(res["build"]["gtsam_version_string"])
    mode = res["request"]["data"]["mode"]
    est = binary.read("estimate", results / "estimates.bin")
    data_path = Path(res["resolved_paths"]["dataset"])
    out: Dict[str, object] = {"data_mode": mode, "logmap_variant": variant, "notes": []}
    if mode == "simulated":
        out.update(_simulated(est, binary.read("gt_batch", data_path), variant))
    else:
        out.update(_experimental(est, binary.read("exp_posdir", data_path), out["notes"]))
    return out


def _simulated(est, gt_runs, variant) -> dict:
    by_id = {g.run_id: g for g in gt_runs}
    runs, P, PM, Rr, RM, T, TR = [], [], [], [], [], [], []
    for e in est:
        g = by_id[e.run_id]
        ed, gd = e.records.data, g.records.data
        if len(ed) != len(gd):
            raise ValueError(f"run {e.run_id}: {len(ed)} estimate samples, {len(gd)} GT samples")
        d = np.linalg.norm(ed["p"] - gd["p"], axis=1)
        Re, Rg = lie.from_colmajor(ed["R"]), lie.from_colmajor(gd["R"])
        a = np.array([lie.rotation_error(x, y, variant) for x, y in zip(Re, Rg)])
        L = float(gd["s"][-1])
        r = {"run_id": e.run_id, "L_m": L, "avg_pos_err_m": float(d.mean()), "max_pos_err_m": float(d.max()),
             "avg_rot_err_rad": float(a.mean()), "max_rot_err_rad": float(a.max()), "tip_pos_err_m": float(d[-1])}
        runs.append(r)
        P.append(r["avg_pos_err_m"]); PM.append(r["max_pos_err_m"]); Rr.append(r["avg_rot_err_rad"])
        RM.append(r["max_rot_err_rad"]); T.append(r["tip_pos_err_m"]); TR.append(r["tip_pos_err_m"] / L)
    agg = {"n_runs": len(runs), "avg_pos_err_m": float(np.mean(P)), "std_pos_err_m": _pop_std(P), "max_pos_err_m": max(PM),
           "avg_rot_err_rad": float(np.mean(Rr)), "std_rot_err_rad": _pop_std(Rr), "max_rot_err_rad": max(RM),
           "tip_pos_err": {"avg_m": float(np.mean(T)), "std_m": _pop_std(T), "max_m": max(T),
                           "avg_rel": float(np.mean(TR)), "std_rel": _pop_std(TR), "max_rel": max(TR)}}
    return {"aggregate": agg, "runs": runs}


def _experimental(est, exp_runs, notes: List[str]) -> dict:
    by_id = {x.run_id: x for x in exp_runs}
    runs, P, PM, TD = [], [], [], []
    for e in est:
        x = by_id[e.run_id]
        ed = e.records.data
        idx = []
        for s in x.s:
            k = int(np.argmin(np.abs(ed["s"] - s)))
            if abs(ed["s"][k] - s) > DISK_MATCH_TOL:
                notes.append(f"run {e.run_id}: disk at s = {s:.6g} m is not a dense output sample "
                             f"(nearest {ed['s'][k]:.6g} m); experimental errors not recomputed")
                return {"aggregate": None, "runs": None}
            idx.append(k)
        d = np.linalg.norm(ed["p"][idx] - x.positions, axis=1)
        L = float(x.s[-1])
        tip = None
        if x.has_tip_direction:
            tip = lie.tip_direction_error(lie.from_colmajor(ed["R"][-1]), x.tip_direction)
            TD.append(tip)
        r = {"run_id": e.run_id, "L_m": L, "avg_pos_err_m": float(d.mean()), "max_pos_err_m": float(d.max()),
             "avg_pos_err_pct": float(d.mean()) / L * 100.0, "tip_rot_err_rad": tip}
        runs.append(r)
        P.append(r["avg_pos_err_m"]); PM.append(r["max_pos_err_m"])
    agg = {"n_runs": len(runs), "avg_pos_err_m": float(np.mean(P)), "std_pos_err_m": _pop_std(P), "max_pos_err_m": max(PM),
           "tip_rot_err": {"n_runs_with_direction": len(TD), "avg_rad": float(np.mean(TD)) if TD else None,
                           "std_rad": _pop_std(TD) if TD else None, "max_rad": max(TD) if TD else None}}
    return {"aggregate": agg, "runs": runs}


def _tol(key: str, L: float) -> float:
    if key.endswith("_pct"):
        return TOL * 100.0 / L
    if key.endswith("_rel"):
        return TOL / L
    return TOL


def compare(recomputed: dict, metrics: dict) -> dict:
    """Field-by-field comparison of a recomputation with `metrics.json`: accuracy fields to 1e-12
    (m, rad; scaled for relative fields), run ids and counts exactly."""
    mism: List[dict] = []
    maxdiff: Dict[str, float] = {}
    n = 0

    def cmp(path: str, key: str, a, b, L: float):
        nonlocal n
        n += 1
        if a is None or b is None:
            if (a is None) != (b is None):
                mism.append({"field": path, "python": a, "cpp": b})
            return
        if key in ("run_id", "n_runs", "n_runs_with_direction"):
            if a != b:
                mism.append({"field": path, "python": a, "cpp": b})
            return
        diff = abs(float(a) - float(b))
        maxdiff[key] = max(maxdiff.get(key, 0.0), diff)
        if not diff <= _tol(key, L):
            mism.append({"field": path, "python": a, "cpp": b, "diff": diff})

    def walk(path: str, a: dict, b: dict, L: float):
        for k, v in a.items():
            if k == "L_m":
                continue
            if isinstance(v, dict):
                walk(f"{path}.{k}", v, b.get(k, {}), L)
            else:
                cmp(f"{path}.{k}", k, v, b.get(k), L)

    if recomputed["runs"] is None:
        return {"ok": None, "compared": 0, "mismatches": [], "max_abs_diff": {}}
    ids_py = [r["run_id"] for r in recomputed["runs"]]
    ids_cpp = [r["run_id"] for r in metrics["runs"]]
    if ids_py != ids_cpp:
        mism.append({"field": "runs.run_id", "python": ids_py, "cpp": ids_cpp})
    else:
        Lmin = min(r["L_m"] for r in recomputed["runs"])
        for rp, rc in zip(recomputed["runs"], metrics["runs"]):
            walk(f"runs[{rp['run_id']}]", rp, rc, rp["L_m"])
        walk("aggregate", recomputed["aggregate"], metrics["aggregate"], Lmin)
    return {"ok": not mism, "compared": n, "mismatches": mism, "max_abs_diff": maxdiff}


def check_iterations(results: PathLike) -> List[str]:
    """Iteration counts of metrics.json against states.json (both written by crest_estimate)."""
    results = Path(results)
    m = json.loads((results / "metrics.json").read_text())
    s = json.loads((results / "states.json").read_text())
    out = []
    its = {r["run_id"]: r["iterations"] for r in s["runs"]}
    for r in m["runs"]:
        if its.get(r["run_id"]) != r["iterations"]:
            out.append(f"run {r['run_id']}: iterations {r['iterations']} in metrics.json, {its.get(r['run_id'])} in states.json")
    return out


def evaluate(results: PathLike, write: bool = True) -> dict:
    """Recompute the metrics of a results folder, compare them with metrics.json, and write
    evaluation.json (schema crest/evaluation/v1). `ok` is None when a recomputation is not possible."""
    results = Path(results)
    metrics = json.loads((results / "metrics.json").read_text())
    rec = recompute(results)
    cmpres = compare(rec, metrics)
    it = check_iterations(results)
    ok = cmpres["ok"]
    if it:
        ok = False
    ev = {"schema": EVALUATION_SCHEMA, "results": str(results.resolve()), "data_mode": rec["data_mode"],
          "logmap_variant": rec["logmap_variant"], "tolerance_m_rad": TOL, "ok": ok,
          "compared_fields": cmpres["compared"], "max_abs_diff": cmpres["max_abs_diff"],
          "mismatches": cmpres["mismatches"], "iteration_mismatches": it, "notes": rec["notes"],
          "recomputed": {"aggregate": rec["aggregate"], "runs": rec["runs"]}}
    if write:
        (results / "evaluation.json").write_text(json.dumps(ev, indent=1, allow_nan=False) + "\n")
    return ev


def summary_line(ev: dict) -> str:
    if ev["ok"] is None:
        return "evaluate: not recomputed (" + "; ".join(ev["notes"][:1]) + ")"
    md = ", ".join(f"{k} {v:.1e}" for k, v in sorted(ev["max_abs_diff"].items()) if v > 0) or "all differences 0"
    state = "equal to metrics.json" if ev["ok"] else f"{len(ev['mismatches']) + len(ev['iteration_mismatches'])} MISMATCH(ES)"
    return f"evaluate: {ev['compared_fields']} fields, {state} (tolerance {TOL:g}); max differences: {md}"

