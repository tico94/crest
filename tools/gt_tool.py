#!/usr/bin/env python3
"""Simulated ground truth: generation, packaging, comparison.

  python tools/gt_tool.py generate ROBOT.yaml --out DIR --work DIR --log FILE [--matlab PATH] [--serial] [--n-runs N]
  python tools/gt_tool.py package GEN_DIR ROBOT.yaml DATASET_DIR [--overwrite] [--note TEXT ...]
  python tools/gt_tool.py compare GEN_DIR DATASET_DIR [--json OUT]
  python tools/gt_tool.py plot ROBOT.yaml OUT.png
  python tools/gt_tool.py summary DIR
  python tools/gt_tool.py pipeline ROBOT.yaml --work DIR --log FILE [--matlab PATH] [--bin-dir DIR] [--gen-dir DIR]

`generate` needs MATLAB (the ground-truth generator runs only there); the other commands run
anywhere. `pipeline` takes a robot of the robot guide (docs/robots.md) through every step: ground truth
(MATLAB), dataset, S3 measurements in portable mode with the sensors moved to the nearest disks
(measurements must lie at GT samples, and the disks are samples for every robot), estimation with M2
and with the baseline on one node per disk and the base (n + 1 nodes), so that every sensor is on a
node (the estimators move a measurement to the nearest node). `--gen-dir` reuses an existing generator output instead of calling MATLAB.
Needs the crest environment (pydantic, PyYAML, NumPy, Matplotlib). Exit status 0 on success.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
from crest import datasets, estimate, gt, robot, synthesis  # noqa: E402
from crest.io import measurements  # noqa: E402

def cmd_generate(a) -> int:
    fields = (["'parallel', false"] if a.serial else []) + ([f"'n_runs', {a.n_runs}"] if a.n_runs else [])
    res = gt.generate(a.robot, a.out, a.work, a.log, matlab=a.matlab,
                      overrides=f"struct({', '.join(fields)})" if fields else None)
    print(json.dumps(res))
    return 0 if res["ok"] else 1


def cmd_package(a) -> int:
    p = gt.package(a.gen_dir, a.robot, a.dataset_dir, notes=a.note, overwrite=a.overwrite)
    print(f"dataset written: {p}")
    return 0


def cmd_compare(a) -> int:
    res = gt.compare_datasets(a.gen_dir, a.dataset_dir)
    text = json.dumps(res, indent=1, default=str)
    if a.json:
        Path(a.json).write_text(text + "\n")
    print(text)
    return 0 if res["gt_identical"] and res["certificate_equal"] and res["loads_equal"] else 1


def cmd_plot(a) -> int:
    print(robot.plot_routing(robot.load_robot(a.robot), a.out))
    return 0


def cmd_summary(a) -> int:
    s = gt.certificate_summary(a.dir)
    print(json.dumps(s))
    return 0 if s["n_certified"] == s["n_runs"] else 1


def cmd_pipeline(a) -> int:
    """Robot file -> MATLAB ground truth -> dataset -> S3 measurements (portable) -> M2 and B."""
    work = Path(a.work).resolve()
    work.mkdir(parents=True, exist_ok=True)
    cfg = robot.load_robot(a.robot)
    summary = {"robot": cfg.name, "steps": {}}
    ds_dir = work / "dataset"
    if a.gen_dir:
        gen_dir = Path(a.gen_dir).resolve()
        res = {"ok": (gen_dir / "generation.json").is_file(), "reused": str(gen_dir)}
    else:
        gen_dir = work / "gen"
        res = gt.generate(a.robot, gen_dir, work, a.log, matlab=a.matlab)
    summary["steps"]["generate"] = res
    if not res["ok"]:
        summary["passed"] = False
        text = json.dumps(summary, indent=1, default=str)
        (work / "pipeline_summary.json").write_text(text + "\n")
        print(text)
        return 1
    gt.package(gen_dir, a.robot, ds_dir)
    ds = datasets.Dataset(cfg.name, ds_dir, datasets.load_manifest(ds_dir / "manifest.yaml"))
    summary["steps"]["package"] = {"dataset": str(ds_dir), "verify": datasets.verify(ds)}
    sc = synthesis.load_scenario(ROOT / "configs" / "scenarios" / "S3_position.yaml")
    # S3 places sensors at L/5, ..., L, which are GT samples only when the disk count is a multiple
    # of 5 (C1: 15 disks); the GT lookup accepts a sample within 1e-4 m. Move each sensor to
    # the nearest disk, k/n with k = round(f n); for C1 this is S3 itself.
    n = cfg.disks.count
    sensors = []
    for s in sc.sensors:
        fr = s.s if s.s_unit == "fraction" else [x / cfg.backbone.length for x in s.s]
        ks = sorted({max(1, round(f * n)) for f in fr})
        sensors.append(s.model_copy(update={"s": [k / n for k in ks], "s_unit": "fraction"}))
    sc = sc.model_copy(update={"rng": synthesis.Rng(mode="portable", seed=42), "sensors": sensors})
    nodes = n + 1
    summary["steps"]["scenario"] = {"base": "S3_position", "sensor_disks": [round(x * n) for x in sensors[0].s],
                                    "n_disks": n, "estimation_nodes": nodes}
    req = synthesis.request_from_scenario(sc, ds, nodes=nodes, scenario_name="S3_position_disks_portable")
    set_path = work / "S3_portable.json"
    synthesis.run_synthesize(req, set_path, exe=estimate.bin_dir(a.bin_dir) / "crest_synthesize")
    ms = measurements.read(set_path)
    summary["steps"]["synthesize"] = {"set": str(set_path), "runs": len(ms.runs)}
    ok = not summary["steps"]["package"]["verify"] and len(ms.runs) == len(ds.manifest.content.run_ids)
    for preset in ("M2_fem_linear", "B_baseline"):
        method = estimate.load_method(ROOT / "configs" / "methods" / f"{preset}.yaml")
        method = estimate.MethodConfig.model_validate({**method.model_dump(by_alias=True), "estimation_nodes": nodes})
        out = work / f"estimate_{preset}"
        r = estimate.build_request(f"{cfg.name}-S3-{preset}", ds, set_path, method, out, overwrite=True)
        p = estimate.run_estimate(r, work / f"request_{preset}.json", a.bin_dir, check=False)
        step = {"returncode": p.returncode, "stderr": p.stderr.strip()[-500:]}
        if p.returncode == 0:
            m = json.loads((out / "metrics.json").read_text())
            agg = m["aggregate"]
            step.update({"n_runs": agg["n_runs"], "avg_pos_err_mm": agg["avg_pos_err_m"] * 1e3,
                         "max_pos_err_mm": agg["max_pos_err_m"] * 1e3, "avg_iterations": agg["avg_iterations"],
                         "warnings": sum(1 for ln in p.stdout.splitlines() if ln.strip().startswith("warning:"))})
            ok = ok and agg["n_runs"] == len(ms.runs) and math.isfinite(agg["avg_pos_err_m"]) and step["warnings"] == 0
        else:
            ok = False
        summary["steps"][f"estimate_{preset}"] = step
    summary["passed"] = ok
    text = json.dumps(summary, indent=1, default=str)
    (work / "pipeline_summary.json").write_text(text + "\n")
    print(text)
    return 0 if ok else 1


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("generate"); p.add_argument("robot"); p.add_argument("--out", required=True)
    p.add_argument("--work", required=True); p.add_argument("--log", required=True); p.add_argument("--matlab")
    p.add_argument("--serial", action="store_true")
    p.add_argument("--n-runs", type=int, help="override gt_generation.n_runs (with load_cases: the first N cases)")
    p = sub.add_parser("package"); p.add_argument("gen_dir"); p.add_argument("robot"); p.add_argument("dataset_dir")
    p.add_argument("--overwrite", action="store_true"); p.add_argument("--note", action="append")
    p = sub.add_parser("compare"); p.add_argument("gen_dir"); p.add_argument("dataset_dir"); p.add_argument("--json")
    p = sub.add_parser("plot"); p.add_argument("robot"); p.add_argument("out")
    p = sub.add_parser("summary"); p.add_argument("dir")
    p = sub.add_parser("pipeline"); p.add_argument("robot"); p.add_argument("--work", required=True)
    p.add_argument("--log", required=True); p.add_argument("--matlab"); p.add_argument("--bin-dir")
    p.add_argument("--gen-dir", help="reuse this generator output (no MATLAB)")
    a = ap.parse_args(argv)
    return {"generate": cmd_generate,
            "package": cmd_package, "compare": cmd_compare, "plot": cmd_plot, "summary": cmd_summary, "pipeline": cmd_pipeline}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
