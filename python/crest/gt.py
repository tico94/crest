"""Simulated ground truth with MATLAB.

- `find_matlab` locates the MATLAB binary (PATH, then /Applications/MATLAB_R*.app on macOS).
- `run_matlab` runs a `matlab -batch` command with a log file and a watchdog: when the command has
  written its completion marker but MATLAB does not exit within a grace period, the process is
  stopped and the run counts as finished (MATLAB `-batch` does not always exit cleanly).
- `generate` writes the robot JSON (crest.robot.write_matlab_json) and runs crest_gt_cli.
- `package` turns a generator output folder into a dataset folder `data/sim/<name>/` with
  `manifest.yaml` (crest/dataset/v1), `README.md`, and the routing plot.
- `compare_datasets` compares a regenerated output with a shipped dataset.
MATLAB is needed only for `generate`; the other functions run anywhere.
"""

from __future__ import annotations

import datetime as _dt
import glob
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Callable, Dict, List, Optional, Sequence, Union

import numpy as np
import yaml

from crest import datasets, robot
from crest.io import binary, tables

PathLike = Union[str, Path]
MATLAB_GT_DIR = robot.repo_root() / "matlab" / "gt"


def find_matlab(explicit: Optional[PathLike] = None) -> Optional[Path]:
    if explicit:
        return Path(explicit)
    p = shutil.which("matlab")
    if p:
        return Path(p)
    cands = sorted(glob.glob("/Applications/MATLAB_R*.app/bin/matlab"))
    return Path(cands[-1]) if cands else None


def _q(s: PathLike) -> str:
    """MATLAB single-quoted string literal."""
    return "'" + str(s).replace("'", "''") + "'"


# MATLAB output lines echoed to the terminal: progress of the generator and of the tests, the
# parallel pool, the certification summary, and errors (everything goes to the log).
PROGRESS_RE = re.compile(r"^(crest_|PASS |FAIL |Starting parallel pool|Connected to parallel pool|All \d+ runs certified"
                         r"|Error|error:)")


def _echo_progress(line: str) -> bool:
    return bool(PROGRESS_RE.match(line))


def run_matlab(batch: str, log_file: PathLike, marker: Optional[PathLike] = None, grace_s: float = 120.0,
               matlab: Optional[PathLike] = None, poll_s: float = 2.0,
               echo: Optional[Callable[[str], bool]] = _echo_progress, echo_stream=None) -> Dict[str, object]:
    """Run `matlab -batch <batch>` with stdin closed, stdout and stderr appended to log_file.

    Lines for which `echo(line)` is true are also written to echo_stream (default sys.stdout) as
    they arrive, prefixed with "  | ", so that the terminal shows the progress; echo=None disables.
    Returns {returncode, elapsed_s, stalled}: `stalled` is True when `marker` existed but MATLAB had
    not exited after grace_s seconds and was terminated (returncode is then 0 if the marker exists).
    """
    exe = find_matlab(matlab)
    if exe is None:
        raise FileNotFoundError("MATLAB not found (PATH or /Applications/MATLAB_R*.app); pass matlab=PATH")
    log_file = Path(log_file)
    log_file.parent.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    with open(log_file, "a") as log:
        log.write(f"\n=== {_dt.datetime.now().isoformat(timespec='seconds')} matlab -batch {batch}\n")
        log.flush()
        proc = subprocess.Popen([str(exe), "-batch", batch], stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT)
        out = echo_stream or sys.stdout

        def pump():
            for raw in iter(proc.stdout.readline, b""):
                line = raw.decode("utf-8", errors="replace")
                try:
                    log.write(line)
                    log.flush()
                except ValueError:  # log closed after the join timeout below
                    return
                if echo is not None and echo(line):
                    out.write("  | " + line.rstrip("\n") + "\n")
                    out.flush()

        reader = threading.Thread(target=pump, daemon=True)
        reader.start()
        seen = None
        stalled = False
        while proc.poll() is None:
            time.sleep(poll_s)
            if marker and Path(marker).exists():
                seen = seen or time.time()
                if time.time() - seen > grace_s:
                    proc.terminate()
                    try:
                        proc.wait(timeout=30)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                        proc.wait()
                    stalled = True
                    break
        # The pipe may stay open in processes MATLAB started (pool workers); do not wait forever.
        reader.join(timeout=10)
        rc = proc.returncode
        if stalled:
            log.write(f"\n=== watchdog: completion marker {marker} present, MATLAB had not exited after "
                      f"{grace_s:.0f} s; terminated (exit code {rc})\n")
            rc = 0
    return {"returncode": rc, "elapsed_s": time.time() - t0, "stalled": stalled}


def generate(robot_yaml: PathLike, out_dir: PathLike, work_dir: PathLike, log_file: PathLike,
             matlab: Optional[PathLike] = None, overrides: Optional[str] = None) -> Dict[str, object]:
    """Generate the ground truth of a robot file with MATLAB into out_dir (must not exist).

    overrides: optional MATLAB struct expression passed to crest_gt_cli, for example
    "struct('parallel', false)"."""
    cfg = robot.load_robot(robot_yaml)
    work_dir = Path(work_dir)
    js = robot.write_matlab_json(cfg, robot_yaml, work_dir / f"{cfg.name}.json")
    out_dir = Path(out_dir)
    args = f"{_q(js)}, {_q(out_dir)}" + (f", {overrides}" if overrides else "")
    batch = f"addpath({_q(MATLAB_GT_DIR)}); crest_gt_cli({args});"
    res = run_matlab(batch, log_file, marker=out_dir / "generation.json", matlab=matlab)
    res["ok"] = res["returncode"] == 0 and (out_dir / "generation.json").is_file()
    res["robot_json"] = str(js)
    return res


# ---------------------------------------------------------------------------------------------
# Packaging
# ---------------------------------------------------------------------------------------------

def _sha256(p: PathLike) -> str:
    return datasets.sha256_file(p)


def _git_commit() -> Optional[str]:
    try:
        return subprocess.run(["git", "-C", str(robot.repo_root()), "rev-parse", "HEAD"], capture_output=True,
                              text=True, check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return None


def grid_deviation(gt_file: PathLike, length_m: float) -> Dict[str, float]:
    runs = binary.read_gt_batch(gt_file)
    n = len(runs[0].records)
    grid = np.arange(n) * length_m / (n - 1)
    dev = max(float(np.max(np.abs(r.records.s - grid))) for r in runs)
    between = max(float(np.max(np.abs(r.records.s - runs[0].records.s))) for r in runs)
    return {"samples_per_run": n, "max_dev_from_grid_m": dev, "max_dev_between_runs_m": between,
            "last_s": float(runs[0].records.s[-1])}


def package(gen_dir: PathLike, robot_yaml: PathLike, dataset_dir: PathLike, citations: Sequence[str] = ("Ticozzi2026", "Rao2021"),
            notes: Optional[List[str]] = None, overwrite: bool = False) -> Path:
    """Dataset folder from a crest_generate_gt output folder."""
    gen_dir, dataset_dir = Path(gen_dir), Path(dataset_dir)
    cfg = robot.load_robot(robot_yaml)
    if dataset_dir.exists() and any(dataset_dir.iterdir()):
        if not overwrite:
            raise FileExistsError(f"{dataset_dir} exists and is not empty")
    dataset_dir.mkdir(parents=True, exist_ok=True)
    gen = json.loads((gen_dir / "generation.json").read_text())
    if gen["robot"] != cfg.name:
        raise ValueError(f"generation.json is for {gen['robot']}, robot file is {cfg.name}")
    for src, dst in (("gt.bin", "gt.bin"), ("loads.csv", "loads.csv"), ("certificate.csv", "certificate.csv"),
                     ("generation.json", "generation.json")):
        shutil.copy2(gen_dir / src, dataset_dir / dst)
    shutil.copy2(robot_yaml, dataset_dir / "robot.yaml")
    robot.plot_routing(cfg, dataset_dir / "routing.png")

    g = grid_deviation(dataset_dir / "gt.bin", cfg.backbone.length)
    runs = binary.read_gt_batch(dataset_dir / "gt.bin")
    ids = [r.run_id for r in runs]
    cert = tables.read_certificate(dataset_dir / "certificate.csv")
    loads = tables.read_load_cases(dataset_dir / "loads.csv")
    lc = robot.resolve_load_cases(cfg, robot_yaml)
    rel = lambda p: os.path.relpath(Path(p).resolve(), robot.repo_root())  # noqa: E731
    files = {}
    for role, name, fmt in (("gt", "gt.bin", "gt_batch"), ("loads", "loads.csv", "loads_csv"),
                            ("certificate", "certificate.csv", "certificate_csv"), ("robot", "robot.yaml", "robot_yaml"),
                            ("generation", "generation.json", "generation_json"), ("routing_plot", "routing.png", "png")):
        p = dataset_dir / name
        files[role] = {"path": name, "format": fmt, "bytes": p.stat().st_size, "sha256": _sha256(p)}
    sources = [{"path": rel(robot_yaml), "sha256": _sha256(robot_yaml), "note": "robot file used for the generation"}]
    if lc:
        sources.append({"path": rel(lc), "sha256": _sha256(lc), "note": "load-case file"})
    commit = _git_commit()
    repl = gen.get("replacements") or []
    if isinstance(repl, dict):
        repl = [repl]
    co = robot.coincidences(cfg)
    all_notes = list(notes or [])
    all_notes.append(f"{len(repl)} load case(s) replaced after failing certification"
                     + (": runs " + ", ".join(str(r["run_id"]) for r in repl) if repl else "") + ".")
    if co:
        all_notes.append("Tendon coincidences of the routing (docs/robots.md): " + "; ".join(_co_text(c) for c in co) + ".")
    manifest = {
        "schema": datasets.MANIFEST_SCHEMA, "name": cfg.name, "kind": "simulated",
        "description": cfg.description.strip(),
        "files": files,
        "content": {"n_runs": len(ids), "run_ids": ids, "samples_per_run": g["samples_per_run"],
                    "length_m": cfg.backbone.length, "grid": "uniform",
                    "grid_tolerance_m": float(max(2e-16, float(f"{2 * g['max_dev_from_grid_m']:.1e}")))},
        "provenance": {"created": gen["finished"][:10],
                       "generator": f"matlab/gt/crest_generate_gt.m (crest {commit[:7] if commit else 'unknown'}), "
                                    f"MATLAB {gen['matlab_version']} ({gen['computer']})",
                       "sources": sources, "notes": all_notes},
        "citations": list(citations), "local_only": False,
    }
    datasets.Manifest.model_validate(manifest)
    (dataset_dir / "manifest.yaml").write_text(yaml.safe_dump(manifest, sort_keys=False, width=120))
    (dataset_dir / "README.md").write_text(_readme(cfg, gen, g, cert, loads, repl, co, lc))
    problems = datasets.verify(datasets.Dataset(cfg.name, dataset_dir, datasets.load_manifest(dataset_dir / "manifest.yaml")))
    if problems:
        raise ValueError(f"packaged dataset does not verify: {problems}")
    return dataset_dir


def _co_text(c: dict) -> str:
    t = ", ".join(str(x) for x in c["tendons"])
    if c["kind"] == "disk":
        return f"tendons {t} share a hole at disk {c['disk']} (s = {c['s_m']:.4g} m)"
    return f"tendons {t} cross between disks {c['between_disks'][0]} and {c['between_disks'][1]} (s = {c['s_m']:.4g} m)"


def _readme(cfg, gen, g, cert, loads, repl, co, lc) -> str:
    cs = cfg.backbone.cross_section
    mat = cfg.backbone.material
    if isinstance(cs, robot.Circular):
        cs_text = (f"circular, outer radius {cs.outer_radius * 1e3:g} mm, inner radius {cs.inner_radius * 1e3:g} mm; "
                   f"$E = {mat.youngs_modulus / 1e9:g}$ GPa, $\\nu = {mat.poisson_ratio:g}$, $G = E/(2(1+\\nu))$, "
                   "$K_{bt} = \\mathrm{diag}(EI, EI, 2GI)$, $K_{se} = \\mathrm{diag}(GA, GA, EA)$")
    else:
        s = cs.stiffness
        cs_text = (f"custom stiffness $K_{{bt}} = \\mathrm{{diag}}({s.EI_x:g}, {s.EI_y:g}, {s.GJ:g})$, "
                   f"$K_{{se}} = \\mathrm{{diag}}({s.GA_x:g}, {s.GA_y:g}, {s.EA:g})$")
    rows = "\n".join(f"| {m + 1} | {t.radius * 1e3:g} | `{t.theta0}` | {t.turns:g} |" for m, t in enumerate(cfg.tendons))
    n_ok = sum(1 for c in cert if c.certified)
    n_dir = sum(1 for c in cert if c.returned == "direct")
    bist = [c.run_id for c in cert if c.bistable]
    src_counts: Dict[str, int] = {}
    for x in loads:
        src_counts[x.source or "input"] = src_counts.get(x.source or "input", 0) + 1
    gg = cfg.gt_generation
    if lc:
        n_file = len(tables.read_load_cases(lc))
        load_text = ((f"the {len(loads)} load cases" if len(loads) == n_file else
                      f"the first {len(loads)} of the {n_file} load cases")
                     + f" of `{os.path.relpath(lc, robot.repo_root())}`"
                     + (f" (source label `{gg.load_case_label}`)" if gg.load_case_label != "input" else ""))
    else:
        load_text = f"{gg.n_runs} load cases drawn with MATLAB `rng({gg.seed}, 'twister')`"
    ranges = (f"tendon tensions uniform in [{gg.tendon_tension.min:g}, {gg.tendon_tension.max:g}] N per tendon, "
              f"tip force components uniform in [{gg.tip_force.min:g}, {gg.tip_force.max:g}] N"
              + (", no tip moment" if gg.tip_moment.min == gg.tip_moment.max == 0 else
                 f", tip moment components uniform in [{gg.tip_moment.min:g}, {gg.tip_moment.max:g}] Nm"))
    repl_text = "No load case was replaced." if not repl else (
        f"{len(repl)} load case(s) failed certification and were replaced by fresh draws from the ranges above "
        f"(MATLAB `rng({gg.replacement_seed}, 'twister')`" if gg.replacement_seed is not None else
        f"{len(repl)} load case(s) failed certification and were replaced by fresh draws (continuing the sampling stream")
    if repl:
        repl_text += ", at most 5 draws per case): " + "; ".join(
            f"run {r['run_id']} after {r['attempts']} draw(s) (original failure: {r['reasons'][0] if r.get('reasons') else 'n/a'})"
            for r in repl) + ". `loads.csv` marks them with `source = replacement`."
    co_text = ("No two tendons share a hole." if not co else
               "Coincidences of the routing (the solver treats tendons as independent force lines; a physical robot "
               "would need the tendons concerned in one hole): " + "; ".join(_co_text(c) for c in co) + ".")
    return f"""# {cfg.name}: simulated ground truth

{cfg.description.strip()}
Generated with the MATLAB generator of crest (`matlab/gt/`).

## Files

| File | Format | Content |
|---|---|---|
| `gt.bin` | (a) simulated GT batch | {len(cert)} runs, {g['samples_per_run']} samples each: arclength, position, rotation, strain |
| `loads.csv` | (h) load cases | Tendon tensions, tip force (base frame), and `source` of each case |
| `certificate.csv` | (g) GT certificate | Certification of each equilibrium (`crest_solve_certified.m`) |
| `robot.yaml` | `crest/robot/v1` | Robot file used for the generation |
| `generation.json` | `crest/gt-generation/v1` | MATLAB version, options, timing, replacements |
| `routing.png` | image | Undeformed routing (radial positions scaled by 2, visual only) |
| `manifest.yaml` | `crest/dataset/v1` | Sizes, SHA-256, content, provenance |

Byte layouts: `docs/data_formats.md`. Units are SI; strains are stored as $[u; v]$; rotations are column-major; the base frame is the world frame and the backbone tangent is the local $+z$ axis.

## Robot

Length $L = {cfg.backbone.length:g}$ m; {cfg.disks.count} disks at $s_k = kL/{cfg.disks.count}$, $k = 1, \\dots, {cfg.disks.count}$; backbone {cs_text}.
Hole angle at disk $k$: $\\theta_0 + \\text{{turns}} \\cdot (k/{cfg.disks.count}) \\cdot 2\\pi$; base holes at $\\theta_0$.

| Tendon | Radius (mm) | $\\theta_0$ | Turns |
|---|---|---|---|
{rows}

![Routing](routing.png)

{co_text}

## Generation

- Solver: `crest_tdcr_solve_1seg.m` (subsegment Cosserat-rod model, VCref of Rao et al. [2] extended to per-disk hole positions), `fsolve` (function tolerance 1e-4, at most 3500 evaluations) on the disk equilibria, `ode45` (absolute tolerance 1e-6, relative tolerance 1e-3) on 25 points per subsegment; MATLAB {gen['matlab_version']}.
- Load cases: {load_text}; {ranges}.
- Certification: `crest_solve_certified.m` with `prefer = '{gg.certification.prefer}'`; {repl_text}
- Certificate: {n_ok} of {len(cert)} runs certified, maximum absolute residual {max(c.max_abs_res for c in cert):.3g}; {n_dir} direct-solve and {len(cert) - n_dir} continuation equilibria; bistable runs: {', '.join(map(str, bist)) if bist else 'none'}.
- Sources of the cases: {', '.join(f'{k} {v}' for k, v in sorted(src_counts.items()))}.

## Arclength grid

Each run has {g['samples_per_run']} samples on $[0, L]$; the stored arclengths differ from the uniform grid by at most {g['max_dev_from_grid_m']:.2g} m and between runs by at most {g['max_dev_between_runs_m']:.2g} m; the last sample is $s = {g['last_s']!r}$ m.

## References

[1] L. Ticozzi, S. Dash, Y. Liu, P. A. Vela, and P. Tsiotras, "Factor graph-based continuum robot state estimation with Magnus expansion priors," arXiv:2604.15619, 2026.

[2] P. Rao, Q. Peyron, S. Lilge, and J. Burgner-Kahrs, "How to model tendon-driven continuum robots and benchmark modelling performance," *Front. Robot. AI*, vol. 7, 2021, doi: 10.3389/frobt.2020.630245.
"""


def certificate_summary(folder: PathLike) -> Dict[str, object]:
    """One-line summary of a generator output or dataset folder: runs, certified runs, returned
    equilibria, bistable runs, largest final residual, replacements (from generation.json, if any)."""
    folder = Path(folder)
    cert = tables.read_certificate(folder / "certificate.csv")
    out: Dict[str, object] = {
        "n_runs": len(cert), "n_certified": sum(c.certified for c in cert),
        "n_direct": sum(c.returned == "direct" for c in cert),
        "n_continuation": sum(c.returned == "continuation" for c in cert),
        "bistable_runs": [c.run_id for c in cert if c.bistable],
        "max_abs_res": max(c.max_abs_res for c in cert)}
    g = folder / "generation.json"
    if g.is_file():
        rep = json.loads(g.read_text()).get("replacements") or []
        if isinstance(rep, dict):  # jsonencode writes a 1x1 struct array as an object
            rep = [rep]
        out["replaced_runs"] = [r["run_id"] for r in rep]
        out["replacement_attempts"] = [r["attempts"] for r in rep]
    return out


# ---------------------------------------------------------------------------------------------
# Comparison with a shipped dataset
# ---------------------------------------------------------------------------------------------

def compare_datasets(gen_dir: PathLike, dataset_dir: PathLike) -> Dict[str, object]:
    """Compare a generator output with a shipped dataset: gt.bin bytes and, if they differ, the
    largest position and rotation-entry differences; certificate values; load-case values."""
    gen_dir, dataset_dir = Path(gen_dir), Path(dataset_dir)
    out: Dict[str, object] = {}
    a, b = gen_dir / "gt.bin", dataset_dir / "gt.bin"
    ra, rb = binary.read_gt_batch(a), binary.read_gt_batch(b)
    ids_a, ids_b = [r.run_id for r in ra], [r.run_id for r in rb]
    k = len(ids_a)
    # A generation of the first k load cases is compared with the first k runs of the dataset:
    # the expected bytes are format (a) written for those runs.
    subset = k < len(ids_b) and ids_a == ids_b[:k]
    if subset:
        rb = rb[:k]
        expected = binary.serialize_gt_batch(rb)
        out["subset"] = {"runs_compared": k, "runs_in_dataset": len(ids_b), "run_ids": ids_a}
    else:
        expected = b.read_bytes()
    out["gt_identical"] = a.read_bytes() == expected
    out["gt_sha256"] = {"generated": _sha256(a), "shipped": _sha256(b)}
    if not out["gt_identical"]:
        if [r.run_id for r in ra] == [r.run_id for r in rb] and all(len(x.records) == len(y.records) for x, y in zip(ra, rb)):
            dp = max(float(np.max(np.linalg.norm(x.records.data["p"] - y.records.data["p"], axis=1))) for x, y in zip(ra, rb))
            dr = max(float(np.max(np.abs(x.records.data["R"] - y.records.data["R"]))) for x, y in zip(ra, rb))
            ds = max(float(np.max(np.abs(x.records.data["strain"] - y.records.data["strain"]))) for x, y in zip(ra, rb))
            diff_runs = [x.run_id for x, y in zip(ra, rb) if x.records.data.tobytes() != y.records.data.tobytes()]
            out.update({"max_pos_diff_m": dp, "max_rot_entry_diff": dr, "max_strain_diff": ds, "runs_differing": diff_runs})
        else:
            out["comparable"] = False
    ca, cb = tables.read_certificate(gen_dir / "certificate.csv"), tables.read_certificate(dataset_dir / "certificate.csv")
    if subset:
        cb = cb[:k]
    out["certificate_equal"] = len(ca) == len(cb) and all(_row_eq(x, y) for x, y in zip(ca, cb))
    if not out["certificate_equal"]:
        out["certificate_differences"] = [{"run_id": x.run_id, "generated": x.__dict__, "shipped": y.__dict__}
                                          for x, y in zip(ca, cb) if not _row_eq(x, y)][:10]
    la, lb = tables.read_load_cases(gen_dir / "loads.csv"), tables.read_load_cases(dataset_dir / "loads.csv")
    if subset:
        lb = lb[:k]
    out["loads_equal"] = [(x.run_id, x.tendon_tensions, x.tip_force) for x in la] == \
                         [(y.run_id, y.tendon_tensions, y.tip_force) for y in lb]
    cert_b = (dataset_dir / "certificate.csv").read_bytes()
    if subset:
        cert_b = b"".join(cert_b.splitlines(keepends=True)[:k + 1])
    out["certificate_bytes_identical"] = (gen_dir / "certificate.csv").read_bytes() == cert_b
    return out


def _row_eq(x, y) -> bool:
    """Field-wise equality with NaN equal to NaN (direct_max_dp_m of runs without a direct solution)."""
    for k, v in x.__dict__.items():
        w = y.__dict__[k]
        if isinstance(v, float) and isinstance(w, float) and np.isnan(v) and np.isnan(w):
            continue
        if v != w:
            return False
    return True
