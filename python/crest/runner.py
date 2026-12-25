"""Locating and calling the C++ applications; the `crest run` pipeline.

The applications are looked up in `--bin-dir`, else `$CREST_BIN_DIR`, else `build/conda/bin` of the
repository (`crest.estimate.bin_dir`). A published-setup build is driven by pointing `CREST_BIN_DIR`
at its `bin` folder.

Pipeline of a run (one or more methods):
1. the shared measurement set `OUT/measurements.json`: synthesized (`crest_synthesize`), or copied
   from the run file's `measurements`;
2. per method, `crest_estimate` into `OUT/<method name>/`, then the Python recomputation of the
   metrics (`crest.metrics`, `evaluation.json`);
3. the summary tables of all methods (`summary.md`, `summary.tex`) and the figures
   (`crest.plotting`, `figures/`), which compare the methods when there are two or more.
`pipeline.json` records the resolved references and the outcome of each step; it also marks the
folder as a crest run output, the only kind of existing folder an overwrite may replace.
"""

from __future__ import annotations

import json
import shutil
import subprocess
import tempfile
from pathlib import Path
from typing import Callable, Dict, List, Optional, Union

from crest import config, estimate, metrics, synthesis

PathLike = Union[str, Path]
APPS = ("crest_synthesize", "crest_estimate", "crest_info", "crest_validate", "crest_dump")
PIPELINE_SCHEMA = "crest/pipeline/v1"
MARKER = "pipeline.json"


class RunError(RuntimeError):
    pass


def bin_dir(override: Optional[PathLike] = None) -> Path:
    return estimate.bin_dir(override)


def app(name: str, bin_directory: Optional[PathLike] = None) -> Path:
    p = bin_dir(bin_directory) / name
    if not p.is_file():
        raise RunError(f"{name} not found in {p.parent}; build the C++ applications (scripts/install.sh, or "
                       "cmake --preset conda && cmake --build build/conda) or set CREST_BIN_DIR")
    return p


def _warnings(text: str) -> List[str]:
    return [ln.strip() for ln in text.splitlines() if ln.strip().startswith("warning:")]


# --- output folder ---------------------------------------------------------------------------------

def is_run_output(folder: PathLike) -> bool:
    p = Path(folder) / MARKER
    try:
        return p.is_file() and json.loads(p.read_text()).get("schema") == PIPELINE_SCHEMA
    except (OSError, ValueError):
        return False


def method_dirs(folder: PathLike) -> List[Path]:
    """The crest_estimate outputs of a run folder, in the order of its pipeline.json (else by name);
    a crest_estimate output itself is returned as it is."""
    folder = Path(folder)
    if (folder / "run.resolved.json").is_file():
        return [folder]
    names: List[str] = []
    if is_run_output(folder):
        names = [m["name"] for m in json.loads((folder / MARKER).read_text())["resolved"].get("methods", [])]
    dirs = [folder / n for n in names if (folder / n / "run.resolved.json").is_file()]
    if not dirs:
        dirs = sorted(p.parent for p in folder.glob("*/run.resolved.json"))
    return dirs


def prepare_output(rr: config.ResolvedRun, overwrite: bool, keep_measurements: bool = False) -> None:
    """Create the run folder. An existing non-empty folder is replaced only with `overwrite` and only
    if it is a crest run output; `keep_measurements` keeps its shared set (stage commands)."""
    out = rr.output_dir
    if out.exists() and any(out.iterdir()):
        if not is_run_output(out):
            raise RunError(f"output directory {out} exists and is not a crest run output; it is not replaced")
        if not overwrite and not keep_measurements:
            raise RunError(f"output directory {out} exists (set output.overwrite: true to replace it)")
        if not keep_measurements:
            shutil.rmtree(out)
    out.mkdir(parents=True, exist_ok=True)


def _summary(rr: config.ResolvedRun, steps: Optional[dict] = None) -> dict:
    p = rr.output_dir / MARKER
    old = json.loads(p.read_text()) if is_run_output(rr.output_dir) else {}
    s = {"schema": PIPELINE_SCHEMA, "name": rr.config.name, "data_mode": rr.config.data.mode,
         "resolved": config.describe(rr), "steps": {**old.get("steps", {}), **(steps or {})}}
    if not rr.methods and old.get("resolved", {}).get("methods"):
        s["resolved"]["methods"] = old["resolved"]["methods"]
    return s


def _write_summary(rr: config.ResolvedRun, s: dict) -> None:
    (rr.output_dir / MARKER).write_text(json.dumps(s, indent=1, default=str) + "\n")


# --- steps -----------------------------------------------------------------------------------------

def synthesize(rr: config.ResolvedRun, out: PathLike, snap_to_disks: bool = False,
               bin_directory: Optional[PathLike] = None) -> dict:
    """Synthesize the run's measurement set into `out` after the scenario-robot consistency check."""
    sc = rr.scenario
    if sc is None:
        raise RunError("the run has no scenario to synthesize from")
    if snap_to_disks:
        sc = config.snap_to_disks(sc, rr.dataset)
    chk = config.check_sensors(sc, rr.dataset, config.nodes_for_validator(rr))
    if chk["errors"]:
        hint = ("" if snap_to_disks or rr.dataset.manifest.kind != "simulated" else
                "\nhint: place the sensors on GT samples, for example at the disks; `--snap-to-disks` moves every "
                "sensor to the nearest disk")
        raise RunError("scenario does not fit the dataset:\n  " + "\n  ".join(chk["errors"]) + hint)
    req = config.synthesis_request(rr, sc)
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    try:
        stdout = synthesis.run_synthesize(req, out, exe=app("crest_synthesize", bin_directory))
    except RuntimeError as e:
        raise RunError(str(e)) from None
    return {"set": str(out), "request": req, "scenario": sc.name, "consistency_warnings": chk["warnings"],
            "warnings": _warnings(stdout), "stdout": stdout}


def stage_measurements(rr: config.ResolvedRun, snap_to_disks: bool = False, bin_directory: Optional[PathLike] = None,
                       echo: Callable[[str], None] = print) -> dict:
    """Write the shared set OUT/measurements.json: a copy of the run's set, or a synthesized one."""
    target = rr.shared_measurements
    if rr.measurements_path is not None:
        from crest.io import measurements as mio
        mio.read(rr.measurements_path)                      # validate before copying
        shutil.copyfile(rr.measurements_path, target)
        echo(f"measurements: {rr.measurements_path} (existing set)")
        return {"copied_from": str(rr.measurements_path)}
    tmp = Path(tempfile.mkdtemp(prefix="crest-synth-"))
    try:
        s = synthesize(rr, tmp / "measurements.json", snap_to_disks, bin_directory)
        shutil.copyfile(tmp / "measurements.json", target)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    (rr.output_dir / "synthesis.request.json").write_text(json.dumps(s["request"], indent=1) + "\n")
    for w in s["consistency_warnings"]:
        echo(f"note: {w}")
    echo(f"synthesize: scenario {s['scenario']}, {len(json.loads(target.read_text())['runs'])} runs")
    return {k: s[k] for k in ("scenario", "consistency_warnings", "warnings")}


def estimate_method(rr: config.ResolvedRun, method: estimate.MethodConfig, measurements: PathLike,
                    bin_directory: Optional[PathLike] = None) -> dict:
    """crest_estimate for one method into OUT/<method name>/, then the Python evaluation."""
    req = config.estimate_request(rr, method, measurements)
    req_dir = Path(tempfile.mkdtemp(prefix="crest-request-"))
    try:
        app("crest_estimate", bin_directory)
        p = estimate.run_estimate(req, req_dir / "request.json", bin_directory, check=False)
    finally:
        shutil.rmtree(req_dir, ignore_errors=True)
    if p.returncode != 0:
        raise RunError(f"crest_estimate failed for {method.name} ({p.returncode}): {p.stderr.strip()}")
    d = rr.method_dir(method)
    (d / "request.json").write_text(json.dumps(req, indent=1) + "\n")
    ev = metrics.evaluate(d)
    return {"dir": str(d), "stdout": p.stdout, "warnings": len(_warnings(p.stdout)),
            "evaluation": {"ok": ev["ok"], "max_abs_diff": ev["max_abs_diff"], "notes": ev["notes"]},
            "summary_line": metrics.summary_line(ev)}


def estimate_all(rr: config.ResolvedRun, measurements: PathLike, bin_directory: Optional[PathLike] = None,
                 echo: Callable[[str], None] = print, verbose: bool = True) -> Dict[str, dict]:
    if not rr.methods:
        raise RunError("the run has no method")
    out = {}
    for i, (m, _) in enumerate(rr.methods, 1):
        echo(f"--- method {i}/{len(rr.methods)}: {m.display} ({m.name}) ---")
        r = estimate_method(rr, m, measurements, bin_directory)
        if verbose:
            echo(r["stdout"].rstrip())
        else:
            echo(r["stdout"].rstrip().splitlines()[-1])
        echo(r["summary_line"])
        out[m.name] = {k: v for k, v in r.items() if k != "stdout"}
    return out


def post_process(rr: config.ResolvedRun, echo: Callable[[str], None] = print,
                 dirs: Optional[List[Path]] = None) -> dict:
    """Summary tables of every method and, unless post.plots is none, the figures."""
    from crest import compare
    dirs = dirs or [rr.method_dir(m) for m, _ in rr.methods] or method_dirs(rr.output_dir)
    res: Dict[str, object] = {}
    (rr.output_dir / "summary.md").write_text(compare.compare_table(dirs, "markdown"))
    (rr.output_dir / "summary.tex").write_text(compare.compare_table(dirs, "latex"))
    res["tables"] = ["summary.md", "summary.tex"]
    echo((rr.output_dir / "summary.md").read_text().rstrip())
    if rr.config.post.plots == "default":
        from crest import plotting
        written = plotting.default_figures(dirs, rr.output_dir / "figures")
        res["plots"] = written
        echo(f"plots: {sum(len(v) for v in written.values())} files in {rr.output_dir / 'figures'}")
    if rr.config.post.render:
        from crest import blender
        try:
            r = blender.render(dirs, rr.output_dir / "renders")
            res["render"] = {"image": r["image"], "blender": r["result"]["blender_version"],
                             "warnings": r["result"]["warnings"]}
            echo(f"render: {r['image']}")
        except blender.driver.BlenderNotFound as e:
            res["render"] = {"skipped": str(e)}
            echo(f"render: skipped ({e})")
        except (RuntimeError, ValueError) as e:
            res["render"] = {"failed": str(e)}
            echo(f"render: failed ({e})")
    return res


def run(rr: config.ResolvedRun, bin_directory: Optional[PathLike] = None, snap_to_disks: bool = False,
        echo: Callable[[str], None] = print) -> dict:
    """The whole pipeline of a resolved run; returns the summary written to pipeline.json."""
    if not rr.methods:
        raise RunError("the run has no method")
    prepare_output(rr, rr.config.output.overwrite)
    s = _summary(rr, {"status": "running"})
    _write_summary(rr, s)
    if rr.run_file is not None:
        shutil.copyfile(rr.run_file, rr.output_dir / "run.yaml")
    s["steps"]["measurements"] = stage_measurements(rr, snap_to_disks, bin_directory, echo)
    _write_summary(rr, s)
    s["steps"]["estimate"] = estimate_all(rr, rr.shared_measurements, bin_directory, echo, verbose=len(rr.methods) == 1)
    s["steps"]["post"] = post_process(rr, echo)
    s["ok"] = all(v["evaluation"]["ok"] is not False for v in s["steps"]["estimate"].values())
    s["steps"].pop("status", None)
    _write_summary(rr, s)
    return s


def run_synthesize_stage(rr: config.ResolvedRun, out: Optional[PathLike], snap_to_disks: bool,
                         bin_directory: Optional[PathLike], echo: Callable[[str], None] = print) -> Path:
    """`crest synthesize`: the shared set of the run folder (or `out`)."""
    if out is not None:
        s = synthesize(rr, out, snap_to_disks, bin_directory)
        for w in s["consistency_warnings"] + s["warnings"]:
            echo(w if w.startswith("warning:") else f"note: {w}")
        return Path(out)
    prepare_output(rr, rr.config.output.overwrite, keep_measurements=True)
    if rr.shared_measurements.exists() and not rr.config.output.overwrite:
        raise RunError(f"{rr.shared_measurements} exists (set output.overwrite: true to replace it)")
    s = _summary(rr)
    s["steps"]["measurements"] = stage_measurements(rr, snap_to_disks, bin_directory, echo)
    _write_summary(rr, s)
    return rr.shared_measurements


def run_estimate_stage(rr: config.ResolvedRun, measurements: Optional[PathLike], bin_directory: Optional[PathLike],
                       echo: Callable[[str], None] = print) -> dict:
    """`crest estimate`: every method of the run on `measurements`, else the run file's set, else
    the shared set of the run folder; then tables and figures."""
    if measurements is not None:
        mpath = Path(measurements)
    elif rr.measurements_path is not None:
        mpath = rr.measurements_path
    else:
        mpath = rr.shared_measurements
        if not mpath.is_file():
            raise RunError(f"no measurement set: run `crest synthesize` first (writes {mpath}), "
                           "or give --measurements or `measurements:` in the run file")
    prepare_output(rr, rr.config.output.overwrite, keep_measurements=True)
    overwrite = rr.config.output.overwrite
    existing = [m.name for m, _ in rr.methods if rr.method_dir(m).exists()]
    if existing and not overwrite:
        raise RunError(f"method folders {existing} exist in {rr.output_dir} (set output.overwrite: true to replace them)")
    # methods estimated earlier in this run folder stay part of it while the measurement set is unchanged
    names = {m.name for m, _ in rr.methods}
    old = json.loads((rr.output_dir / MARKER).read_text()) if is_run_output(rr.output_dir) else {}
    earlier = [m for m in old.get("resolved", {}).get("methods", [])
               if m["name"] not in names and (rr.output_dir / m["name"] / "run.resolved.json").is_file()]
    new_set = not rr.shared_measurements.is_file() or (
        mpath.resolve() != rr.shared_measurements.resolve() and mpath.read_bytes() != rr.shared_measurements.read_bytes())
    if earlier and new_set and rr.shared_measurements.is_file():
        if not overwrite:
            raise RunError(f"{rr.output_dir} holds results of {[m['name'] for m in earlier]} on another measurement set "
                           "(set output.overwrite: true to replace them)")
        for m in earlier:
            shutil.rmtree(rr.output_dir / m["name"])
        earlier = []
    if mpath.resolve() != rr.shared_measurements.resolve():
        shutil.copyfile(mpath, rr.shared_measurements)
    s = _summary(rr)
    s["resolved"]["methods"] = earlier + s["resolved"]["methods"]
    s["steps"]["estimate"] = {**{k: v for k, v in s["steps"].get("estimate", {}).items() if k in {m["name"] for m in earlier}},
                              **estimate_all(rr, rr.shared_measurements, bin_directory, echo, verbose=len(rr.methods) == 1)}
    s["steps"]["post"] = post_process(rr, echo, [rr.output_dir / m["name"] for m in s["resolved"]["methods"]])
    s["ok"] = all(v["evaluation"]["ok"] is not False for v in s["steps"]["estimate"].values())
    _write_summary(rr, s)
    return s


def crest_info(bin_directory: Optional[PathLike] = None) -> dict:
    return json.loads(subprocess.run([str(app("crest_info", bin_directory)), "--compact"], capture_output=True,
                                     text=True, check=True).stdout)
