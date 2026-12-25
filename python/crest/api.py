"""Python API: one function per CLI command, for notebooks and scripts.

    import crest
    crest.run("configs/runs/S3.yaml")                     # measurements, every method, tables, figures
    crest.run("configs/runs/S3.yaml", methods=["paper"])  # override the run file's methods
    crest.api.synthesize("run.yaml")
    crest.api.estimate("run.yaml")
    crest.api.evaluate("results/S3")
    crest.api.compare(["results/S3"], "latex")
    crest.api.plot(["results/S3"], figures=["F3"])
    crest.api.paper_reproduce("results/paper", subset="exp")

`run` and `estimate` take the methods from the run file or from `methods` (set names, preset
names, method files; `crest.api.methods()` lists them); unlike the CLI they never prompt.
"""

from __future__ import annotations

from pathlib import Path
from typing import List, Optional, Sequence, Union

from crest import compare as _compare
from crest import config, datasets, doctor as _doctor, metrics, paper, runner

PathLike = Union[str, Path]

def _resolved(run_file: PathLike, methods: Optional[Sequence[str]]) -> config.ResolvedRun:
    if isinstance(methods, str):
        methods = [methods]
    return config.load_and_resolve(run_file, methods)


def run(run_file: PathLike, methods: Optional[Sequence[str]] = None, bin_dir: Optional[PathLike] = None,
        snap_to_disks: bool = False, echo=print) -> dict:
    """Synthesize (or copy) the measurement set, estimate with every method, evaluate, write tables
    and figures. `methods` overrides the run file: set names, preset names, or method files."""
    rr = _resolved(run_file, methods)
    if not rr.methods:
        raise runner.RunError("the run file names no method; pass methods=['proposed'] (see crest.estimate.METHOD_SETS)")
    return runner.run(rr, bin_dir, snap_to_disks, echo)


def synthesize(run_file: PathLike, out: Optional[PathLike] = None, bin_dir: Optional[PathLike] = None,
               snap_to_disks: bool = False, echo=print) -> Path:
    return runner.run_synthesize_stage(_resolved(run_file, None), out, snap_to_disks, bin_dir, echo)


def estimate(run_file: PathLike, measurements: Optional[PathLike] = None, methods: Optional[Sequence[str]] = None,
             bin_dir: Optional[PathLike] = None, echo=print) -> dict:
    rr = _resolved(run_file, methods)
    if not rr.methods:
        raise runner.RunError("the run file names no method; pass methods=[...]")
    return runner.run_estimate_stage(rr, measurements, bin_dir, echo)


def methods() -> dict:
    """{preset name: MethodConfig} and the method sets."""
    from crest import estimate as est
    return {"presets": {n: est.load_method(p) for n, p in est.method_presets().items()}, "sets": dict(est.METHOD_SETS)}


def evaluate(results: PathLike) -> List[dict]:
    """Evaluate every method folder of a run folder (or one method folder)."""
    return [metrics.evaluate(d) for d in runner.method_dirs(results)]


def compare(results: Sequence[PathLike], table: str = "markdown") -> str:
    return _compare.compare_table([d for r in results for d in runner.method_dirs(r)], table)


def plot(results: Sequence[PathLike], out: Optional[PathLike] = None, figures: Optional[Sequence[str]] = None,
         run_id: Optional[int] = None, error_cmap: str = "jet") -> dict:
    from crest import plotting
    dirs = [d for r in results for d in runner.method_dirs(r)]
    first = Path(results[0])
    out = Path(out) if out else (first if runner.is_run_output(first) else dirs[0]) / "figures"
    return plotting.default_figures(dirs, out, figures, run_id, error_cmap)


def doctor(**kw) -> int:
    return _doctor.run(**kw)


def datasets_list() -> List[datasets.Dataset]:
    return datasets.list_datasets()


def paper_reproduce(out: PathLike, subset: Optional[str] = None, entries: Optional[Sequence[str]] = None,
                    bin_dir: Optional[PathLike] = None, echo=print, plots: bool = False) -> dict:
    return paper.reproduce(out, subset, entries, bin_dir, echo, plots=plots)


def gt_generate(robot_yaml: PathLike, out: PathLike, work: PathLike, matlab: Optional[PathLike] = None) -> dict:
    from crest import gt
    return gt.generate(robot_yaml, out, work, Path(work) / "matlab.log", matlab=matlab)
