"""Command-line interface `crest`.

    crest doctor [--bin-dir DIR] [--no-data] [--matlab PATH] [--blender PATH] [--versions]
    crest wizard [-o RUN.yaml] [--run]
    crest methods list | crest methods info NAME
    crest run RUN.yaml [--methods M ...] [--non-interactive] [--snap-to-disks]
    crest synthesize RUN.yaml [-o SET.json] [--snap-to-disks]
    crest estimate RUN.yaml [--measurements SET.json] [--methods M ...] [--non-interactive]
    crest evaluate RESULTS
    crest plot RESULTS... [--figures F1 F3 ...] [--run-id ID] [--cmap jet] [--out DIR]
    crest compare RESULTS... [--table markdown|latex]
    crest render RESULTS... [--run-id ID ...] [--mode single|batch] [--preset paper|studio|dark] [--preview]
    crest gt generate ROBOT.yaml [--loads CSV] [--matlab PATH] [--out DIR] [--dataset DIR] ...
    crest datasets list | crest datasets info NAME [--verify]
    crest paper reproduce [--subset sim|exp|sensitivity] [--entries PATTERN ...] [--out DIR] [--plots]

A run estimates with one or more methods (method sets, preset names, or method files; see
`crest methods list`) on one shared measurement set; RESULTS is a run folder or one of its method
folders. Every command accepts `--bin-dir` (else `$CREST_BIN_DIR`, else `build/conda/bin`). Exit
status: 0 success, 1 failure, 2 usage or configuration error.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Callable, List, Optional

from crest import __version__

EXIT_OK, EXIT_FAIL, EXIT_USAGE = 0, 1, 2
class CliError(Exception):
    pass


def _err(msg: str) -> None:
    print(f"crest: error: {msg}", file=sys.stderr)


PROMPT_SETS = ("proposed", "baseline", "proposed-vs-baseline", "paper", "all-bases", "all")


def prompt_methods(ask: Optional[Callable[[str], str]] = None, echo: Callable[[str], None] = print) -> List[str]:
    """The method question: which methods to estimate with; the proposed method with linear
    FEM bases (M2 of [Ticozzi2026]) is the default. Answers: a number, a set name, or preset names."""
    from crest import estimate
    ask = ask or input
    echo("The run file names no method. Choose what to estimate with (`crest methods list` describes each method):")
    for i, k in enumerate(PROMPT_SETS, 1):
        echo(f"  {i}. {k}: {estimate.METHOD_SET_HELP[k]}")
    echo("  or one or more preset names separated by spaces (for example M3_bspline B_baseline)")
    presets = set(estimate.method_presets())
    while True:
        try:
            a = ask("Methods [proposed]: ").strip()
        except EOFError:
            raise CliError("no method given and no answer on standard input; pass --methods "
                           "(for example --methods proposed or --methods proposed-vs-baseline)") from None
        if a == "":
            return ["proposed"]
        if a.isdigit() and 1 <= int(a) <= len(PROMPT_SETS):
            return [PROMPT_SETS[int(a) - 1]]
        words = a.replace(",", " ").split()
        if all(w in estimate.METHOD_SETS or w in presets for w in words):
            return words
        echo("  please answer a number, a set name, or preset names")


def _resolve(args, need_method: bool, ask: Optional[Callable[[str], str]] = None):
    from crest import config
    cfg = config.load_run(args.run)
    methods = getattr(args, "methods", None)
    if need_method and not methods and not cfg.methods:
        if getattr(args, "non_interactive", False):
            raise CliError(f"{args.run} names no method; pass --methods (for example proposed, baseline, "
                           "proposed-vs-baseline, paper, all-bases, all, or preset names), or add `methods:` to the run file")
        methods = prompt_methods(ask)
    return config.resolve(cfg, args.run, methods_override=methods)


def _results_dirs(paths: List[str]) -> List[Path]:
    """Run folders expand to their method folders; method folders stay as they are."""
    from crest import runner
    out: List[Path] = []
    for p in paths:
        ds = runner.method_dirs(p)
        if not ds:
            raise CliError(f"{p} is neither a crest run output nor a crest_estimate output")
        out += ds
    return out


# --- commands ----------------------------------------------------------------------------------

def cmd_doctor(a) -> int:
    from crest import doctor
    return doctor.run(bin_directory=a.bin_dir, verify_data=not a.no_data, matlab=a.matlab, blender=a.blender,
                      probe_versions=a.versions)


def cmd_wizard(a) -> int:
    from crest import wizard
    path = wizard.Wizard().run(a.output)
    if a.run or (sys.stdin.isatty() and wizard.Wizard().yes("Run it now?", False)):
        return cmd_run(argparse.Namespace(run=str(path), methods=None, non_interactive=True, snap_to_disks=False,
                                          bin_dir=a.bin_dir))
    print(f"run it with: crest run {path}")
    return EXIT_OK


def cmd_methods(a) -> int:
    from crest import estimate
    presets = estimate.method_presets()
    if a.action == "list":
        print("Method presets (configs/methods/):")
        for name, p in presets.items():
            m = estimate.load_method(p)
            print(f"  {name:16s} {m.display:16s} {m.description or ''}")
        print("Method sets (use in `methods:` or --methods):")
        for k, v in estimate.METHOD_SETS.items():
            print(f"  {k:22s} {', '.join(v)}: {estimate.METHOD_SET_HELP[k]}")
        return EXIT_OK
    if not a.name:
        raise CliError("methods info needs a preset or set name")
    if a.name in estimate.METHOD_SETS:
        print(f"set {a.name}: {', '.join(estimate.METHOD_SETS[a.name])}\n{estimate.METHOD_SET_HELP[a.name]}")
        return EXIT_OK
    if a.name not in presets:
        raise CliError(f"no method preset or set named {a.name!r}; see `crest methods list`")
    print(presets[a.name].read_text(), end="")
    blk = estimate.resolve_method(estimate.load_method(presets[a.name]))
    print(f"# resolved: {json.dumps(blk)}")
    return EXIT_OK


def cmd_run(a, ask: Optional[Callable[[str], str]] = None) -> int:
    from crest import runner
    rr = _resolve(a, need_method=True, ask=ask)
    s = runner.run(rr, a.bin_dir, snap_to_disks=a.snap_to_disks)
    print(f"crest run: {len(rr.methods)} method(s); outputs in {rr.output_dir}")
    return EXIT_OK if s["ok"] else EXIT_FAIL


def cmd_synthesize(a) -> int:
    from crest import runner
    rr = _resolve(a, need_method=False)
    out = runner.run_synthesize_stage(rr, a.output, a.snap_to_disks, a.bin_dir)
    print(f"crest synthesize: measurement set written to {out}")
    return EXIT_OK


def cmd_estimate(a, ask: Optional[Callable[[str], str]] = None) -> int:
    from crest import runner
    rr = _resolve(a, need_method=True, ask=ask)
    s = runner.run_estimate_stage(rr, a.measurements, a.bin_dir)
    print(f"crest estimate: {len(rr.methods)} method(s); outputs in {rr.output_dir}")
    return EXIT_OK if s["ok"] else EXIT_FAIL


def cmd_evaluate(a) -> int:
    from crest import metrics
    ok = True
    for res in _results_dirs([a.results]):
        ev = metrics.evaluate(res)
        print(f"{res.name}: {metrics.summary_line(ev)}")
        for m in ev["mismatches"][:20]:
            print(f"  mismatch {m['field']}: python {m['python']}, metrics.json {m['cpp']}")
        for m in ev["iteration_mismatches"]:
            print(f"  {m}")
        ok = ok and ev["ok"] is not False
    return EXIT_OK if ok else EXIT_FAIL


def cmd_plot(a) -> int:
    from crest import plotting, runner
    dirs = _results_dirs(a.results)
    first = Path(a.results[0])
    out = Path(a.out) if a.out else (first if runner.is_run_output(first) else dirs[0]) / "figures"
    try:
        written = plotting.default_figures(dirs, out, a.figures, a.run_id, a.cmap, tuple(a.formats))
    except ValueError as e:
        raise CliError(str(e)) from None
    for fid, files in written.items():
        for f in files:
            print(f"{fid}: {f}")
    if not written:
        print("crest plot: no figure applies to these results")
    return EXIT_OK


def cmd_compare(a) -> int:
    from crest import compare
    print(compare.compare_table(_results_dirs(a.results), a.table), end="")
    return EXIT_OK


def cmd_render(a) -> int:
    from crest import blender, runner
    dirs = _results_dirs(a.results)
    first = Path(a.results[0])
    out = Path(a.out) if a.out else (first if runner.is_run_output(first) else dirs[0]) / "renders"
    vmax = "auto" if a.vmax == "auto" else float(a.vmax)
    kw = dict(run_ids=a.run_id, mode=a.mode, layout=a.layout, quantity=a.quantity, coloring=a.coloring,
              variant=a.variant, preset=a.preset, cmap=a.cmap, vmax=vmax, azimuth=a.azimuth, elevation=a.elevation,
              projection=a.projection, size=a.size, preview=a.preview, width_px=a.width, markers=not a.no_markers,
              show_disks_in_batch=a.disks, engine=a.engine, samples=a.samples, transparent=a.transparent,
              hdri=a.hdri, view_transform=a.view_transform)
    try:
        s = blender.render(dirs, out, name=a.name, blender=a.blender, bpy_python=a.bpy_python, device=a.device,
                           save_blend=a.save_blend, scene_only=a.scene_only, **kw)
    except ValueError as e:
        raise CliError(str(e)) from None
    except blender.driver.BlenderNotFound as e:
        print(f"crest render: {e}")
        return EXIT_FAIL
    except RuntimeError as e:
        print(f"crest render: {e}")
        return EXIT_FAIL
    print(f"scene: {s['scene']}")
    if s["image"]:
        r = s["result"]
        for w in r["warnings"]:
            print(f"warning: {w}")
        print(f"render: {s['image']} (Blender {r['blender_version']}, {r['engine']}, {r['device']}, "
              f"{r['render_seconds']} s)")
    return EXIT_OK


def cmd_gt_generate(a) -> int:
    from crest import gt, robot
    import tempfile
    import yaml
    rpath = Path(a.robot).resolve()
    cfg = robot.load_robot(rpath)
    work = Path(a.work or tempfile.mkdtemp(prefix=f"crest-gt-{cfg.name}-")).resolve()
    work.mkdir(parents=True, exist_ok=True)
    if a.loads:
        raw = yaml.safe_load(rpath.read_text())
        raw.setdefault("gt_generation", {})["load_cases"] = str(Path(a.loads).resolve())
        raw["gt_generation"].pop("seed", None)
        rpath_eff = work / rpath.name
        rpath_eff.write_text(yaml.safe_dump(raw, sort_keys=False))
        robot.load_robot(rpath_eff)
    else:
        rpath_eff = rpath
    out = Path(a.out).resolve() if a.out else work / "gen"
    fields = (["'parallel', false"] if a.serial else []) + ([f"'n_runs', {a.n_runs}"] if a.n_runs else [])
    res = gt.generate(rpath_eff, out, work, work / "matlab.log", matlab=a.matlab,
                      overrides=f"struct({', '.join(fields)})" if fields else None)
    print(json.dumps(res, default=str))
    if not res["ok"]:
        print(f"crest gt generate: MATLAB did not produce {out / 'generation.json'}; log: {work / 'matlab.log'}")
        return EXIT_FAIL
    s = gt.certificate_summary(out)
    print(f"certificate: {s['n_certified']} of {s['n_runs']} runs certified")
    if a.dataset:
        p = gt.package(out, rpath_eff, a.dataset, overwrite=a.overwrite)
        print(f"dataset written: {p}")
    return EXIT_OK


def cmd_datasets(a) -> int:
    from crest import datasets
    if a.action == "list":
        for d in datasets.list_datasets():
            c = d.manifest.content
            print(f"{d.name:18s} {d.manifest.kind:12s} {c.n_runs:3d} runs  "
                  f"{'local only  ' if d.manifest.local_only else ''}{d.path}")
        return EXIT_OK
    if not a.name:
        raise CliError("datasets info needs a dataset name")
    try:
        d = datasets.load(a.name)
    except KeyError as e:
        raise CliError(str(e).strip("'\"")) from None
    m = d.manifest
    print(f"name: {m.name}\nkind: {m.kind}\npath: {d.path}\ndescription: {m.description}")
    print("content: " + json.dumps(m.content.model_dump(), default=str))
    print("files: " + ", ".join(f"{k}={v.path}" for k, v in m.files.items()))
    if m.notice:
        print(f"notice: {m.notice}")
    if a.verify:
        probs = datasets.verify(d)
        print("verify: ok" if not probs else "verify: " + "; ".join(probs))
        return EXIT_OK if not probs else EXIT_FAIL
    return EXIT_OK


def cmd_paper(a) -> int:
    from crest import paper
    out = Path(a.out) if a.out else Path("results") / "paper_reproduce"
    try:
        r = paper.reproduce(out, a.subset, a.entries, a.bin_dir, keep_outputs=not a.discard_outputs, plots=a.plots)
    except ValueError as e:
        raise CliError(str(e)) from None
    print(f"crest paper reproduce: {'passed' if r['passed'] else 'FAILED'}; report in {out / 'paper_reproduce.md'}")
    return EXIT_OK if r["passed"] else EXIT_FAIL


# --- parser ------------------------------------------------------------------------------------

def parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(prog="crest", description="Continuum-robot state estimation (crest).")
    ap.add_argument("--version", action="version", version=f"crest {__version__}")
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--bin-dir", help="folder of the C++ applications (default $CREST_BIN_DIR or build/conda/bin)")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("doctor", parents=[common], help="check the installation")
    p.add_argument("--no-data", action="store_true", help="skip the dataset verification")
    p.add_argument("--matlab"); p.add_argument("--blender")
    p.add_argument("--versions", action="store_true", help="also start Blender to read its version")
    p.set_defaults(func=cmd_doctor)

    p = sub.add_parser("methods", help="method presets and method sets")
    p.add_argument("action", choices=["list", "info"]); p.add_argument("name", nargs="?")
    p.set_defaults(func=cmd_methods)

    p = sub.add_parser("wizard", parents=[common], help="create a run file interactively")
    p.add_argument("-o", "--output", help="run file to write"); p.add_argument("--run", action="store_true")
    p.set_defaults(func=cmd_wizard)

    for name, func, hlp in (("run", cmd_run, "synthesize, estimate, evaluate"),
                            ("estimate", cmd_estimate, "estimation stage")):
        p = sub.add_parser(name, parents=[common], help=hlp)
        p.add_argument("run", metavar="RUN.yaml")
        p.add_argument("--methods", "--method", nargs="+", dest="methods", metavar="M",
                       help="method sets, presets, or files (overrides the run file); see `crest methods list`")
        p.add_argument("--non-interactive", action="store_true", help="never prompt; a missing method is an error")
        if name == "run":
            p.add_argument("--snap-to-disks", action="store_true", help="move every sensor to the nearest disk")
        else:
            p.add_argument("--measurements", help="measurement set (default: the run file's, else the synthesize stage file)")
        p.set_defaults(func=func)

    p = sub.add_parser("synthesize", parents=[common], help="measurement synthesis stage")
    p.add_argument("run", metavar="RUN.yaml"); p.add_argument("-o", "--output")
    p.add_argument("--snap-to-disks", action="store_true")
    p.set_defaults(func=cmd_synthesize)

    p = sub.add_parser("evaluate", help="recompute the metrics in Python and compare with metrics.json")
    p.add_argument("results"); p.set_defaults(func=cmd_evaluate)

    p = sub.add_parser("plot", help="figures of a run folder (or of method folders)")
    p.add_argument("results", nargs="+")
    p.add_argument("--figures", nargs="*", help="figure ids F1 F2 F3 F4 F6 F7 (default: every figure that applies)")
    p.add_argument("--run-id", type=int, help="run of F4 (default: first estimated run) and F7 (default: all runs)")
    p.add_argument("--cmap", default="jet", help="error colormap: jet (default), viridis, cividis, turbo, plasma")
    p.add_argument("--out", help="output folder (default: figures/ of the run folder)")
    p.add_argument("--formats", nargs="+", default=["pdf", "png"])
    p.set_defaults(func=cmd_plot)

    p = sub.add_parser("compare", help="summary table of run folders or method folders")
    p.add_argument("results", nargs="+"); p.add_argument("--table", choices=["markdown", "latex"], default="markdown")
    p.set_defaults(func=cmd_compare)

    p = sub.add_parser("render", help="Blender renders of run folders or method folders (Blender 4.2 LTS)")
    p.add_argument("results", nargs="+")
    p.add_argument("--run-id", type=int, nargs="+", help="runs to render (default: the first estimated run)")
    p.add_argument("--mode", choices=["single", "batch"], help="one run with the full GT robot, or many runs overlaid")
    p.add_argument("--layout", choices=["side-by-side", "overlay"], default="side-by-side",
                   help="several methods: one panel each, or overlaid in their method colors")
    p.add_argument("--preset", choices=["paper", "studio", "dark"], default="dark")
    p.add_argument("--variant", choices=["thick-estimate", "ghost-gt"], default="thick-estimate",
                   help="occlusion variant")
    p.add_argument("--coloring", choices=["continuous", "section"], default="continuous")
    p.add_argument("--quantity", choices=["position", "orientation"], default="position")
    p.add_argument("--cmap", default="jet"); p.add_argument("--vmax", default="auto", help="color scale maximum or auto")
    p.add_argument("--size", choices=["column", "double", "hd"], default="double")
    p.add_argument("--width", type=int, help="image width in pixels (overrides --size)")
    p.add_argument("--azimuth", type=float); p.add_argument("--elevation", type=float)
    p.add_argument("--projection", choices=["persp", "ortho"])
    p.add_argument("--engine", choices=["cycles", "eevee"], default="cycles")
    p.add_argument("--samples", type=int); p.add_argument("--transparent", action="store_true")
    p.add_argument("--hdri", help="environment image (never bundled)")
    p.add_argument("--view-transform", default="Standard", help="Standard (faithful colormap colors), AgX, Filmic")
    p.add_argument("--no-markers", action="store_true"); p.add_argument("--disks", action="store_true",
                                                                         help="batch mode: draw the disks too")
    p.add_argument("--preview", action="store_true", help="half resolution, 32 samples")
    p.add_argument("--blender", help="Blender executable"); p.add_argument("--bpy-python",
                                                                    help="Python 3.11 interpreter with bpy==4.2.*")
    p.add_argument("--device", choices=["auto", "cpu"], default="auto")
    p.add_argument("--out"); p.add_argument("--name"); p.add_argument("--save-blend", action="store_true")
    p.add_argument("--scene-only", action="store_true", help="write scene.json without running Blender")
    p.set_defaults(func=cmd_render)

    p = sub.add_parser("gt", help="simulated ground truth (MATLAB)")
    gsub = p.add_subparsers(dest="gt_cmd", required=True)
    g = gsub.add_parser("generate", help="generate GT for a robot file")
    g.add_argument("robot", metavar="ROBOT.yaml"); g.add_argument("--loads", help="load-case CSV (overrides the robot file)")
    g.add_argument("--matlab"); g.add_argument("--out", help="generator output folder (must not exist)")
    g.add_argument("--work", help="work folder (robot JSON, MATLAB log)")
    g.add_argument("--dataset", help="package the output into this dataset folder")
    g.add_argument("--overwrite", action="store_true"); g.add_argument("--serial", action="store_true")
    g.add_argument("--n-runs", type=int)
    g.set_defaults(func=cmd_gt_generate)

    p = sub.add_parser("datasets", help="dataset registry")
    p.add_argument("action", choices=["list", "info"]); p.add_argument("name", nargs="?")
    p.add_argument("--verify", action="store_true")
    p.set_defaults(func=cmd_datasets)

    p = sub.add_parser("paper", parents=[common], help="reproduce the reference publication")
    psub = p.add_subparsers(dest="paper_cmd", required=True)
    r = psub.add_parser("reproduce", parents=[common], help="the evaluation of the paper from the shipped measurement sets")
    r.add_argument("--subset", choices=["sim", "exp", "sensitivity"])
    r.add_argument("--entries", nargs="*", help="entry id patterns (fnmatch), for example 'sim-S3-*'")
    r.add_argument("--out", help="output folder (default results/paper_reproduce)")
    r.add_argument("--discard-outputs", action="store_true", help="delete each entry's outputs after comparing")
    r.add_argument("--plots", action="store_true",
                   help="figures per simulated scenario and per experimental scenario and tag (OUT/figures/<group>/)")
    r.set_defaults(func=cmd_paper)
    return ap


def main(argv: Optional[List[str]] = None) -> int:
    a = parser().parse_args(argv)
    if not hasattr(a, "bin_dir"):
        a.bin_dir = None
    from crest import config, runner, wizard
    from pydantic import ValidationError
    try:
        return a.func(a)
    except (CliError, config.ResolveError, wizard.WizardAbort) as e:
        _err(str(e))
        return EXIT_USAGE
    except ValidationError as e:
        _err(f"invalid configuration:\n{e}")
        return EXIT_USAGE
    except FileNotFoundError as e:
        _err(str(e))
        return EXIT_USAGE
    except runner.RunError as e:
        _err(str(e))
        return EXIT_FAIL


if __name__ == "__main__":
    sys.exit(main())
