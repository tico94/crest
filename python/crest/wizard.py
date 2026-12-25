"""`crest wizard`: interactive creation of a run file.

Questions, in order: data mode (simulated: perfect GT; experimental: real measurements with a
reconstructed GT); dataset; scenario (presets, or custom sensors with types and arclengths, or
custom active disks); methods (one proposed strain basis, one basis against the baseline, the
baseline, every strain basis, the four methods of the paper, or all; `crest methods list`); for a
single basis the estimation nodes, the basis (default `fem_linear`), and the DOFs (default M2 of [Ticozzi2026]);
runs; output directory. The wizard writes a commented YAML run file (and, for custom choices, a
scenario file and method files next to it) and offers to run it. Every answer has a default (Enter accepts it). Custom simulated
sensors are checked against the dataset; if they do not lie on GT samples, the wizard offers
to move them to the nearest disks.

Input and output go through the `ask` and `echo` callables, so tests drive the wizard with scripted
answers.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Callable, Dict, List, Optional, Sequence, Union

import yaml

from crest import config, datasets, estimate, synthesis

PathLike = Union[str, Path]
Ask = Callable[[str], str]

BASIS_HELP = {
    "fem_linear": "piecewise-linear elements, coefficients are nodal strain values (method M2 of [Ticozzi2026], default)",
    "monomial": "global polynomial in the normalized arclength per component (method M1 of [Ticozzi2026])",
    "legendre": "global Legendre polynomials P_k(2 s - 1), same span as the monomial basis",
    "bspline": "clamped cubic B-spline with a uniform knot vector (method M3 of [Ticozzi2026])",
    "fem_quadratic": "piecewise-quadratic 3-node Lagrange elements",
    "fem_cubic": "piecewise-cubic 4-node Lagrange elements",
}
DEFAULT_DOFS = {"fem_linear": [6, 6, 6, 6, 6, 6], "monomial": [5, 5, 4, 1, 2, 2], "legendre": [5, 5, 4, 1, 2, 2],
                "bspline": [8, 10, 5, 0, 0, 0], "fem_quadratic": [9, 9, 3, 0, 3, 3], "fem_cubic": [10, 10, 4, 0, 4, 4]}
METHOD_CHOICES = {
    "proposed": "the proposed method with one strain basis (basis and DOFs next; default linear FEM, M2 of [Ticozzi2026])",
    "proposed-vs-baseline": "one proposed strain basis and the baseline, on the same measurements",
    "baseline": "the baseline only [Lilge2022] (method B of [Ticozzi2026])",
    "all-bases": estimate.METHOD_SET_HELP["all-bases"],
    "paper": estimate.METHOD_SET_HELP["paper"],
    "all": estimate.METHOD_SET_HELP["all"],
}
PRESET_OF_BASIS = {("fem_linear", (6, 6, 6, 6, 6, 6)): "M2_fem_linear", ("monomial", (5, 5, 4, 1, 2, 2)): "M1_monomial",
                   ("bspline", (8, 10, 5, 0, 0, 0)): "M3_bspline", ("legendre", (5, 5, 4, 1, 2, 2)): "R_legendre",
                   ("fem_quadratic", (9, 9, 3, 0, 3, 3)): "R_fem_quadratic", ("fem_cubic", (10, 10, 4, 0, 4, 4)): "R_fem_cubic"}
SCENARIO_PRESETS = {"simulated": ["S3_position", "S1_pose", "S2_strain_pose"], "experimental": ["E1", "E2"]}


class WizardAbort(RuntimeError):
    pass


class Wizard:
    def __init__(self, ask: Optional[Ask] = None, echo: Callable[[str], None] = print):
        self._ask = ask or input
        self.echo = echo

    def ask(self, prompt: str, default: Optional[str] = None) -> str:
        try:
            a = self._ask(f"{prompt}" + (f" [{default}]" if default is not None else "") + ": ").strip()
        except EOFError:
            raise WizardAbort("input ended before the wizard finished") from None
        return a if a else (default or "")

    def choose(self, prompt: str, options: Sequence[str], default: str, help: Optional[Dict[str, str]] = None) -> str:
        for i, o in enumerate(options, 1):
            self.echo(f"  {i}. {o}" + (f": {help[o]}" if help and o in help else ""))
        while True:
            a = self.ask(prompt, default)
            if a in options:
                return a
            if a.isdigit() and 1 <= int(a) <= len(options):
                return options[int(a) - 1]
            self.echo(f"  please answer one of: {', '.join(options)} (or its number)")

    def ints(self, prompt: str, default: Sequence[int], n: Optional[int] = None) -> List[int]:
        while True:
            a = self.ask(prompt, ", ".join(str(x) for x in default))
            try:
                v = [int(x) for x in a.replace(",", " ").split()]
                if v and (n is None or len(v) == n):
                    return v
            except ValueError:
                pass
            self.echo(f"  please give {n if n else 'one or more'} integers separated by commas")

    def floats(self, prompt: str, default: Optional[str] = None) -> List[float]:
        while True:
            a = self.ask(prompt, default)
            try:
                v = [float(x) for x in a.replace(",", " ").split()]
                if v:
                    return v
            except ValueError:
                pass
            self.echo("  please give one or more numbers separated by commas")

    def yes(self, prompt: str, default: bool = False) -> bool:
        a = self.ask(prompt + " (y/n)", "y" if default else "n").lower()
        return a in ("y", "yes")

    # ---------------------------------------------------------------------------------------
    def run(self, out_file: Optional[PathLike] = None) -> Path:
        self.echo("crest wizard: creates a run file (Enter accepts the default in brackets)")
        mode = self.choose("Data mode", ["simulated", "experimental"], "simulated")
        dsets = [d.name for d in datasets.list_datasets() if d.manifest.kind == mode]
        if not dsets:
            raise WizardAbort(f"no {mode} dataset is registered")
        default_ds = "C1_helical" if "C1_helical" in dsets else dsets[0]
        ds_name = self.choose("Dataset", dsets, default_ds)
        ds = datasets.load(ds_name)
        presets = SCENARIO_PRESETS[mode] + ["custom"]
        sc_choice = self.choose("Scenario", presets, presets[0])
        custom_sc: Optional[dict] = None
        if sc_choice == "custom":
            custom_sc = self._custom_scenario(mode, ds)
        choice = self.choose("Methods", list(METHOD_CHOICES), "proposed", METHOD_CHOICES)
        nodes = 11
        custom_ms: List[dict] = []
        method_refs: List[str] = []
        if choice in ("proposed", "proposed-vs-baseline", "baseline"):
            nodes = int(self.ints("Estimation nodes (g_0 .. g_N)", [11], 1)[0])
            if choice != "baseline":
                basis = self.choose("Strain basis", list(BASIS_HELP), "fem_linear", BASIS_HELP)
                while True:
                    dofs = self.ints("DOFs per component [kx, ky, kz, px, py, pz] (0 fixes the component)",
                                     DEFAULT_DOFS[basis], 6)
                    try:
                        estimate.dofs_to_parameters(basis, dofs)
                        break
                    except ValueError as e:
                        self.echo(f"  {e}")
                preset = PRESET_OF_BASIS.get((basis, tuple(dofs)))
                if preset and nodes == 11:
                    method_refs.append(preset)
                else:
                    nm = f"{basis}_{'-'.join(map(str, dofs))}_n{nodes}"
                    method_refs.append(nm)
                    custom_ms.append({"schema": "crest/method/v1", "name": nm, "label": f"{basis}, n = {nodes}",
                                      "method": "proposed", "estimation_nodes": nodes,
                                      "proposed": {"basis": basis, "dofs_per_component": dofs, "divisions": 1,
                                                   "strain_prior_sigma": [3000, 3000, 3000, 30, 30, 30],
                                                   "magnus_sigma": 1.0e-6},
                                      "query": {"dense_points_between_nodes": 5}})
            if choice != "proposed":
                if nodes == 11:
                    method_refs.append("B_baseline")
                else:
                    nm = f"baseline_n{nodes}"
                    method_refs.append(nm)
                    custom_ms.append({"schema": "crest/method/v1", "name": nm, "label": f"Baseline, n = {nodes}",
                                      "method": "baseline", "estimation_nodes": nodes,
                                      "baseline": {"Qc_diag": [1000, 1000, 1000, 1, 1, 1], "relative_error_tol": 1.0e-9},
                                      "query": {"dense_points_between_nodes": 5}})
        else:
            method_refs = [choice]
        if custom_sc is not None:
            custom_sc = self._check_custom(custom_sc, ds, nodes)
        sc_label = custom_sc["name"] if custom_sc else sc_choice
        m_label = method_refs[0] if len(method_refs) == 1 else choice
        name = self.ask("Run name", f"{sc_label}_{m_label}")
        runs_txt = self.ask("Runs ('all' or run ids separated by commas)", "all")
        runs = "all" if runs_txt == "all" else [int(x) for x in runs_txt.replace(",", " ").split()]
        out_dir = self.ask("Output directory (relative to the working directory)", f"results/{name}")
        run_path = Path(out_file) if out_file else Path(self.ask("Run file", f"{name}.run.yaml"))
        run_path = run_path.resolve()
        run_path.parent.mkdir(parents=True, exist_ok=True)
        sc_ref = sc_choice
        if custom_sc is not None:
            sc_file = run_path.parent / f"{name}.scenario.yaml"
            sc_file.write_text("# Custom scenario written by crest wizard (schema crest/scenario/v1).\n"
                               + yaml.safe_dump(custom_sc, sort_keys=False))
            synthesis.load_scenario(sc_file)
            sc_ref = sc_file.name
            self.echo(f"written {sc_file}")
        for cm in custom_ms:
            m_file = run_path.parent / f"{name}.{cm['name']}.method.yaml"
            m_file.write_text("# Custom method written by crest wizard (schema crest/method/v1); strain-prior and Magnus\n"
                              "# sigmas, baseline Qc, and the dense output are those of [Ticozzi2026].\n"
                              + yaml.safe_dump(cm, sort_keys=False))
            estimate.load_method(m_file)
            method_refs[method_refs.index(cm["name"])] = m_file.name
            self.echo(f"written {m_file}")
        run_path.write_text(run_file_text(name, mode, ds_name, sc_ref, method_refs, out_dir, runs))
        cfg = config.load_run(run_path)
        config.resolve(cfg, run_path)
        self.echo(f"written {run_path}")
        return run_path

    def _custom_scenario(self, mode: str, ds: datasets.Dataset) -> dict:
        name = self.ask("Scenario name", "custom")
        if mode == "experimental":
            n = ds.manifest.content.disks_per_run
            disks = self.ints(f"Active disks (0-based, 0 to {n - 1})", [2, 4, 6, 8, 10])
            return {"schema": "crest/scenario/v1", "name": name, "applies_to": "experimental",
                    "active_disks": disks, "noise_model": {"position": 1.0e-3, "variance_inflation": 10}}
        sensors = []
        while True:
            t = self.ask("Sensor type (position, pose, strain; Enter when done)", "" if sensors else "position")
            if not t:
                break
            if t not in ("position", "pose", "strain"):
                self.echo("  please answer position, pose, or strain")
                continue
            s = self.floats("  arclengths as fractions of L, separated by commas", "0.2, 0.4, 0.6, 0.8, 1.0")
            if any(x < 0 or x > 1 for x in s):
                self.echo("  fractions must lie in [0, 1]")
                continue
            sensors.append({"type": t, "s": s, "s_unit": "fraction"})
        seed = int(self.ints("Random seed (portable noise)", [42], 1)[0])
        return {"schema": "crest/scenario/v1", "name": name, "applies_to": "simulated", "sensors": sensors,
                "noise": {"position": 1.0e-3, "rotation": 1.0e-2, "strain": [0.05] * 6},
                "noise_model": {"variance_inflation": 10, "scale": 1.0}, "rng": {"mode": "portable", "seed": seed}}

    def _check_custom(self, sc: dict, ds: datasets.Dataset, nodes: int) -> dict:
        scenario = synthesis.Scenario.model_validate(sc)
        chk = config.check_sensors(scenario, ds, nodes)
        for w in chk["warnings"]:
            self.echo(f"  note: {w}")
        if not chk["errors"]:
            return sc
        for e in chk["errors"]:
            self.echo(f"  problem: {e}")
        if scenario.applies_to == "simulated" and config.disk_count(ds) and \
                self.yes("Move every sensor to the nearest disk?", True):
            snapped = config.snap_to_disks(scenario, ds)
            out = snapped.model_dump(by_alias=True, exclude_none=True)
            self.echo("  sensors moved to: " + "; ".join(f"{s['type']} {s['s']}" for s in out["sensors"]))
            return out
        raise WizardAbort("the scenario does not fit the dataset")


def _q(s: str) -> str:
    """Quoted YAML scalar: names such as `off`, `no`, or `on` would otherwise load as booleans (YAML 1.1)."""
    return json.dumps(s)


def run_file_text(name: str, mode: str, dataset: str, scenario: str, methods: Sequence[str], output: str,
                  runs: Union[str, List[int]]) -> str:
    runs_txt = "all" if runs == "all" else "[" + ", ".join(str(r) for r in runs) + "]"
    meth_txt = "[" + ", ".join(_q(m) for m in methods) + "]"
    return (f"# Run file written by crest wizard (schema crest/run/v1).\n"
            f"# References are paths relative to this file or to the repository root, or preset names\n"
            f"# (configs/scenarios, configs/methods, registered datasets). Run it with: crest run <this file>\n"
            f"schema: crest/run/v1\n"
            f"name: {_q(name)}\n"
            f"data:\n"
            f"  mode: {mode}                # simulated | experimental\n"
            f"  dataset: {_q(dataset)}\n"
            f"  runs: {runs_txt}                  # all | [ids]\n"
            f"scenario: {_q(scenario)}\n"
            f"measurements: null           # an existing measurement set skips synthesis\n"
            f"methods: {meth_txt}   # method sets, presets, or files (crest methods list); all use the same measurements\n"
            f"output:\n"
            f"  directory: {_q(output)}    # relative to the working directory\n"
            f"  overwrite: false\n"
            f"post:\n"
            f"  plots: default             # default | none (figures in figures/; they compare the methods)\n"
            f"  render: false              # Blender renders\n")
