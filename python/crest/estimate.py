"""Estimation from Python.

- `MethodConfig` is the method schema `crest/method/v1` (presets in `configs/methods/`), and
  `resolve_method` turns it into the method block of an estimation request, converting
  `dofs_per_component` into the integer parameters of each basis (`dofs_to_parameters`).
- `build_request` writes an estimation request (`crest/estimate/v1`), the input of
  `crest_estimate`; `run_estimate` calls `crest_estimate`.
- `paper_request` maps a paper entry id (for example `sim-S1-M2`, `sens-S1-M3-c4`,
  `exp-E2-567-B`) to the method preset, the dataset, and the shipped paper measurement set.

Estimation itself always runs in the C++ application.
"""

from __future__ import annotations

import fnmatch
import json
import os
import re
import subprocess
from pathlib import Path
from typing import Annotated, Dict, List, Literal, Optional, Union

import yaml
from pydantic import BaseModel, ConfigDict, Field, model_validator

from crest import datasets

METHOD_SCHEMA = "crest/method/v1"
REQUEST_SCHEMA = "crest/estimate/v1"
BASES = ("monomial", "legendre", "bspline", "fem_linear", "fem_quadratic", "fem_cubic")

PathLike = Union[str, Path]
Pos = Annotated[float, Field(gt=0.0, allow_inf_nan=False)]


def repo_root() -> Path:
    return Path(__file__).resolve().parents[2]


class _Model(BaseModel):
    model_config = ConfigDict(extra="forbid")


class ProposedConfig(_Model):
    basis: Literal["monomial", "legendre", "bspline", "fem_linear", "fem_quadratic", "fem_cubic"] = "fem_linear"
    dofs_per_component: Optional[List[int]] = None
    basis_parameters: Optional[List[int]] = None
    divisions: int = Field(default=1, ge=1)
    strain_prior_sigma: List[Pos] = Field(default_factory=lambda: [3000.0, 3000.0, 3000.0, 30.0, 30.0, 30.0])
    magnus_sigma: Union[Pos, List[Pos]] = 1.0e-6

    @model_validator(mode="after")
    def _check(self):
        if self.dofs_per_component is not None and self.basis_parameters is not None:
            raise ValueError("dofs_per_component and basis_parameters are mutually exclusive")
        if self.dofs_per_component is None and self.basis_parameters is None:
            if self.basis != "fem_linear":
                raise ValueError(f"basis {self.basis}: give dofs_per_component (or basis_parameters)")
            self.dofs_per_component = [6, 6, 6, 6, 6, 6]  # M2 of [Ticozzi2026, Table I]
        for k in ("dofs_per_component", "basis_parameters"):
            v = getattr(self, k)
            if v is not None and len(v) != 6:
                raise ValueError(f"{k} needs 6 integers [kx, ky, kz, px, py, pz]")
        if len(self.strain_prior_sigma) != 6:
            raise ValueError("strain_prior_sigma needs 6 values")
        if isinstance(self.magnus_sigma, list) and len(self.magnus_sigma) != 6:
            raise ValueError("magnus_sigma must be a scalar or 6 values")
        return self


class BaselineConfig(_Model):
    Qc_diag: List[Pos] = Field(default_factory=lambda: [1000.0, 1000.0, 1000.0, 1.0, 1.0, 1.0])
    relative_error_tol: Pos = 1.0e-9

    @model_validator(mode="after")
    def _six(self):
        if len(self.Qc_diag) != 6:
            raise ValueError("Qc_diag needs 6 values")
        return self


class QueryConfig(_Model):
    dense_points_between_nodes: int = Field(default=5, ge=0)


class MethodConfig(_Model):
    schema_: Literal["crest/method/v1"] = Field(alias="schema")
    name: str
    label: Optional[str] = None            # short name for figures and tables; default: name
    description: Optional[str] = None      # one line for `crest methods list` and the wizard
    method: Literal["proposed", "baseline"]
    estimation_nodes: int = Field(default=11, ge=2)
    proposed: Optional[ProposedConfig] = None
    baseline: Optional[BaselineConfig] = None
    query: QueryConfig = Field(default_factory=QueryConfig)
    model_config = ConfigDict(extra="forbid", populate_by_name=True)

    @model_validator(mode="after")
    def _check(self):
        if self.method == "proposed":
            if self.proposed is None:
                self.proposed = ProposedConfig()
            if (self.estimation_nodes - 1) % self.proposed.divisions != 0:
                raise ValueError("(estimation_nodes - 1) must be divisible by divisions")
        elif self.baseline is None:
            self.baseline = BaselineConfig()
        return self


    @property
    def display(self) -> str:
        return self.label or self.name


def dofs_to_parameters(basis: str, dofs: List[int]) -> List[int]:
    """DOFs per strain component to the integer parameter of the basis (polynomial degree for
    monomial and Legendre bases, control points for B-splines, elements for FEM); 0 fixes the
    component to the reference strain (parameter -1 for monomial, Legendre, B-spline; 0 elements
    for FEM)."""
    if basis not in BASES:
        raise ValueError(f"unknown basis {basis!r}; valid: {', '.join(BASES)}")
    out = []
    for i, d in enumerate(dofs):
        if not isinstance(d, int) or isinstance(d, bool) or d < 0:
            raise ValueError(f"dofs_per_component[{i}] must be a non-negative integer")
        if basis in ("monomial", "legendre"):
            out.append(d - 1)
        elif basis == "bspline":
            if d not in (0,) and d < 4:
                raise ValueError(f"bspline: dofs_per_component[{i}] = {d}; valid: 0 or at least 4")
            out.append(-1 if d == 0 else d)
        elif basis == "fem_linear":
            if d == 1:
                raise ValueError(f"fem_linear: dofs_per_component[{i}] = 1; valid: 0 or at least 2")
            out.append(0 if d == 0 else d - 1)
        elif basis == "fem_quadratic":
            if d != 0 and (d < 3 or d % 2 == 0):
                raise ValueError(f"fem_quadratic: dofs_per_component[{i}] = {d}; valid: 0 or odd and at least 3")
            out.append(0 if d == 0 else (d - 1) // 2)
        else:  # fem_cubic
            if d != 0 and (d < 4 or (d - 1) % 3 != 0):
                raise ValueError(f"fem_cubic: dofs_per_component[{i}] = {d}; valid: 0 or 4, 7, 10, ...")
            out.append(0 if d == 0 else (d - 1) // 3)
    return out


def load_method(path: PathLike) -> MethodConfig:
    return MethodConfig.model_validate(yaml.safe_load(Path(path).read_text()))


# ---------------------------------------------------------------------------------------------
# Method presets and method sets (what a run estimates)
# ---------------------------------------------------------------------------------------------

PROPOSED_PRESETS = ("M2_fem_linear", "M1_monomial", "M3_bspline", "R_legendre", "R_fem_quadratic", "R_fem_cubic")
METHOD_SETS: Dict[str, tuple] = {
    "proposed": ("M2_fem_linear",),
    "baseline": ("B_baseline",),
    "proposed-vs-baseline": ("M2_fem_linear", "B_baseline"),
    "paper": ("M1_monomial", "M2_fem_linear", "M3_bspline", "B_baseline"),
    "all-bases": PROPOSED_PRESETS,
    "all": PROPOSED_PRESETS + ("B_baseline",),
}
METHOD_SET_HELP = {
    "proposed": "the proposed method with linear FEM bases (M2 of [Ticozzi2026]), the default",
    "baseline": "the baseline [Lilge2022] (method B of [Ticozzi2026])",
    "proposed-vs-baseline": "M2 and the baseline, for a direct comparison",
    "paper": "the four methods of the reference publication: M1, M2, M3, B",
    "all-bases": "the proposed method with every strain basis (six presets)",
    "all": "every preset: six strain bases and the baseline",
}


def method_presets() -> Dict[str, Path]:
    d = repo_root() / "configs" / "methods"
    return {p.stem: p for p in sorted(d.glob("*.yaml"))}


def resolve_methods(refs, resolve_file) -> List[tuple]:
    """Expand method references (set names, preset names, files) into [(MethodConfig, path)],
    in order and without repetitions. `resolve_file(ref)` resolves a preset name or file to a path.
    Method names must be distinct, since each method writes its own output folder."""
    out: List[tuple] = []
    seen_paths, seen_names = set(), set()
    for ref in refs:
        names = METHOD_SETS.get(str(ref), (str(ref),))
        for nm in names:
            path = Path(resolve_file(nm))
            if path in seen_paths:
                continue
            cfg = load_method(path)
            if cfg.name in seen_names:
                raise ValueError(f"two methods are named {cfg.name!r}; method names must be distinct")
            seen_paths.add(path)
            seen_names.add(cfg.name)
            out.append((cfg, path))
    if not out:
        raise ValueError("no method given")
    return out


def resolve_method(cfg: MethodConfig) -> dict:
    """Method block of a `crest/estimate/v1` request."""
    blk: Dict[str, object] = {"name": cfg.name, "method": cfg.method, "estimation_nodes": cfg.estimation_nodes}
    if cfg.method == "proposed":
        p = cfg.proposed
        params = p.basis_parameters if p.basis_parameters is not None else dofs_to_parameters(p.basis, p.dofs_per_component)
        ms = p.magnus_sigma if isinstance(p.magnus_sigma, list) else [p.magnus_sigma] * 6
        blk["proposed"] = {"basis": p.basis, "basis_parameters": list(params), "divisions": p.divisions,
                           "strain_prior_sigma": list(p.strain_prior_sigma), "magnus_sigma": list(ms)}
    else:
        b = cfg.baseline
        blk["baseline"] = {"Qc_diag": list(b.Qc_diag), "relative_error_tol": b.relative_error_tol}
    return blk


def build_request(name: str, dataset: datasets.Dataset, measurements: PathLike, method: MethodConfig,
                  output_directory: PathLike, overwrite: bool = False) -> dict:
    kind = dataset.manifest.kind
    role = "gt" if kind == "simulated" else "runs"
    fe = dataset.manifest.files[role]
    return {"schema": REQUEST_SCHEMA, "name": name,
            "data": {"mode": kind, "name": dataset.name, "path": str(dataset.file(role).resolve()), "sha256": fe.sha256},
            "measurements": str(Path(measurements).resolve()),
            "method": resolve_method(method),
            "query": {"dense_points_between_nodes": method.query.dense_points_between_nodes},
            "output": {"directory": str(Path(output_directory).resolve()), "overwrite": overwrite}}


def bin_dir(override: Optional[PathLike] = None) -> Path:
    """C++ applications: override, else CREST_BIN_DIR, else build/conda/bin of the repository."""
    if override:
        return Path(override)
    if os.environ.get("CREST_BIN_DIR"):
        return Path(os.environ["CREST_BIN_DIR"])
    return repo_root() / "build" / "conda" / "bin"


def run_estimate(request: dict, request_path: PathLike, bin_directory: Optional[PathLike] = None,
                 check: bool = True) -> subprocess.CompletedProcess:
    """Write `request` to `request_path` and run crest_estimate on it."""
    request_path = Path(request_path)
    request_path.parent.mkdir(parents=True, exist_ok=True)
    request_path.write_text(json.dumps(request, indent=1) + "\n")
    exe = bin_dir(bin_directory) / "crest_estimate"
    return subprocess.run([str(exe), str(request_path)], capture_output=True, text=True, check=check)


def crest_info(bin_directory: Optional[PathLike] = None) -> dict:
    exe = bin_dir(bin_directory) / "crest_info"
    return json.loads(subprocess.run([str(exe), "--compact"], capture_output=True, text=True, check=True).stdout)


# ---------------------------------------------------------------------------------------------
# Paper entries
# ---------------------------------------------------------------------------------------------

PAPER_METHODS = {"B": "B_baseline", "M1": "M1_monomial", "M2": "M2_fem_linear", "M3": "M3_bspline",
                 "Legendre": "R_legendre", "FEMQuadratic": "R_fem_quadratic", "FEMCubic": "R_fem_cubic"}
_ENTRY = re.compile(r"^(?:sim-S[123]-(?P<m1>\w+)|sens-S1-(?P<m2>\w+)-c[0-9.]+|exp-E[12]-\w+-(?P<m3>B|M2))$")


def paper_measurement_set(entry_id: str, sets_dir: Optional[PathLike] = None) -> Path:
    """The set whose entry patterns match entry_id (exactly one), among the paper sets
    (data/paper/measurements) and the sets beyond the publication (data/paper/extra)."""
    dirs = [Path(sets_dir)] if sets_dir else [repo_root() / "data" / "paper" / "measurements",
                                              repo_root() / "data" / "paper" / "extra"]
    hits = []
    for d in dirs:
        if not (d / "index.json").is_file():
            continue
        idx = json.loads((d / "index.json").read_text())
        hits += [d / v["file"] for v in idx["sets"].values() if any(fnmatch.fnmatchcase(entry_id, p) for p in v["entries"])]
    if len(hits) != 1:
        raise ValueError(f"{entry_id}: {len(hits)} measurement sets match")
    return hits[0]


def paper_request(entry_id: str, output_directory: PathLike, sets_dir: Optional[PathLike] = None,
                  overwrite: bool = False) -> dict:
    m = _ENTRY.match(entry_id)
    if not m:
        raise ValueError(f"{entry_id} is not a paper entry id")
    meth = m.group("m1") or m.group("m2") or m.group("m3")
    if meth not in PAPER_METHODS:
        raise ValueError(f"{entry_id}: unknown method {meth}")
    cfg = load_method(repo_root() / "configs" / "methods" / f"{PAPER_METHODS[meth]}.yaml")
    ds = datasets.load("uiuc_tdcr" if entry_id.startswith("exp-") else "C1_helical")
    return build_request(entry_id, ds, paper_measurement_set(entry_id, sets_dir), cfg, output_directory, overwrite)
