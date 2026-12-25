"""Robot configurations and simulated ground-truth datasets.

- `RobotConfig` is the robot schema `crest/robot/v1` (presets in `configs/robots/`, a copy in
  every simulated dataset as `robot.yaml`).
- `eval_angle` evaluates the restricted `theta0` expressions with the grammar and operation order of
  `matlab/gt/crest_eval_angle.m`, so Python and MATLAB obtain the same double.
- `to_matlab_json` writes the robot and its generation options for `matlab/gt/crest_gt_cli.m`
  (schema `crest/robot-matlab/v1`); floating-point values are decimal strings (`repr`), which
  MATLAB parses with `str2double`, so they arrive with correct rounding.
- `hole_angles`, `hole_positions`, `coincidences` describe the routing (holes shared by several tendons).
- `plot_routing` draws the undeformed robot (port of `plotUndeformedRobot.m`).
- `package_dataset` turns the output folder of `crest_generate_gt` into a dataset folder
  (`manifest.yaml` of schema `crest/dataset/v1`, `README.md`).

The ground truth itself is computed only by the MATLAB generator.
"""

from __future__ import annotations

import datetime as _dt
import json
import math
import re
import shutil
from pathlib import Path
from typing import Annotated, Dict, List, Literal, Optional, Union

import numpy as np
import yaml
from pydantic import BaseModel, ConfigDict, Field, field_validator, model_validator

ROBOT_SCHEMA = "crest/robot/v1"
MATLAB_SCHEMA = "crest/robot-matlab/v1"

# Options of the ground-truth solver (matlab/gt/crest_tdcr_solve_1seg.m), the values used for the
# simulated datasets of [Ticozzi2026]. The solver block of a robot file documents them; other values
# are rejected, since the solver does not read them.
SOLVER_OPTIONS = {"points_per_subsegment": 25,
                  "fsolve": {"function_tolerance": 1.0e-4, "max_function_evaluations": 3500},
                  "ode45": {"abs_tol": 1.0e-6, "rel_tol": 1.0e-3}}

PathLike = Union[str, Path]
Pos = Annotated[float, Field(gt=0.0, allow_inf_nan=False)]
NonNeg = Annotated[float, Field(ge=0.0, allow_inf_nan=False)]
Finite = Annotated[float, Field(allow_inf_nan=False)]


def repo_root() -> Path:
    return Path(__file__).resolve().parents[2]


# ---------------------------------------------------------------------------------------------
# theta0 expressions
# ---------------------------------------------------------------------------------------------

class AngleError(ValueError):
    pass


def eval_angle(expr: str) -> float:
    """Value of a restricted arithmetic expression in pi.

    Grammar (whitespace ignored): expr := term {('+'|'-') term}; term := factor {('*'|'/') factor};
    factor := '-' factor | primary; primary := number | 'pi' | '(' expr ')';
    number := digits ['.' digits] | '.' digits. Left-to-right evaluation with the usual
    precedence, as matlab/gt/crest_eval_angle.m; numbers are parsed with correct rounding.
    """
    if not isinstance(expr, str):
        raise AngleError("theta0 must be a string")
    s = re.sub(r"\s", "", expr)
    if not s:
        raise AngleError("empty theta0 expression")
    pos = 0

    def peek() -> str:
        return s[pos] if pos < len(s) else ""

    def parse_expr() -> float:
        nonlocal pos
        v = parse_term()
        while peek() in ("+", "-") and peek():
            op = s[pos]
            pos += 1
            w = parse_term()
            v = v + w if op == "+" else v - w
        return v

    def parse_term() -> float:
        nonlocal pos
        v = parse_factor()
        while peek() in ("*", "/") and peek():
            op = s[pos]
            pos += 1
            w = parse_factor()
            v = v * w if op == "*" else v / w
        return v

    def parse_factor() -> float:
        nonlocal pos
        if peek() == "-":
            pos += 1
            return -parse_factor()
        return parse_primary()

    def parse_primary() -> float:
        nonlocal pos
        if pos >= len(s):
            raise AngleError(f"unexpected end of {s!r}")
        c = s[pos]
        if c == "(":
            pos += 1
            v = parse_expr()
            if peek() != ")":
                raise AngleError(f"missing ')' in {s!r}")
            pos += 1
            return v
        if s.startswith("pi", pos):
            pos += 2
            return math.pi
        m = re.match(r"\d+(\.\d+)?|\.\d+", s[pos:])
        if m:
            pos += len(m.group(0))
            return float(m.group(0))
        raise AngleError(f"unexpected {c!r} at position {pos + 1} in {s!r}")

    v = parse_expr()
    if pos < len(s):
        raise AngleError(f"unexpected {s[pos]!r} at position {pos + 1} in {s!r}")
    return v


# ---------------------------------------------------------------------------------------------
# Schema
# ---------------------------------------------------------------------------------------------

class _Model(BaseModel):
    model_config = ConfigDict(extra="forbid", populate_by_name=True)


class Circular(_Model):
    type: Literal["circular"] = "circular"
    outer_radius: Pos
    inner_radius: NonNeg = 0.0

    @model_validator(mode="after")
    def _radii(self):
        if self.inner_radius >= self.outer_radius:
            raise ValueError("inner_radius must be smaller than outer_radius")
        return self


class Stiffness(_Model):
    EI_x: Pos
    EI_y: Pos
    GJ: Pos
    GA_x: Pos
    GA_y: Pos
    EA: Pos


class Custom(_Model):
    type: Literal["custom"]
    stiffness: Stiffness


class Material(_Model):
    youngs_modulus: Optional[Pos] = None   # Pa; required for a circular cross section
    poisson_ratio: Optional[Annotated[float, Field(gt=-1.0, lt=0.5)]] = None
    density: NonNeg = 0.0                  # kg/m^3; stored, unused by the static solver


class Backbone(_Model):
    length: Pos
    cross_section: Union[Circular, Custom] = Field(discriminator="type")
    material: Material

    @model_validator(mode="after")
    def _material(self):
        if isinstance(self.cross_section, Circular) and (
                self.material.youngs_modulus is None or self.material.poisson_ratio is None):
            raise ValueError("a circular cross section needs material.youngs_modulus and poisson_ratio")
        return self


class Disks(_Model):
    count: Annotated[int, Field(ge=1, strict=True)]
    mass: NonNeg = 0.0                     # kg; stored, unused by the static solver


class Tendon(_Model):
    radius: Pos
    theta0: str
    turns: Finite = 0.0

    @field_validator("theta0")
    @classmethod
    def _theta0(cls, v):
        eval_angle(v)
        return v


class _Solver(_Model):
    points_per_subsegment: int = 25
    fsolve: Dict[str, float] = Field(default_factory=lambda: dict(SOLVER_OPTIONS["fsolve"]))
    ode45: Dict[str, float] = Field(default_factory=lambda: dict(SOLVER_OPTIONS["ode45"]))

    @model_validator(mode="after")
    def _fixed(self):
        got = {"points_per_subsegment": self.points_per_subsegment, "fsolve": self.fsolve, "ode45": self.ode45}
        if got != SOLVER_OPTIONS:
            raise ValueError(f"solver options are fixed: {SOLVER_OPTIONS}")
        return self


class Range(_Model):
    min: Finite
    max: Finite

    @model_validator(mode="after")
    def _order(self):
        if self.min > self.max:
            raise ValueError("min must not exceed max")
        return self


class Certification(_Model):
    prefer: Literal["direct", "continuation"] = "direct"


class GtGeneration(_Model):
    n_runs: Annotated[int, Field(ge=1, strict=True)] = 60
    seed: Optional[Annotated[int, Field(ge=0, strict=True)]] = None
    load_cases: Optional[str] = None
    load_case_label: Literal["input", "C1_case"] = "input"
    replacement_seed: Optional[Annotated[int, Field(ge=0, strict=True)]] = None
    tendon_tension: Range = Range(min=0.0, max=20.0)
    tip_force: Range = Range(min=-1.5, max=1.5)
    tip_moment: Range = Range(min=0.0, max=0.0)
    certification: Certification = Field(default_factory=Certification)


class Visual(_Model):
    disk_outer_radius: Optional[Pos] = None
    disk_thickness: Optional[Pos] = None
    tendon_radius: Optional[Pos] = None


class RobotConfig(_Model):
    schema_: Literal["crest/robot/v1"] = Field(alias="schema")
    name: Annotated[str, Field(pattern=r"^[A-Za-z0-9_.-]+$")]
    description: str
    provenance: str
    backbone: Backbone
    disks: Disks
    tendons: List[Tendon] = Field(min_length=1)
    solver: _Solver = Field(default_factory=_Solver)
    gt_generation: GtGeneration = Field(default_factory=GtGeneration)
    visual: Visual = Field(default_factory=Visual)


def load_robot(path: PathLike) -> RobotConfig:
    return RobotConfig.model_validate(yaml.safe_load(Path(path).read_text()))


def resolve_load_cases(cfg: RobotConfig, robot_file: PathLike) -> Optional[Path]:
    """Path of gt_generation.load_cases: relative to the robot file's folder if it exists there,
    otherwise relative to the repository root."""
    lc = cfg.gt_generation.load_cases
    if lc is None:
        return None
    p = Path(lc)
    if p.is_absolute():
        return p
    for base in (Path(robot_file).resolve().parent, repo_root()):
        if (base / p).is_file():
            return (base / p).resolve()
    raise FileNotFoundError(f"load_cases {lc!r} not found next to {robot_file} or in the repository")


# ---------------------------------------------------------------------------------------------
# MATLAB interface
# ---------------------------------------------------------------------------------------------

def _num(x: float) -> str:
    return repr(float(x))


def to_matlab_json(cfg: RobotConfig, robot_file: PathLike, generation: bool = True) -> dict:
    """The robot (and, with `generation`, its generation options) for crest_gt_cli.m."""
    cs = cfg.backbone.cross_section
    if isinstance(cs, Circular):
        cs_j = {"type": "circular", "outer_radius": _num(cs.outer_radius), "inner_radius": _num(cs.inner_radius)}
    else:
        cs_j = {"type": "custom", **{k: _num(v) for k, v in cs.stiffness.model_dump().items()}}
    mat = cfg.backbone.material
    out = {
        "schema": MATLAB_SCHEMA, "name": cfg.name,
        "length": _num(cfg.backbone.length), "n_disks": cfg.disks.count,
        "cross_section": cs_j,
        "material": {"youngs_modulus": _num(mat.youngs_modulus) if mat.youngs_modulus is not None else "NaN",
                     "poisson_ratio": _num(mat.poisson_ratio) if mat.poisson_ratio is not None else "NaN",
                     "density": _num(mat.density)},
        "disk_mass": _num(cfg.disks.mass),
        "tendons": [{"radius": _num(t.radius), "theta0": t.theta0, "turns": _num(t.turns)} for t in cfg.tendons],
    }
    if generation:
        g = cfg.gt_generation
        lc = resolve_load_cases(cfg, robot_file)
        if lc is None and g.seed is None:
            raise ValueError("gt_generation needs load_cases or a seed")
        if lc is not None:
            from crest.io import tables
            n_file = len(tables.read_load_cases(lc))
            if g.n_runs > n_file:
                raise ValueError(f"gt_generation.n_runs = {g.n_runs}, but {lc} has {n_file} load cases")
        out["gt_generation"] = {
            "loads_file": str(lc) if lc else "", "loads_label": _loads_label(lc) if lc else "",
            "case_label": g.load_case_label if lc else "sampled",
            "n_runs": g.n_runs, "seed": g.seed, "replacement_seed": g.replacement_seed,
            "tension": [_num(g.tendon_tension.min), _num(g.tendon_tension.max)],
            "tip_force": [_num(g.tip_force.min), _num(g.tip_force.max)],
            "tip_moment": [_num(g.tip_moment.min), _num(g.tip_moment.max)],
            "prefer": g.certification.prefer, "max_attempts": 5}
    return out


def _loads_label(path: Path) -> str:
    """The load-case path recorded in generation.json: relative to the repository root when the
    file is inside it, otherwise its file name (datasets hold no absolute paths)."""
    path = Path(path).resolve()
    try:
        return path.relative_to(repo_root().resolve()).as_posix()
    except ValueError:
        return path.name


def write_matlab_json(cfg: RobotConfig, robot_file: PathLike, out: PathLike) -> Path:
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(to_matlab_json(cfg, robot_file), indent=1) + "\n")
    return out


# ---------------------------------------------------------------------------------------------
# Routing geometry
# ---------------------------------------------------------------------------------------------

def disk_arclengths(cfg: RobotConfig) -> np.ndarray:
    """s_k = k L / n for k = 0 (base) .. n."""
    n = cfg.disks.count
    return np.array([k * cfg.backbone.length / n for k in range(n + 1)])


def hole_angles(cfg: RobotConfig) -> np.ndarray:
    """Hole angles, shape (T, n + 1): column 0 the base (theta0), column k the angle at disk k,
    theta0 + turns * (prog * (2*pi)) with prog = k/n, in the operation order of the MATLAB loader."""
    n = cfg.disks.count
    out = np.zeros((len(cfg.tendons), n + 1))
    for m, t in enumerate(cfg.tendons):
        th0 = eval_angle(t.theta0)
        out[m, 0] = th0
        for k in range(1, n + 1):
            out[m, k] = th0 + float(t.turns) * ((k / n) * (2 * math.pi))
    return out


def hole_positions(cfg: RobotConfig) -> np.ndarray:
    """Hole positions in the disk frames, shape (n + 1, T, 3) (z = 0)."""
    a = hole_angles(cfg)
    r = np.array([t.radius for t in cfg.tendons])
    pos = np.zeros((a.shape[1], a.shape[0], 3))
    pos[:, :, 0] = (r[:, None] * np.cos(a)).T
    pos[:, :, 1] = (r[:, None] * np.sin(a)).T
    return pos


def coincidences(cfg: RobotConfig, tol: float = 1e-9) -> List[dict]:
    """Tendon pairs whose holes coincide at a disk (kind `disk`, positions within tol m), and, for
    pairs on the same radius with different turns, the arclengths between disks where the routing
    law gives both the same angle (kind `between`). The solver accepts coincident holes (tendons are
    independent force lines); a physical robot would need the tendons concerned in one hole."""
    pos = hole_positions(cfg)
    s = disk_arclengths(cfg)
    T, n, L = len(cfg.tendons), cfg.disks.count, cfg.backbone.length
    out: List[dict] = []
    for k in range(n + 1):
        groups: List[List[int]] = []
        for a in range(T):
            for b in range(a + 1, T):
                if np.linalg.norm(pos[k, a] - pos[k, b]) <= tol:
                    g = next((g for g in groups if a in g or b in g), None)
                    if g is None:
                        groups.append([a, b])
                    else:
                        g.extend(x for x in (a, b) if x not in g)
        for g in groups:
            out.append({"kind": "disk", "disk": k, "s_m": float(s[k]), "tendons": sorted(x + 1 for x in g)})
    for a in range(T):
        for b in range(a + 1, T):
            ta, tb = cfg.tendons[a], cfg.tendons[b]
            if ta.radius != tb.radius or ta.turns == tb.turns:
                continue
            d0 = eval_angle(ta.theta0) - eval_angle(tb.theta0)
            dt = float(ta.turns - tb.turns)
            # d0 + dt * 2 pi s / L = 2 pi j  ->  s = L (2 pi j - d0) / (2 pi dt), 0 < s <= L
            for j in range(-int(abs(dt)) - 2, int(abs(dt)) + 3):
                sj = L * (2 * math.pi * j - d0) / (2 * math.pi * dt)
                if 0 < sj <= L + 1e-15:
                    kk = sj * n / L
                    if abs(kk - round(kk)) > 1e-9:
                        out.append({"kind": "between", "s_m": float(sj), "between_disks": [int(math.floor(kk)), int(math.ceil(kk))],
                                    "tendons": [a + 1, b + 1]})
    return out


def plot_routing(cfg: RobotConfig, out: PathLike, dpi: int = 200) -> Path:
    """Undeformed robot: base plate, straight backbone, disks, tendon paths through the holes, with
    coincidences marked. Port of plotUndeformedRobot.m (tdcr-modeling working tree): view
    (az 135, el 25), radial positions scaled by 2 for visibility and disk radius 1.1 times the
    largest scaled hole radius (visual only), base plate 0.05 m."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    scale = 2.0
    s = disk_arclengths(cfg)
    pos = hole_positions(cfg) * scale
    T, n, L = len(cfg.tendons), cfg.disks.count, cfg.backbone.length
    fig = plt.figure(figsize=(5.0, 7.0))
    ax = fig.add_subplot(projection="3d")
    w = 0.05 / 2
    ax.plot_surface(np.array([[-w, w], [-w, w]]), np.array([[-w, -w], [w, w]]), np.zeros((2, 2)),
                    color=(0.7, 0.7, 0.7), alpha=0.5, edgecolor="k", linewidth=1.0)
    ax.plot(np.zeros_like(s), np.zeros_like(s), s, "k-", linewidth=3)
    th = np.linspace(0, 2 * np.pi, 40)
    for k in range(1, n + 1):
        r = 1.1 * float(np.max(np.linalg.norm(pos[k, :, :2], axis=1)))
        ax.plot(r * np.cos(th), r * np.sin(th), np.full_like(th, s[k]), color=(0.6, 0.6, 0.6), linewidth=0.5)
    colors = plt.get_cmap("tab10")
    for m in range(T):
        t = cfg.tendons[m]
        ax.plot(pos[:, m, 0], pos[:, m, 1], s, "-", color=colors(m), linewidth=1.8,
                label=f"tendon {m + 1}: $\\theta_0$ = {t.theta0}, {t.turns:g} turn(s), r = {t.radius * 1e3:g} mm")
    co = coincidences(cfg)
    disk_co = [c for c in co if c["kind"] == "disk"]
    betw_co = [c for c in co if c["kind"] == "between"]
    for c in disk_co:
        p = pos[c["disk"], c["tendons"][0] - 1]
        ax.scatter([p[0]], [p[1]], [c["s_m"]], s=60, facecolors="none", edgecolors="k", linewidths=1.5, depthshade=False)
    for c in betw_co:
        t = cfg.tendons[c["tendons"][0] - 1]
        a = eval_angle(t.theta0) + float(t.turns) * ((c["s_m"] / L) * (2 * math.pi))
        ax.scatter([scale * t.radius * math.cos(a)], [scale * t.radius * math.sin(a)], [c["s_m"]], s=60, marker="x",
                   color="k", linewidths=1.5, depthshade=False)
    if disk_co:
        ax.scatter([], [], [], s=60, facecolors="none", edgecolors="k", label="shared hole at a disk")
    if betw_co:
        ax.scatter([], [], [], s=60, marker="x", color="k", label="routing-law crossing between disks")
    lim = max(0.05, 1.25 * float(np.max(np.abs(pos[:, :, :2]))))
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim)
    ax.set_zlim(0, float(s[-1]))
    ax.set_xticks([-0.04, 0, 0.04])
    ax.set_yticks([-0.04, 0, 0.04])
    ax.tick_params(labelsize=7)
    ax.set_box_aspect((2 * lim, 2 * lim, float(s[-1])))
    ax.view_init(elev=25, azim=135 - 90)   # MATLAB view(135, 25)
    ax.set_xlabel("x [m]", fontsize=8, labelpad=2)
    ax.set_ylabel("y [m]", fontsize=8, labelpad=2)
    ax.set_zlabel("z [m]", fontsize=8, labelpad=4)
    fig.legend(loc="lower center", fontsize=7, frameon=False, ncol=1)
    fig.suptitle(f"{cfg.name}: undeformed routing (radial positions scaled by 2, visual only)", fontsize=8, y=0.98)
    fig.subplots_adjust(bottom=0.08 + 0.025 * (T + bool(disk_co) + bool(betw_co)), top=0.95)
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=dpi, bbox_inches="tight")
    plt.close(fig)
    return out
