"""Evaluation figures.

The figures take the results of
one or more methods estimated on the same measurement set (a run folder, `docs/cli.md`) and show
only the runs that were estimated. With one method they show that method; with two or more they
compare them.

| ID | Function | Data | Methods |
|---|---|---|---|
| F1 | `f1_gt_overview` | both | GT of the estimated runs |
| F2 | `f2_error_shapes` | simulated | one figure per method |
| F3 | `f3_mean_errors` | both | all methods overlaid |
| F4 | `f4_strain_run` | both | one figure per method, one run |
| F6 | `f6_batch_comparison` | simulated | two or more, side by side |
| F6 | `f6_per_run` | experimental | all methods overlaid |
| F7 | `f7_experimental` | experimental | one panel per method |

Every `fN_*_data` function returns the arrays the figure plots (tests compare them with
`metrics.json`, `performance.bin`, the measurement sets, the ground truth, and the experimental
data); every `fN_*` function draws them and returns `(figure, data)`. `save` writes PDF and 300 dpi
PNG. Quantities:
- position errors $\\|\\hat p - p\\|$ in mm;
- orientation errors $\\arccos((\\mathrm{tr}(R^\\top \\hat R) - 1)/2)$ in degrees with the trace clamped to
  $[-1, 3]$ (the scripts' formula; it differs from the `Logmap` metric of `metrics.json` by
  rounding only, at most 4.1e-9 rad in per-run means on the paper sets);
- experimental errors at the disks, read from the dense output samples at the disk arclengths;
- display spline of experimental disk centers: not-a-knot cubic spline parameterized by the disk
  index, 100 samples (MATLAB `spline(1:n, pm, tt)`); display only.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple, Union

import numpy as np

from crest import datasets
from crest.io import binary

PathLike = Union[str, Path]

# --- style ---------------------------------------------------------------------------
COLOR_PROPOSED = (0.8, 0.3, 0.3)
COLOR_BASELINE = (0.2, 0.4, 0.7)
COLOR_GT_LINE = (0.35, 0.35, 0.35)
COLOR_GT_MARK = (0.5, 0.5, 0.5)
COLOR_ACTIVE = (0.1, 0.1, 0.1)
COLOR_GT_BATCH = (0.3, 0.3, 0.3)          # plotBatchGT.m
COMPONENT_COLORS = ((0.85, 0.33, 0.10), (0.47, 0.67, 0.19), (0.00, 0.45, 0.74))   # plotRunStrainComparison.m
MATLAB_LINES = ((0.0, 0.447, 0.741), (0.85, 0.325, 0.098), (0.929, 0.694, 0.125), (0.494, 0.184, 0.556),
                (0.466, 0.674, 0.188), (0.301, 0.745, 0.933), (0.635, 0.078, 0.184))
# further proposed methods after the first (which takes COLOR_PROPOSED)
PROPOSED_EXTRA_COLORS = ((0.929, 0.694, 0.125), (0.494, 0.184, 0.556), (0.466, 0.674, 0.188),
                         (0.301, 0.745, 0.933), (0.635, 0.078, 0.184), (0.85, 0.325, 0.098))
IEEE_SINGLE_IN = 3.5
IEEE_DOUBLE_IN = 7.16
ERROR_COLORMAPS = ("jet", "viridis", "cividis", "turbo", "plasma")
FIGURE_IDS = ("F1", "F2", "F3", "F4", "F6", "F7")


def _mpl():
    import matplotlib
    matplotlib.use("Agg", force=False)
    import matplotlib.pyplot as plt
    return matplotlib, plt


def style(error_cmap: str = "jet", usetex: bool = False) -> dict:
    """rcParams of the crest figures: serif text with Computer Modern mathtext (no LaTeX
    installation needed), IEEE font sizes; `usetex` is optional."""
    matplotlib, _ = _mpl()
    rc = {"font.family": "serif", "font.serif": ["DejaVu Serif", "Times New Roman", "Times"],
          "mathtext.fontset": "cm", "font.size": 8, "axes.titlesize": 8, "axes.labelsize": 8,
          "legend.fontsize": 7, "xtick.labelsize": 7, "ytick.labelsize": 7, "lines.linewidth": 1.2,
          "axes.grid": True, "grid.alpha": 0.25, "grid.linewidth": 0.5, "savefig.dpi": 300,
          "figure.dpi": 100, "pdf.fonttype": 42, "text.usetex": usetex}
    matplotlib.rcParams.update(rc)
    # fontTools logs a harmless "'created' timestamp seems very low" for the embedded DejaVu fonts
    # while subsetting them into PDFs (pdf.fonttype 42)
    import logging
    logging.getLogger("fontTools").setLevel(logging.ERROR)
    if error_cmap not in ERROR_COLORMAPS:
        raise ValueError(f"error colormap must be one of {ERROR_COLORMAPS}")
    return {"error_cmap": error_cmap, **rc}


def save(fig, out: PathLike, formats: Sequence[str] = ("pdf", "png")) -> List[Path]:
    """Write `out` with every extension in `formats` (PNG at 300 dpi); returns the paths."""
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    paths = []
    for ext in formats:
        p = out.with_suffix("." + ext)
        fig.savefig(p, dpi=300, bbox_inches="tight", pad_inches=0.02)
        paths.append(p)
    return paths


# --- results ---------------------------------------------------------------------------------------

@dataclass
class Results:
    """A crest_estimate output folder with its estimates and data."""
    path: Path
    metrics: dict
    resolved: dict
    estimates: list
    data: list                      # GtRun (simulated) or ExperimentalRun (experimental)
    label: str
    color: Tuple[float, float, float] = COLOR_PROPOSED

    @property
    def mode(self) -> str:
        return self.metrics["data_mode"]

    @property
    def method(self) -> str:
        return self.metrics["method"]

    @property
    def method_name(self) -> str:
        return self.resolved["request"]["method"]["name"]

    @property
    def run_ids(self) -> List[int]:
        return [e.run_id for e in self.estimates]

    @property
    def dataset_path(self) -> Path:
        return Path(self.resolved["resolved_paths"]["dataset"]).parent

    def data_by_id(self) -> dict:
        return {r.run_id: r for r in self.data}


def method_label(path: Path, method_name: str) -> str:
    """The method's label from the run folder's pipeline.json, else from its preset, else its name."""
    pj = path.parent / "pipeline.json"
    try:
        for m in json.loads(pj.read_text())["resolved"]["methods"]:
            if m["name"] == method_name:
                return m.get("label") or method_name
    except (OSError, ValueError, KeyError):
        pass
    try:
        from crest import estimate
        p = estimate.method_presets().get(method_name)
        if p is not None:
            return estimate.load_method(p).display
    except Exception:  # noqa: BLE001 (labels are cosmetic)
        pass
    return method_name


def load(path: PathLike, label: Optional[str] = None) -> Results:
    path = Path(path)
    m = json.loads((path / "metrics.json").read_text())
    r = json.loads((path / "run.resolved.json").read_text())
    est = binary.read("estimate", path / "estimates.bin")
    dp = Path(r["resolved_paths"]["dataset"])
    data = binary.read("gt_batch" if m["data_mode"] == "simulated" else "exp_posdir", dp)
    name = r["request"]["method"]["name"]
    return Results(path, m, r, est, data, label or method_label(path, name))


MAIN_PROPOSED = "M2_fem_linear"


def load_all(paths: Sequence[PathLike], labels: Optional[Sequence[str]] = None) -> List[Results]:
    """Load results and give each method its color: the baseline (0.2, 0.4, 0.7);
    (0.8, 0.3, 0.3) for M2 if present, else for the first proposed method; MATLAB `lines` colors
    for the other methods, in order."""
    rs = [p if isinstance(p, Results) else load(p) for p in paths]
    if labels:
        for r, lab in zip(rs, labels):
            r.label = lab
    proposed = [r for r in rs if r.method != "baseline"]
    main = next((r for r in proposed if r.method_name == MAIN_PROPOSED), proposed[0] if proposed else None)
    base = next((r for r in rs if r.method == "baseline"), None)
    k = 0
    for r in rs:
        if r is base:
            r.color = COLOR_BASELINE
        elif r is main:
            r.color = COLOR_PROPOSED
        else:
            r.color = PROPOSED_EXTRA_COLORS[k % len(PROPOSED_EXTRA_COLORS)]
            k += 1
    return rs


def _as_results(x) -> Results:
    return x if isinstance(x, Results) else load_all([x])[0]


def _same_mode(rs: Sequence[Results]) -> str:
    modes = {r.mode for r in rs}
    if len(modes) != 1:
        raise ValueError("these results mix simulated and experimental data")
    return modes.pop()


def _pairs(res: Results):
    """(estimate run, data run) in estimate order."""
    by = res.data_by_id()
    return [(e, by[e.run_id]) for e in res.estimates]


def orientation_error_deg(R_gt9: np.ndarray, R_est9: np.ndarray) -> np.ndarray:
    """acos((tr - 1) / 2) in degrees with tr = sum(R_gt .* R_est) clamped to [-1, 3] (the scripts' formula)."""
    tr = np.sum(np.asarray(R_gt9) * np.asarray(R_est9), axis=-1)
    tr = np.maximum(np.minimum(tr, 3.0), -1.0)
    return np.arccos((tr - 1.0) / 2.0) * (180.0 / np.pi)


def display_spline(points: np.ndarray, n: int = 100) -> np.ndarray:
    """MATLAB spline(1:n, pm, linspace(1, n, 100)): not-a-knot cubic spline in the disk index (display only)."""
    from scipy.interpolate import CubicSpline
    pts = np.asarray(points, dtype=float)
    k = pts.shape[0]
    if k <= 2:
        return pts.copy()
    t = np.arange(1, k + 1, dtype=float)
    return CubicSpline(t, pts, axis=0, bc_type="not-a-knot")(np.linspace(1.0, float(k), n))


def _sim_errors(res: Results) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """(s, position errors mm [samples x runs], orientation errors deg [samples x runs])."""
    if res.mode != "simulated":
        raise ValueError(f"{res.path}: this figure needs simulated results")
    P, O, s_ref = [], [], None
    for e, g in _pairs(res):
        ed, gd = e.records.data, g.records.data
        if s_ref is None:
            s_ref = gd["s"].copy()
        elif np.linalg.norm(gd["s"] - s_ref) > 1e-6:
            raise ValueError(f"run {g.run_id} has a different s-grid")
        P.append(np.linalg.norm(ed["p"] - gd["p"], axis=1) * 1000.0)
        O.append(orientation_error_deg(gd["R"], ed["R"]))
    return s_ref, np.array(P).T, np.array(O).T


DISK_MATCH_TOL = 1e-9   # m (crest.metrics)


def _exp_errors(res: Results) -> Tuple[np.ndarray, np.ndarray]:
    """(disk arclengths, position errors mm [disks x runs]) from the dense output samples at the disks."""
    if res.mode != "experimental":
        raise ValueError(f"{res.path}: this figure needs experimental results")
    P, s_ref = [], None
    for e, x in _pairs(res):
        ed = e.records.data
        idx = []
        for s in x.s:
            k = int(np.argmin(np.abs(ed["s"] - s)))
            if abs(ed["s"][k] - s) > DISK_MATCH_TOL:
                raise ValueError(f"run {e.run_id}: disk at s = {s:.6g} m is not a dense output sample")
            idx.append(k)
        s_ref = x.s.copy()
        P.append(np.linalg.norm(ed["p"][idx] - x.positions, axis=1) * 1000.0)
    return s_ref, np.array(P).T


# --- 3D helpers ------------------------------------------------------------------------------------

def _view(ax, matlab_az: float, matlab_el: float) -> None:
    """MATLAB view(az, el): azimuth from the -y axis; matplotlib: from the +x axis."""
    ax.view_init(elev=matlab_el, azim=matlab_az - 90.0)


def _equal_3d(ax, pts: np.ndarray) -> None:
    lo, hi = pts.min(axis=0), pts.max(axis=0)
    span = np.maximum(hi - lo, 1e-9)
    ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1]); ax.set_zlim(lo[2], hi[2])
    ax.set_box_aspect(span)


def _labels_3d(ax) -> None:
    from matplotlib.ticker import MaxNLocator
    ax.set_xlabel(r"$X$ (m)", labelpad=-2); ax.set_ylabel(r"$Y$ (m)", labelpad=-2); ax.set_zlabel(r"$Z$ (m)", labelpad=-2)
    for a in (ax.xaxis, ax.yaxis, ax.zaxis):
        a.set_major_locator(MaxNLocator(4, min_n_ticks=2))
    ax.tick_params(pad=0)


def _base_patch(ax, width: float = 0.05) -> None:
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    h = width / 2
    ax.add_collection3d(Poly3DCollection([[(-h, -h, 0), (h, -h, 0), (h, h, 0), (-h, h, 0)]], facecolor=(0.7, 0.7, 0.7),
                                         alpha=0.5, edgecolor="k", linewidth=1.0))


def _colored_line(ax, P: np.ndarray, c: np.ndarray, cmap, vmax: float, lw: float = 1.0):
    """3D polyline with the color interpolated along it (MATLAB patch EdgeColor 'interp'):
    each segment takes the mean of its end values."""
    from mpl_toolkits.mplot3d.art3d import Line3DCollection
    from matplotlib.colors import Normalize
    seg = np.stack([P[:-1], P[1:]], axis=1)
    lc = Line3DCollection(seg, cmap=cmap, norm=Normalize(0.0, vmax), linewidth=lw)
    lc.set_array(0.5 * (c[:-1] + c[1:]))
    ax.add_collection3d(lc)
    return lc


def _grid_shape(n: int, max_cols: int = 3) -> Tuple[int, int]:
    """Panels per row: all of them up to max_cols, 2 x 2 for four, else max_cols."""
    cols = n if n <= max_cols else (2 if n == 4 else max_cols)
    return (n + cols - 1) // cols, cols


# --- F1: ground truth of the estimated runs ----------------------------------------------------------

def f1_data(results_list: Sequence) -> dict:
    """The GT of the runs estimated in the given results (their union, in dataset order): simulated
    backbones, or experimental disk centers with display splines grouped as in groups.yaml."""
    rs = load_all(results_list)
    mode = _same_mode(rs)
    ids = set().union(*[set(r.run_ids) for r in rs])
    ds_path = rs[0].dataset_path
    man = datasets.load_manifest(ds_path / "manifest.yaml")
    if mode == "simulated":
        runs = [r for r in binary.read("gt_batch", ds_path / man.files["gt"].path) if r.run_id in ids]
        return {"kind": "simulated", "dataset": man.name, "run_ids": [r.run_id for r in runs],
                "positions": [r.records.data["p"].copy() for r in runs]}
    runs = {r.run_id: r for r in binary.read("exp_posdir", ds_path / man.files["runs"].path)}
    groups = datasets.load_groups(ds_path / man.files["groups"].path)
    out = {"kind": "experimental", "dataset": man.name, "groups": []}
    for g in groups.groups:
        sel = [i for i in g.runs if i in ids]
        if not sel:
            continue
        pts = [runs[i].positions.copy() for i in sel]
        star = "$^*$" if g.paper_group_status == "unconfirmed" else ""
        lab = g.tag if not g.paper_group else f"{g.paper_group}{star} ({g.tag})"
        out["groups"].append({"tag": g.tag, "label": lab, "run_ids": sel, "points": pts,
                              "splines": [display_spline(p) for p in pts], "paper_group_status": g.paper_group_status})
    out["run_ids"] = [i for g in out["groups"] for i in g["run_ids"]]
    return out


def f1_gt_overview(results_list: Sequence, width: float = IEEE_SINGLE_IN):
    _, plt = _mpl()
    d = f1_data(results_list)
    if d["kind"] == "simulated":   # plotBatchGT.m
        fig = plt.figure(figsize=(width, width))
        ax = fig.add_subplot(projection="3d")
        _base_patch(ax)
        allp = np.vstack(d["positions"] + [np.zeros((1, 3))])
        for i, p in enumerate(d["positions"]):
            ax.plot(p[:, 0], p[:, 1], p[:, 2], "-", color=COLOR_GT_BATCH, lw=1.0, label="GT" if i == 0 else None)
        _equal_3d(ax, np.vstack([allp, [[-0.025, -0.025, 0], [0.025, 0.025, 0]]]))
        _view(ax, 30, 30)
        _labels_3d(ax)
        return fig, d
    # plot_three_measurements.m
    fig = plt.figure(figsize=(IEEE_DOUBLE_IN, 0.5 * IEEE_DOUBLE_IN))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.3, 1.0])
    ax3 = fig.add_subplot(gs[:, 0], projection="3d")
    axt, axf = fig.add_subplot(gs[0, 1]), fig.add_subplot(gs[1, 1])
    allp = [np.zeros((1, 3))]
    for gi, g in enumerate(d["groups"]):
        c = MATLAB_LINES[gi % len(MATLAB_LINES)]
        for k, (p, sp) in enumerate(zip(g["points"], g["splines"])):
            ax3.plot(sp[:, 0], sp[:, 1], sp[:, 2], "-", color=c, lw=1.0, label=g["label"] if k == 0 else None)
            ax3.plot(p[:, 0], p[:, 1], p[:, 2], "o", color=c, ms=2.5)
            axt.plot(sp[:, 0], sp[:, 1], "-", color=c, lw=1.0); axt.plot(p[:, 0], p[:, 1], "o", color=c, ms=2.5)
            axf.plot(sp[:, 0], sp[:, 2], "-", color=c, lw=1.0); axf.plot(p[:, 0], p[:, 2], "o", color=c, ms=2.5)
            allp.append(p)
    for a in (axt, axf):
        a.plot(0, 0, "ks", ms=4)
        a.set_aspect("equal", adjustable="datalim")
    ax3.plot([0], [0], [0], "ks", ms=4)
    _equal_3d(ax3, np.vstack(allp))
    _view(ax3, 45, 25)
    _labels_3d(ax3)
    ax3.legend(loc="upper right", fontsize=6)
    axt.set_title("Top view"); axt.set_xlabel(r"$X$ (m)"); axt.set_ylabel(r"$Y$ (m)")
    axf.set_title("Front view"); axf.set_xlabel(r"$X$ (m)"); axf.set_ylabel(r"$Z$ (m)")
    if any(g["paper_group_status"] == "unconfirmed" for g in d["groups"]):
        fig.text(0.01, 0.01, "* group mapping to the paper unconfirmed", fontsize=6)
    fig.tight_layout()
    return fig, d


# --- F2: error-colored shapes with histograms, one method ---------------------------------------------

F2_LIMITS = {"position": (10.0, [0, 2, 4, 6, 8, 10]), "orientation": (20.0, [0, 5, 10, 15, 20])}
NUM_BINS = 50


def _hist(all_err: np.ndarray, vmax: float) -> dict:
    edges = np.linspace(0.0, vmax, NUM_BINS + 1)
    counts, _ = np.histogram(np.minimum(all_err, vmax), edges)
    return {"edges": edges, "centers": edges[:-1] + np.diff(edges) / 2, "counts": counts,
            "mean": float(np.mean(all_err)), "median": float(np.median(all_err))}


def f2_data(results) -> dict:
    res = _as_results(results)
    s, P, O = _sim_errors(res)
    return {"s": s, "run_ids": res.run_ids, "label": res.label,
            "estimate_positions": [e.records.data["p"].copy() for e in res.estimates],
            "position_err_mm": P, "orientation_err_deg": O,
            "position_hist": _hist(P.T.reshape(-1), F2_LIMITS["position"][0]),
            "orientation_hist": _hist(O.T.reshape(-1), F2_LIMITS["orientation"][0])}


def _hist_axis(ax, h: dict, vmax: float, ticks, cmap, xlabel: str, fig):
    from matplotlib.colors import Normalize
    import matplotlib.cm as cm
    norm = Normalize(0.0, vmax)
    sm = cm.ScalarMappable(norm=norm, cmap=cmap)
    ax.bar(h["centers"], h["counts"], width=vmax / NUM_BINS, color=sm.to_rgba(h["centers"]), edgecolor="none")
    ax.axvline(min(h["mean"], vmax), color="k", ls="--", lw=0.8, label=f"Mean: {h['mean']:.2f}")
    ax.axvline(min(h["median"], vmax), color="k", ls=":", lw=0.8, label=f"Median: {h['median']:.2f}")
    labels = [str(t) for t in ticks[:-1]] + [f"{ticks[-1]}+"]
    ax.set_xlim(0, vmax); ax.set_xticks(ticks); ax.set_xticklabels(labels)
    ax.set_xlabel(xlabel)
    ax.legend(loc="upper right", fontsize=6)
    cb = fig.colorbar(sm, ax=ax, orientation="horizontal", pad=0.35, fraction=0.08, aspect=30)
    cb.set_ticks(ticks); cb.set_ticklabels(labels)
    return cb


def f2_error_shapes(results, error_cmap: str = "jet", width: float = IEEE_DOUBLE_IN):
    _, plt = _mpl()
    d = f2_data(results)
    fig = plt.figure(figsize=(width, 0.75 * width))
    gs = fig.add_gridspec(2, 2, height_ratios=[3.0, 1.25], hspace=0.25)
    allp = np.vstack(d["estimate_positions"])
    for col, (key, title, xl) in enumerate((("position", "Position error", "Position error (mm)"),
                                           ("orientation", "Orientation error", r"Orientation error ($^\circ$)"))):
        vmax, ticks = F2_LIMITS[key]
        E = d["position_err_mm"] if key == "position" else d["orientation_err_deg"]
        ax = fig.add_subplot(gs[0, col], projection="3d")
        for i, p in enumerate(d["estimate_positions"]):
            _colored_line(ax, p, E[:, i], error_cmap, vmax)
        _equal_3d(ax, allp); _view(ax, 30, 30); _labels_3d(ax)
        ax.set_title(f"{title}, {d['label']}", fontweight="bold")
        axh = fig.add_subplot(gs[1, col])
        _hist_axis(axh, d[f"{key}_hist"], vmax, ticks, error_cmap, xl, fig)
        if col == 0:
            axh.set_ylabel("Number of points")
    return fig, d


# --- F3: mean errors along the backbone, all methods ---------------------------------------------------

def f3_data(results_list: Sequence) -> dict:
    """plotAveErrors.m (pose part): mean over the estimated runs of the position error (mm) at
    every GT sample (simulated) or disk (experimental), and of the orientation error (deg, simulated
    only), one curve per method."""
    rs = load_all(results_list)
    mode = _same_mode(rs)
    out = {"mode": mode, "curves": []}
    for r in rs:
        if mode == "simulated":
            s, P, O = _sim_errors(r)
            c = {"position_mm": P.mean(axis=1), "orientation_deg": O.mean(axis=1)}
        else:
            s, P = _exp_errors(r)
            c = {"position_mm": P.mean(axis=1)}
        if "s" in out and (len(out["s"]) != len(s) or np.max(np.abs(out["s"] - s)) > 1e-6):
            raise ValueError("results with different GT grids")
        out["s"] = s
        out["curves"].append({"label": r.label, "method": r.method, "color": r.color, "n_runs": len(r.run_ids), **c})
    return out


def f3_mean_errors(results_list: Sequence, width: float = IEEE_SINGLE_IN):
    _, plt = _mpl()
    d = f3_data(results_list)
    sim = d["mode"] == "simulated"
    n = len(d["curves"])
    below = n > 2                       # many methods: legend below the panels, clear of the curves
    rows_leg = (n + 2) // 3 if below else 0
    h = (0.9 if sim else 0.55) * width + 0.16 * rows_leg
    fig, axs = plt.subplots(2 if sim else 1, 1, figsize=(width, h), sharex=True, squeeze=False)
    axs = axs[:, 0]
    for c in d["curves"]:
        ls = "--" if c["method"] == "baseline" else "-"
        mk = dict(marker="o", ms=3) if not sim else {}
        axs[0].plot(d["s"], c["position_mm"], ls, color=c["color"], lw=1.3, label=c["label"], **mk)
        if sim:
            axs[1].plot(d["s"], c["orientation_deg"], ls, color=c["color"], lw=1.3, label=c["label"])
    axs[0].set_ylabel("Mean error (mm)")
    axs[0].set_title("Position error" + ("" if sim else " at the disks") + f", mean over {d['curves'][0]['n_runs']} runs")
    if sim:
        axs[1].set_ylabel(r"Mean error ($^\circ$)"); axs[1].set_title("Orientation error")
    axs[-1].set_xlabel(r"Arclength $s$ (m)")
    axs[0].set_xlim(0, d["s"][-1]); axs[0].set_ylim(bottom=0)
    if sim:
        axs[1].set_ylim(bottom=0)
    if below:
        fig.tight_layout(rect=(0, 0.16 * rows_leg / h + 0.02, 1, 1))
        fig.legend(*axs[0].get_legend_handles_labels(), loc="lower center", ncol=3, fontsize=6, frameon=False)
    else:
        axs[0].legend(loc="upper left")
        fig.tight_layout()
    return fig, d


# --- F4: strain field of one run, one method ---------------------------------------------------------

ANG_LABELS = (r"$\kappa_x$", r"$\kappa_y$", r"$\kappa_z$")
LIN_LABELS = (r"$p_x$", r"$p_y$", r"$p_z$")


def f4_data(results, run_id: Optional[int] = None) -> dict:
    res = _as_results(results)
    e = res.estimates[0] if run_id is None else next((x for x in res.estimates if x.run_id == run_id), None)
    if e is None:
        raise ValueError(f"run {run_id} is not among the estimated runs of {res.path}")
    out = {"run_id": e.run_id, "mode": res.mode, "method": res.method, "label": res.label,
           "s_est": e.records.data["s"].copy(), "strain_est": e.records.data["strain"].copy()}
    if res.mode == "simulated":
        g = res.data_by_id()[e.run_id]
        out["s_gt"] = g.records.data["s"].copy()
        out["strain_gt"] = g.records.data["strain"].copy()
    return out


def f4_strain_run(results, run_id: Optional[int] = None, width: float = IEEE_SINGLE_IN):
    """plotRunStrainComparison.m: angular and linear strains of one run; the GT is drawn for
    simulated data only (the experiments have no strain GT)."""
    _, plt = _mpl()
    d = f4_data(results, run_id)
    sim = d["mode"] == "simulated"
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(width, 1.05 * width), sharex=True)
    for k in range(3):
        c = COMPONENT_COLORS[k]
        if sim:
            a1.plot(d["s_gt"], d["strain_gt"][:, k], "-", color=c, lw=1.5, label=f"GT {ANG_LABELS[k]}")
            a2.plot(d["s_gt"], d["strain_gt"][:, 3 + k], "-", color=c, lw=1.5, label=f"GT {LIN_LABELS[k]}")
            a1.plot(d["s_est"], d["strain_est"][:, k], "-.", color=c, lw=1.0, label=f"Est. {ANG_LABELS[k]}")
            a2.plot(d["s_est"], d["strain_est"][:, 3 + k], "--", color=c, lw=1.0, label=f"Est. {LIN_LABELS[k]}")
        else:
            a1.plot(d["s_est"], d["strain_est"][:, k], "-", color=c, lw=1.3, label=f"Est. {ANG_LABELS[k]}")
            a2.plot(d["s_est"], d["strain_est"][:, 3 + k], "-", color=c, lw=1.3, label=f"Est. {LIN_LABELS[k]}")
    a1.set_ylabel("Angular strain (rad/m)"); a1.set_title("Angular strains (bending and torsion)")
    a2.set_ylabel("Linear strain (-)"); a2.set_title("Linear strains (shear and extension)")
    a2.set_xlabel(r"Arclength $s$ (m)")
    a1.legend(ncol=2 if sim else 3, fontsize=5.5, loc="best"); a2.legend(ncol=2 if sim else 3, fontsize=5.5, loc="best")
    a1.set_xlim(d["s_est"][0], d["s_est"][-1])
    fig.suptitle(f"{d['label']}, run {d['run_id']}" + (" vs. GT" if sim else " (no strain GT)"), fontsize=8)
    fig.tight_layout()
    return fig, d


# --- F6: method comparison ---------------------------------------------------------------------------

F6_MODES = {"lin": ("Position error", "mm", 15.0, [0, 5, 10, 15]),
            "ang": ("Orientation error", r"$^\circ$", 70.0, [0, 15, 30, 45, 60, 70])}


def f6_batch_data(results_list: Sequence, mode: str = "lin") -> dict:
    """plotBatchComparisonColors.m: simulated results side by side, colored by the position ('lin',
    0 to 15+ mm) or orientation ('ang', 0 to 70+ deg) error."""
    if mode not in F6_MODES:
        raise ValueError("mode must be 'lin' or 'ang'")
    rs = load_all(results_list)
    title, unit, vmax, ticks = F6_MODES[mode]
    out = {"mode": mode, "vmax": vmax, "ticks": ticks, "title": title, "unit": unit, "sides": []}
    for r in rs:
        s, P, O = _sim_errors(r)
        E = P if mode == "lin" else O
        out["sides"].append({"label": r.label, "method": r.method, "errors": E, "run_ids": r.run_ids,
                             "positions": [e.records.data["p"].copy() for e in r.estimates],
                             "hist": _hist(E.T.reshape(-1), vmax)})
    return out


def f6_batch_comparison(results_list: Sequence, mode: str = "lin", error_cmap: str = "jet",
                        width: float = IEEE_DOUBLE_IN):
    _, plt = _mpl()
    d = f6_batch_data(results_list, mode)
    n = len(d["sides"])
    rows, cols = _grid_shape(n)
    fig = plt.figure(figsize=(width, 0.75 * width * rows * (2.0 / cols if cols < 2 else 1.0)))
    gs = fig.add_gridspec(2 * rows, cols, height_ratios=[3.0, 1.25] * rows, hspace=0.3)
    allp = np.vstack([p for side in d["sides"] for p in side["positions"]])
    for i, side in enumerate(d["sides"]):
        r, c = divmod(i, cols)
        ax = fig.add_subplot(gs[2 * r, c], projection="3d")
        for j, p in enumerate(side["positions"]):
            _colored_line(ax, p, side["errors"][:, j], error_cmap, d["vmax"])
        _equal_3d(ax, allp); _view(ax, 30, 30); _labels_3d(ax)
        if c < cols - 1:
            ax.set_zlabel("")           # the z label of an inner column runs into its right neighbor
        ax.set_title(side["label"], fontweight="bold")
        axh = fig.add_subplot(gs[2 * r + 1, c])
        _hist_axis(axh, side["hist"], d["vmax"], d["ticks"], error_cmap, f"{d['title']} ({d['unit']})", fig)
        if c == 0:
            axh.set_ylabel("Number of points")
    return fig, d


def f6_per_run_data(results_list: Sequence) -> dict:
    """compare_per_run_performance.m (position-error figure): per-run average position error (% of
    L) of each method against the tendon displacement, one panel per group of the estimated runs.
    A group without recorded displacements is drawn against the run order."""
    rs = load_all(results_list)
    if _same_mode(rs) != "experimental":
        raise ValueError("F6 per-run needs experimental results")
    man = datasets.load_manifest(rs[0].dataset_path / "manifest.yaml")
    groups = datasets.load_groups(rs[0].dataset_path / man.files["groups"].path)
    disp = {gr.run_id: gr.tendon_displacement_mm for gr in groups.runs}
    per = [{r["run_id"]: r for r in x.metrics["runs"]} for x in rs]
    out = {"labels": [x.label for x in rs], "methods": [x.method for x in rs], "colors": [x.color for x in rs],
           "panels": []}
    for g in groups.groups:
        ids = [i for i in g.runs if all(i in p for p in per)]
        if not ids:
            continue
        has_disp = all(disp.get(i) is not None for i in ids)
        x = np.array([disp[i] / 10.0 for i in ids]) if has_disp else np.arange(1, len(ids) + 1, dtype=float)
        out["panels"].append({"tag": g.tag, "paper_group": g.paper_group,
                              "paper_group_unconfirmed": g.paper_group_status == "unconfirmed", "run_ids": ids, "x": x,
                              "x_is_displacement": has_disp,
                              "err_pct": [np.array([p[i]["avg_pos_err_pct"] for i in ids]) for p in per]})
    return out


def f6_per_run(results_list: Sequence, width: float = IEEE_SINGLE_IN):
    _, plt = _mpl()
    d = f6_per_run_data(results_list)
    n = len(d["panels"])
    if n == 0:
        raise ValueError("no estimated group in these results")
    fig, axs = plt.subplots(n, 1, figsize=(width, 0.62 * width * n), sharey=True, squeeze=False)
    for p, pan in enumerate(d["panels"]):
        ax = axs[p, 0]
        for y, lab, meth, col in zip(pan["err_pct"], d["labels"], d["methods"], d["colors"]):
            st = "--s" if meth == "baseline" else "-o"
            ax.plot(pan["x"], y, st, color=col, lw=1.2, ms=3.5, mfc=col, label=lab)
        ax.set_xticks(pan["x"])
        ax.set_xlabel(r"$L_\mathrm{act}$ (cm)" if pan["x_is_displacement"] else "Run (tendon displacement not recorded)")
        ax.set_ylabel(r"Avg. pos. error (% of $L$)")
        star = "$^*$" if pan.get("paper_group_unconfirmed") else ""
        title = f"Tag {pan['tag']}" + (f" (paper group {pan['paper_group']}{star})" if pan["paper_group"] else "")
        ax.set_title(title)
        if p == 0:
            ax.legend(loc="upper left")
    lo, hi = axs[0, 0].get_ylim()
    for ax in axs[:, 0]:
        ax.set_yticks(np.arange(math.floor(lo), math.ceil(hi) + 1, 1.0))
    fig.tight_layout()
    return fig, d


# --- F7: experimental shapes, one panel per method ---------------------------------------------------

ARROW_LEN = 0.04


def _colmajor(r9: np.ndarray) -> np.ndarray:
    return np.asarray(r9, dtype=float).reshape(3, 3).T


def f7_data(results_list: Sequence, run_ids: Optional[Sequence[int]] = None) -> dict:
    """plot_experimental_comparison.m: per method, every estimated run's disks (all and active),
    display spline, estimated backbone, and the measured and estimated tip directions."""
    rs = load_all(results_list)
    if _same_mode(rs) != "experimental":
        raise ValueError("F7 needs experimental results")
    out = {"panels": []}
    for r in rs:
        runs = []
        for e, x in _pairs(r):
            if run_ids is not None and e.run_id not in run_ids:
                continue
            ed = e.records.data
            tip_R = _colmajor(ed["R"][-1])
            runs.append({"run_id": e.run_id, "disks": x.positions.copy(), "spline": display_spline(x.positions),
                         "active": list(e.active_indices), "active_points": x.positions[list(e.active_indices)],
                         "estimate": ed["p"].copy(), "est_tip_dir": tip_R[:, 2].copy(),
                         "meas_tip_dir": (x.tip_direction / np.linalg.norm(x.tip_direction)) if x.has_tip_direction else None})
        out["panels"].append({"label": r.label, "method": r.method, "color": r.color, "runs": runs})
    return out


def f7_experimental(results_list: Sequence, run_ids: Optional[Sequence[int]] = None, width: float = IEEE_DOUBLE_IN):
    _, plt = _mpl()
    from matplotlib.lines import Line2D
    d = f7_data(results_list, run_ids)
    n = len(d["panels"])
    rows, cols = _grid_shape(n)
    pw = width / max(cols, 2)
    fig = plt.figure(figsize=(width if cols > 1 else 0.6 * width, pw * 1.2 * rows + 0.12 * width))
    allp = [np.zeros((1, 3))]
    for pan in d["panels"]:
        for r in pan["runs"]:
            allp += [r["disks"], r["estimate"], (r["estimate"][-1] + ARROW_LEN * r["est_tip_dir"])[None, :]]
            if r["meas_tip_dir"] is not None:
                allp.append((r["disks"][-1] + ARROW_LEN * r["meas_tip_dir"])[None, :])
    allp = np.vstack(allp)
    legend_items = []
    for j, pan in enumerate(d["panels"]):
        ax = fig.add_subplot(rows, cols, j + 1, projection="3d")
        col = pan["color"]
        has_dir = False
        for r in pan["runs"]:
            sp, pm, pa, pg = r["spline"], r["disks"], r["active_points"], r["estimate"]
            ax.plot(sp[:, 0], sp[:, 1], sp[:, 2], "-", color=COLOR_GT_LINE, lw=0.8)
            ax.plot(pm[:, 0], pm[:, 1], pm[:, 2], "o", color=COLOR_GT_MARK, ms=2.5)
            ax.plot(pa[:, 0], pa[:, 1], pa[:, 2], "D", color=COLOR_ACTIVE, ms=3)
            ax.plot(pg[:, 0], pg[:, 1], pg[:, 2], "-", color=col, lw=1.2)
            if r["meas_tip_dir"] is not None:
                has_dir = True
                for p0, dd, c, mk in ((pm[-1], r["meas_tip_dir"], (0, 0, 0), "s"), (pg[-1], r["est_tip_dir"], col, "o")):
                    p1 = p0 + ARROW_LEN * dd / np.linalg.norm(dd)
                    ax.plot([p0[0], p1[0]], [p0[1], p1[1]], [p0[2], p1[2]], ":", color=c, lw=1.2)
                    ax.plot([p1[0]], [p1[1]], [p1[2]], mk, color=c, ms=4, mec="w", mew=0.5)
        ax.plot([0], [0], [0], "ks", ms=4)
        ax.set_title(pan["label"], fontweight="bold")
        legend_items.append((pan["label"], col, has_dir))
        _equal_3d(ax, allp); _view(ax, 45, 25); _labels_3d(ax)
    handles = [Line2D([], [], color=COLOR_GT_LINE, marker="o", mfc=COLOR_GT_MARK, mec=COLOR_GT_MARK, ms=3,
                      label="Ground truth"),
               Line2D([], [], color=COLOR_ACTIVE, marker="D", ls="none", ms=3, label="Active measurements")]
    handles += [Line2D([], [], color=c, lw=1.2, label=f"Estimate, {lab}") for lab, c, _ in legend_items]
    if any(h for _, _, h in legend_items):
        handles.append(Line2D([], [], color="k", ls=":", marker="s", ms=4, mec="w", label="Measured tip direction"))
        handles += [Line2D([], [], color=c, ls=":", marker="o", ms=4, mec="w", label=f"Estimated tip direction, {lab}")
                    for lab, c, h in legend_items if h]
    fig.legend(handles=handles, loc="lower center", ncol=3, fontsize=6, frameon=False)
    fig.subplots_adjust(left=0.0, right=1.0, top=0.95, bottom=0.12 / rows, wspace=0.0)
    return fig, d


# --- figure set of a run -------------------------------------------------------------------------------

def file_tags(rs: Sequence[Results]) -> List[str]:
    """File-name tag of each result: the method name, else the folder name when two results share
    a method (for example M2 on two measurement sets), else the folder name and a counter."""
    tags = [r.method_name for r in rs]
    if len(set(tags)) < len(tags):
        tags = [r.path.name for r in rs]
    if len(set(tags)) < len(tags):
        tags = [f"{t}_{i + 1}" for i, t in enumerate(tags)]
    return tags


def default_figures(results_dirs: Sequence[PathLike], out_dir: PathLike, figures: Optional[Sequence[str]] = None,
                    run_id: Optional[int] = None, error_cmap: str = "jet", formats=("pdf", "png")) -> Dict[str, List[str]]:
    """The figures of one or more methods estimated on the same data, written to out_dir:
    F1 (GT of the estimated runs), F3 (all methods), F4 (per method, one run), and
    simulated: F2 (per method), F6 batch comparison (two or more methods, position and orientation);
    experimental: F6 per-run errors, F7 (one panel per method).
    Returns {figure id: [files]}."""
    _, plt = _mpl()
    style(error_cmap)
    rs = load_all(results_dirs)
    mode = _same_mode(rs)
    if len({tuple(sorted(r.run_ids)) for r in rs}) > 1:
        raise ValueError("crest plot: the results estimate different runs; compare results of the same measurement set")
    want = [f.upper() for f in figures] if figures else list(FIGURE_IDS)
    bad = [f for f in want if f not in FIGURE_IDS]
    if bad:
        raise ValueError(f"unknown figure ids {bad}; valid: {', '.join(FIGURE_IDS)}")
    out_dir = Path(out_dir)
    written: Dict[str, List[str]] = {}

    def emit(fid, name, figdata):
        fig, _ = figdata
        written.setdefault(fid, []).extend(str(p) for p in save(fig, out_dir / name, formats))
        plt.close(fig)

    if "F1" in want:
        emit("F1", "F1_gt_overview", f1_gt_overview(rs))
    if "F3" in want:
        emit("F3", "F3_mean_errors", f3_mean_errors(rs))
    for r, tag in zip(rs, file_tags(rs)):
        if "F2" in want and mode == "simulated":
            emit("F2", f"F2_error_shapes_{tag}", f2_error_shapes(r, error_cmap))
        if "F4" in want:
            emit("F4", f"F4_strain_{tag}_run{run_id if run_id else r.run_ids[0]}", f4_strain_run(r, run_id))
    if "F6" in want:
        if mode == "simulated" and len(rs) >= 2:
            emit("F6", "F6_comparison_position", f6_batch_comparison(rs, "lin", error_cmap))
            emit("F6", "F6_comparison_orientation", f6_batch_comparison(rs, "ang", error_cmap))
        elif mode == "experimental":
            emit("F6", "F6_per_run_error", f6_per_run(rs))
    if "F7" in want and mode == "experimental":
        emit("F7", "F7_experimental", f7_experimental(rs, [run_id] if run_id else None))
    return written
