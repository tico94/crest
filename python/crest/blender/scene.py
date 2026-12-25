"""Scene description for Blender renders.

`build_scene` turns one or more crest_estimate outputs into a `scene.json` (schema
`crest/scene/v1`) that the Blender script (`crest/blender/blender_script.py`) turns into objects
without further computation: every position, rotation, per-vertex error, and color is decided here,
so that the geometry rules can be tested without Blender.

Conventions: meters, the backbone tangent is local $+z$, rotations are written as
row-major 3x3 lists, colors as sRGB triples in [0, 1] (the Blender script converts them to scene
linear).

Geometry rules:
- Simulation: GT backbone through every GT sample; disk k (k = 1..n) at the GT sample nearest to
  $s_k = kL/n$ (sample $24k$ for C1) with the GT rotation; hole m of disk k at
  $p_k + R_k r_{m,k}$ with $r_{m,k}$ from the robot's routing law (`crest.robot.hole_positions`),
  base holes (k = 0) at the base frame (the GT starts at the identity); tendons as straight segments
  between consecutive holes from the base to the tip disk; the estimate as a bare backbone through
  the estimate samples (the GT arclengths).
- Experiment: GT as the disk centers and the display spline of the figures (not-a-knot cubic spline
  in the disk index, 100 samples); disks oriented along the spline tangent (display only); no
  tendons; active-measurement markers; tip-direction stems as in F7.
- Errors: simulated, at every GT sample, position $\\|\\hat p - p\\|$ (mm) or orientation (deg, the
  formula of the figures); experimental, position at the disks only, linearly interpolated in $s$
  along the dense estimate for continuous coloring (labeled as interpolated). Section coloring
  assigns each segment the mean error of its section between consecutive disks (experimental: the
  mean of the two disk errors, which is the mean of the linear interpolation).

Visual-only parameters are taken from the robot file's `visual` block when set, otherwise from
the renderer defaults below; `scene.json` records which applies.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Dict, Optional, Sequence, Tuple, Union

import numpy as np

from crest import plotting, robot as robot_mod
from crest.lie import from_colmajor

PathLike = Union[str, Path]
SCHEMA = "crest/scene/v1"

# Renderer defaults for the visual-only parameters.
VISUAL_DEFAULTS_SIM = {
    "disk_outer_radius_factor": 1.25,     # times the largest tendon routing radius
    "disk_thickness": 2.0e-3,             # m
    "tendon_radius": 0.225e-3,            # m (the 0.45 mm tendon of the experimental robot, hardware.yaml)
    "base_plate_size": 0.05,              # m (edge; the base patch of the figures)
    "base_plate_thickness": 4.0e-3,       # m
}
VISUAL_DEFAULTS_EXP = {                   # used where the dataset has no hardware.yaml (or leaves a value open)
    "backbone_radius": 1.0e-3,            # m
    "disk_outer_radius": 10.0e-3,         # m
    "disk_thickness": 2.0e-3,             # m
    "base_plate_size": 0.05,
    "base_plate_thickness": 4.0e-3,
}
# Occlusion variants: the estimate overlaps the GT backbone at millimeter errors.
VARIANTS = {
    "thick-estimate": {"estimate_radius_factor": 1.75, "gt_alpha": 1.0, "disk_alpha": 0.6,
                       "description": "estimate tube 1.75 times the backbone radius; GT backbone and tendons "
                                      "opaque, disks translucent (alpha 0.6)"},
    "ghost-gt": {"estimate_radius_factor": 1.0, "gt_alpha": 0.45, "disk_alpha": 0.45,
                 "description": "GT robot semi-transparent (alpha 0.45), estimate at the backbone radius"},
}
BATCH_GT_RADIUS_FACTOR = 0.6              # batch overlays: thinner GT backbones
MARKER_RADIUS_FACTOR = 2.5                # active-measurement spheres, times the backbone radius
STEM_RADIUS_FACTOR = 0.4                  # tip-direction stems, times the backbone radius
DARK_MARKER_COLOR = (0.85, 0.85, 0.85)    # markers and measured stems on the dark preset (COLOR_ACTIVE elsewhere)
DARK_ESTIMATE_EMISSION = 0.35
TENDON_COLOR = (0.08, 0.08, 0.09)         # near black on the paper and studio presets
DARK_TENDON_COLOR = (0.72, 0.72, 0.74)    # light grey on the dark preset (dark tendons vanish on black)            # emission strength of the error color in the dark preset (visual)
NICE_VMAX = (0.5, 1, 2, 2.5, 5, 10, 15, 20, 25, 30, 40, 50, 60, 70, 80, 90, 100, 120, 150, 180)
DEFAULT_VIEW = {"simulated": (30.0, 30.0), "experimental": (45.0, 25.0)}   # MATLAB (az, el) of F2/F6 and F7
SINGLE_ELEVATION = 18.0                   # single-run renders: lower than the figures, so disks hide less backbone
SIZES = {"column": 1050, "double": 2148, "hd": 1920}                         # px wide (3.5 in, 7.16 in at 300 dpi)


# --- small helpers ----------------------------------------------------------------------------------

def _rows(R: np.ndarray) -> list:
    return [[float(x) for x in row] for row in np.asarray(R, dtype=float)]


def _pts(P: np.ndarray) -> list:
    return [[float(x) for x in p] for p in np.asarray(P, dtype=float)]


def nice_vmax(x: float) -> float:
    """Smallest value of NICE_VMAX at or above x (the color scale of `--vmax auto`)."""
    for v in NICE_VMAX:
        if x <= v + 1e-12:
            return float(v)
    return float(math.ceil(x / 50.0) * 50.0)


def colors_srgb(values: np.ndarray, vmax: float, cmap: str = "jet") -> np.ndarray:
    """Colormap of values / vmax clamped to [0, 1] (values above vmax take the top color, as the
    figures' `vmax+` scales)."""
    import matplotlib
    cm = matplotlib.colormaps[cmap]
    t = np.clip(np.asarray(values, dtype=float) / vmax, 0.0, 1.0)
    return np.asarray(cm(t))[..., :3]


def rotation_minimizing_frames(P: np.ndarray, first_normal: Optional[np.ndarray] = None) -> Tuple[np.ndarray, np.ndarray]:
    """Unit tangents (central differences) and normals transported along the polyline by the double
    reflection method (Wang et al., ACM TOG 27(1), 2008); returns (T, N), each (n, 3)."""
    P = np.asarray(P, dtype=float)
    n = len(P)
    T = np.zeros_like(P)
    T[1:-1] = P[2:] - P[:-2]
    T[0] = P[1] - P[0]
    T[-1] = P[-1] - P[-2]
    T /= np.linalg.norm(T, axis=1)[:, None]
    N = np.zeros_like(P)
    if first_normal is None:
        a = np.array([1.0, 0.0, 0.0]) if abs(T[0, 0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    else:
        a = np.asarray(first_normal, dtype=float)
    N[0] = a - (a @ T[0]) * T[0]
    N[0] /= np.linalg.norm(N[0])
    for i in range(n - 1):
        v1 = P[i + 1] - P[i]
        c1 = v1 @ v1
        if c1 < 1e-30:
            N[i + 1] = N[i]
            continue
        rL = N[i] - (2.0 / c1) * (v1 @ N[i]) * v1
        tL = T[i] - (2.0 / c1) * (v1 @ T[i]) * v1
        v2 = T[i + 1] - tL
        c2 = v2 @ v2
        N[i + 1] = rL if c2 < 1e-30 else rL - (2.0 / c2) * (v2 @ rL) * v2
        N[i + 1] -= (N[i + 1] @ T[i + 1]) * T[i + 1]
        N[i + 1] /= np.linalg.norm(N[i + 1])
    return T, N


def frame_from_z(z: np.ndarray, x_hint: np.ndarray) -> np.ndarray:
    """Rotation whose third column is z and whose first column is x_hint made orthogonal to z."""
    z = np.asarray(z, dtype=float) / np.linalg.norm(z)
    x = np.asarray(x_hint, dtype=float) - (np.asarray(x_hint) @ z) * z
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


# --- errors -----------------------------------------------------------------------------------------

def sim_errors(est, gt, quantity: str) -> np.ndarray:
    """Per-sample error of a simulated run: position (mm) or orientation (deg), the quantities of F2."""
    ed, gd = est.records.data, gt.records.data
    if len(ed) != len(gd) or np.max(np.abs(ed["s"] - gd["s"])) > 1e-9:
        raise ValueError(f"run {est.run_id}: the estimate samples are not the GT samples")
    if quantity == "position":
        return np.linalg.norm(ed["p"] - gd["p"], axis=1) * 1000.0
    if quantity == "orientation":
        return plotting.orientation_error_deg(gd["R"], ed["R"])
    raise ValueError(f"unknown quantity {quantity!r}")


def exp_disk_errors(est, run) -> Tuple[np.ndarray, np.ndarray]:
    """(disk sample indices in the dense estimate, position errors at the disks in mm)."""
    ed = est.records.data
    idx = []
    for s in run.s:
        k = int(np.argmin(np.abs(ed["s"] - s)))
        if abs(ed["s"][k] - s) > plotting.DISK_MATCH_TOL:
            raise ValueError(f"run {est.run_id}: disk at s = {s:.6g} m is not a dense output sample")
        idx.append(k)
    idx = np.array(idx)
    return idx, np.linalg.norm(ed["p"][idx] - run.positions, axis=1) * 1000.0


def section_of_segments(s: np.ndarray, s_sections: np.ndarray) -> np.ndarray:
    """Section index of each segment [s_i, s_i+1] (by its midpoint) for section bounds s_sections."""
    mid = 0.5 * (s[:-1] + s[1:])
    k = np.searchsorted(s_sections, mid, side="right") - 1
    return np.clip(k, 0, len(s_sections) - 2)


def section_means_sim(err: np.ndarray, s: np.ndarray, s_sections: np.ndarray) -> np.ndarray:
    """Mean of the sample errors of each section (samples with s in [s_k, s_k+1], both ends included)."""
    out = np.zeros(len(s_sections) - 1)
    for k in range(len(out)):
        m = (s >= s_sections[k] - 1e-12) & (s <= s_sections[k + 1] + 1e-12)
        out[k] = float(np.mean(err[m]))
    return out


# --- per-run geometry -------------------------------------------------------------------------------

def sim_robot(gt, cfg) -> dict:
    """GT robot of a simulated run: backbone, disks with holes, tendons."""
    gd = gt.records.data
    s = gd["s"]
    n = cfg.disks.count
    s_disk = robot_mod.disk_arclengths(cfg)          # k = 0 (base) .. n
    holes_local = robot_mod.hole_positions(cfg)      # (n + 1, T, 3)
    Rs = from_colmajor(gd["R"])
    idx = np.array([int(np.argmin(np.abs(s - sk))) for sk in s_disk])
    disks, holes_world = [], np.zeros((n + 1, len(cfg.tendons), 3))
    for k in range(n + 1):
        p, R = gd["p"][idx[k]], Rs[idx[k]]
        holes_world[k] = p + holes_local[k] @ R.T
        if k >= 1:
            disks.append({"k": k, "s": float(s[idx[k]]), "s_nominal": float(s_disk[k]), "sample": int(idx[k]),
                          "center": _pts(p[None])[0], "rotation": _rows(R), "holes": _pts(holes_world[k])})
    tendons = [{"m": m + 1, "points": _pts(holes_world[:, m, :])} for m in range(len(cfg.tendons))]
    return {"backbone": _pts(gd["p"]), "s": [float(x) for x in s], "disks": disks, "tendons": tendons,
            "section_bounds": [float(s[i]) for i in idx]}


def exp_robot(run, n_spline: int = 100) -> dict:
    """GT of an experimental run: disk centers, display spline, disks along the spline tangent (display only)."""
    from scipy.interpolate import CubicSpline
    pts = np.asarray(run.positions, dtype=float)
    k = len(pts)
    t = np.arange(1, k + 1, dtype=float)
    cs = CubicSpline(t, pts, axis=0, bc_type="not-a-knot")
    spline = cs(np.linspace(1.0, float(k), n_spline))
    tang = cs(t, 1)
    disks, x = [], np.array([1.0, 0.0, 0.0])
    for i in range(k):
        R = frame_from_z(tang[i], x)
        x = R[:, 0]
        disks.append({"k": i, "s": float(run.s[i]), "center": _pts(pts[i][None])[0], "rotation": _rows(R),
                      "display_only": True})
    return {"spline": _pts(spline), "disk_centers": _pts(pts), "disks": disks, "s_disks": [float(x) for x in run.s]}


# --- camera -----------------------------------------------------------------------------------------

def camera_basis(azimuth_deg: float, elevation_deg: float) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """(forward, right, up) of a camera looking at the target from MATLAB view(az, el) (z up)."""
    az = math.radians(azimuth_deg - 90.0)          # matplotlib azimuth, from +x (plotting._view)
    el = math.radians(elevation_deg)
    to_cam = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
    f = -to_cam
    r = np.cross(f, [0.0, 0.0, 1.0]); r /= np.linalg.norm(r)
    u = np.cross(r, f)
    return f, r, u


def project(points: np.ndarray, cam: dict) -> np.ndarray:
    """Normalized image coordinates (x right, y up, both in [0, 1] inside the frame) and depth, the
    convention of bpy_extras.object_utils.world_to_camera_view; returns (n, 3)."""
    P = np.asarray(points, dtype=float)
    R = np.asarray(cam["rotation"], dtype=float)       # columns: camera x (right), y (up), z (backwards)
    c = np.asarray(cam["location"], dtype=float)
    q = (P - c) @ R                                      # camera coordinates
    rx, ry = cam["resolution"]
    if rx >= ry:
        sx, sy = 1.0, ry / rx
    else:
        sx, sy = rx / ry, 1.0
    depth = -q[:, 2]
    if cam["projection"] == "ortho":
        half = cam["ortho_scale"] / 2.0
        x, y = q[:, 0] / half, q[:, 1] / half
    else:
        half = cam["sensor_width"] / 2.0 / cam["lens"]  # tan of the half angle of the larger dimension
        x, y = q[:, 0] / (depth * half), q[:, 1] / (depth * half)
    return np.column_stack([0.5 + 0.5 * x / sx, 0.5 + 0.5 * y / sy, depth])


def fit_camera(points: np.ndarray, azimuth: float, elevation: float, projection: str, width_px: int,
               margin: float = 0.08, lens: float = 70.0, max_aspect: float = 1.6, min_aspect: float = 0.3,
               height_px: Optional[int] = None) -> dict:
    """Camera that frames all points with the given margin (fraction of the frame on each side)."""
    P = np.asarray(points, dtype=float)
    f, r, u = camera_basis(azimuth, elevation)
    R = np.column_stack([r, u, -f])
    x, y = P @ r, P @ u
    w, h = x.max() - x.min(), y.max() - y.min()
    cx, cy = 0.5 * (x.max() + x.min()), 0.5 * (y.max() + y.min())
    mid_depth = 0.5 * ((P @ f).max() + (P @ f).min())
    target = cx * r + cy * u + mid_depth * f
    if height_px is None:
        aspect = float(np.clip(h / max(w, 1e-9), min_aspect, max_aspect))   # height / width
        height_px = int(round(width_px * aspect / 2.0)) * 2
    res = [int(width_px), int(height_px)]
    extent = float(np.linalg.norm(P.max(axis=0) - P.min(axis=0)))
    cam = {"projection": projection, "rotation": _rows(R), "resolution": res, "azimuth_deg": azimuth,
           "elevation_deg": elevation, "target": _pts(target[None])[0], "sensor_width": 36.0, "lens": lens,
           "clip_start": 1e-3, "clip_end": 100.0}

    def inside(c):
        q = project(P, c)
        return np.all(np.abs(q[:, 0] - 0.5) <= 0.5 - margin) and np.all(np.abs(q[:, 1] - 0.5) <= 0.5 - margin)

    if projection == "ortho":
        dist = 3.0 * extent + 1.0
        cam["location"] = _pts((target - dist * f)[None])[0]
        lo, hi = 1e-4, 10.0 * extent + 1.0
        for _ in range(60):
            mid = 0.5 * (lo + hi); cam["ortho_scale"] = mid
            lo, hi = (lo, mid) if inside(cam) else (mid, hi)
        cam["ortho_scale"] = hi
    else:
        half = cam["sensor_width"] / 2.0 / lens
        for _ in range(3):                  # fit the distance, then center the projected bounds, repeat
            lo, hi = 1e-3, 200.0 * extent + 1.0
            for _ in range(80):
                mid = 0.5 * (lo + hi); cam["location"] = _pts((target - mid * f)[None])[0]
                if np.all(project(P, cam)[:, 2] > 0) and inside(cam):
                    hi = mid
                else:
                    lo = mid
            cam["location"] = _pts((target - hi * f)[None])[0]
            q = project(P, cam)
            dx = 0.5 * (q[:, 0].max() + q[:, 0].min()) - 0.5
            dy = 0.5 * (q[:, 1].max() + q[:, 1].min()) - 0.5
            rx, ry = res
            sx, sy = (1.0, ry / rx) if rx >= ry else (rx / ry, 1.0)
            target = target + (2.0 * dx * sx * half * hi) * r + (2.0 * dy * sy * half * hi) * u
        cam["location"] = _pts((target - hi * f)[None])[0]
        cam["target"] = _pts(target[None])[0]
        cam["distance"] = hi
    return cam


# --- scene ------------------------------------------------------------------------------------------

def _load_robot_for(res: "plotting.Results"):
    p = res.dataset_path / "robot.yaml"
    return robot_mod.load_robot(p) if p.is_file() else None


def _visual(mode: str, cfg, variant: str, hardware=None) -> dict:
    v = dict(VARIANTS[variant])
    v["variant"] = variant
    if mode == "simulated":
        vis = cfg.visual
        rmax = max(t.radius for t in cfg.tendons)
        cs = cfg.backbone.cross_section
        bb = getattr(cs, "outer_radius", None)
        out = {"backbone_radius": float(bb) if bb else 1.0e-3,
               "backbone_radius_source": "robot.yaml cross_section.outer_radius" if bb else "renderer default (visual)",
               "disk_outer_radius": float(vis.disk_outer_radius or VISUAL_DEFAULTS_SIM["disk_outer_radius_factor"] * rmax),
               "disk_thickness": float(vis.disk_thickness or VISUAL_DEFAULTS_SIM["disk_thickness"]),
               "tendon_radius": float(vis.tendon_radius or VISUAL_DEFAULTS_SIM["tendon_radius"]),
               "base_plate_size": VISUAL_DEFAULTS_SIM["base_plate_size"],
               "base_plate_thickness": VISUAL_DEFAULTS_SIM["base_plate_thickness"]}
        approved = all(getattr(vis, k) is not None for k in ("disk_outer_radius", "disk_thickness", "tendon_radius"))
    else:
        out = dict(VISUAL_DEFAULTS_EXP)
        out["backbone_radius_source"] = "renderer default (visual)"
        approved = False
        if hardware is not None:
            out["backbone_radius"] = hardware.backbone.diameter_m / 2.0
            out["disk_outer_radius"] = hardware.disks.outer_radius_m
            out["backbone_radius_source"] = "hardware.yaml backbone.diameter_m / 2"
            out["disk_outer_radius_source"] = "hardware.yaml disks.outer_radius_m"
            if hardware.visual.disk_thickness_m:
                out["disk_thickness"] = hardware.visual.disk_thickness_m
            out["hardware_source"] = hardware.source
            approved = True
    out.update(v)
    if mode == "simulated":
        out["status"] = "approved (robot.yaml visual block)" if approved else "renderer defaults, proposed"
    else:
        out["status"] = ("backbone and disk radii from hardware.yaml; disk thickness and base plate renderer defaults"
                         if approved else "renderer defaults, proposed")
    return out


def build_scene(results: Sequence[PathLike], run_ids: Optional[Sequence[int]] = None, mode: Optional[str] = None,
                layout: str = "side-by-side", quantity: str = "position", coloring: str = "continuous",
                variant: str = "thick-estimate", preset: str = "dark", cmap: str = "jet",
                vmax: Union[str, float] = "auto", azimuth: Optional[float] = None, elevation: Optional[float] = None,
                projection: Optional[str] = None, size: str = "double", preview: bool = False,
                width_px: Optional[int] = None, aspect: Optional[float] = None, light_power: float = 12.0,
                markers: bool = True, show_disks_in_batch: bool = False, engine: str = "cycles",
                samples: Optional[int] = None, transparent: bool = False, hdri: Optional[str] = None,
                seed: int = 0, view_transform: str = "Standard") -> dict:
    """The scene description for crest_estimate outputs (one folder per method,
    estimated on the same runs).

    mode: `single` (one run: the GT robot and the estimate of every method), `batch` (every selected
    run overlaid, as [Ticozzi2026, Fig. 3]); default `single` with one run id, else `batch`.
    layout (several methods): `side-by-side` (one panel per method, a GT copy in each) or `overlay`
    (one GT, the estimates in their method colors instead of error colors)."""
    rs = plotting.load_all(list(results))
    data_mode = plotting._same_mode(rs)
    if any(r.run_ids != rs[0].run_ids for r in rs):
        raise ValueError("the results estimate different runs")
    if quantity == "orientation" and data_mode != "simulated":
        raise ValueError("orientation errors exist only for simulated data")
    if variant not in VARIANTS:
        raise ValueError(f"unknown variant {variant!r}; choose from {sorted(VARIANTS)}")
    if coloring not in ("continuous", "section"):
        raise ValueError("coloring is continuous or section")
    if layout not in ("side-by-side", "overlay"):
        raise ValueError("layout is side-by-side or overlay")
    ids = list(run_ids) if run_ids else ([rs[0].run_ids[0]] if (mode or "single") == "single" else list(rs[0].run_ids))
    missing = [i for i in ids if i not in rs[0].run_ids]
    if missing:
        raise ValueError(f"run ids {missing} were not estimated (estimated: {rs[0].run_ids})")
    mode = mode or ("single" if len(ids) == 1 else "batch")
    if mode == "single" and len(ids) != 1:
        raise ValueError("single mode renders one run; use --mode batch for several")
    cfg = _load_robot_for(rs[0]) if data_mode == "simulated" else None
    if data_mode == "simulated" and cfg is None:
        raise ValueError(f"{rs[0].dataset_path}: no robot.yaml, needed for disks and tendons")
    hw = None
    if data_mode == "experimental":
        from crest import datasets as ds_mod
        man = ds_mod.load_manifest(rs[0].dataset_path / "manifest.yaml")
        if "hardware" in man.files:
            hw = ds_mod.load_hardware(rs[0].dataset_path / man.files["hardware"].path)
    vis = _visual(data_mode, cfg, variant, hw)
    rb = vis["backbone_radius"]
    unit = "mm" if quantity == "position" else "deg"
    use_error_colors = not (len(rs) > 1 and layout == "overlay")
    mark_color = DARK_MARKER_COLOR if preset == "dark" else plotting.COLOR_ACTIVE

    # errors and geometry per method and run
    per = []
    for r in rs:
        by_est = {e.run_id: e for e in r.estimates}
        by_dat = r.data_by_id()
        rows = []
        for i in ids:
            e, d = by_est[i], by_dat[i]
            ed = e.records.data
            if data_mode == "simulated":
                err = sim_errors(e, d, quantity)
                rob = sim_robot(d, cfg)
                sec_bounds = np.array(rob["section_bounds"])
                sec = section_means_sim(err, d.records.data["s"], sec_bounds)
                seg_sec = section_of_segments(ed["s"], sec_bounds)
                rows.append({"run_id": i, "robot": rob, "est_points": ed["p"], "est_s": ed["s"], "err": err,
                             "seg_err": sec[seg_sec], "section_err": sec, "interpolated": False,
                             "est_R": from_colmajor(ed["R"]), "estimate": e})
            else:
                idx, derr = exp_disk_errors(e, d)
                rob = exp_robot(d)
                err = np.interp(ed["s"], ed["s"][idx], derr)
                sec = 0.5 * (derr[:-1] + derr[1:])
                seg_sec = section_of_segments(ed["s"], ed["s"][idx])
                rows.append({"run_id": i, "robot": rob, "est_points": ed["p"], "est_s": ed["s"], "err": err,
                             "disk_err": derr, "disk_idx": idx, "seg_err": sec[seg_sec], "section_err": sec,
                             "interpolated": True, "est_R": from_colmajor(ed["R"]), "estimate": e, "data": d})
        per.append(rows)

    all_err = np.concatenate([row["err"] for rows in per for row in rows])
    vmax_v = nice_vmax(float(np.max(all_err))) if vmax == "auto" else float(vmax)

    # measurements (markers)
    meas = {}
    if markers:
        ms_path = rs[0].path / "measurements.json"
        if ms_path.is_file():
            ms = json.loads(ms_path.read_text())
            for run in ms["runs"]:
                pts = []
                for m in run["measurements"]:
                    if m["type"] == "position":
                        pts.append(m["value"])
                    elif m["type"] == "pose":
                        pts.append(m["value"]["t"])
                meas[run["run_id"]] = pts

    # panels
    n_panels = len(rs) if (len(rs) > 1 and layout == "side-by-side") else 1
    az0, el0 = DEFAULT_VIEW[data_mode]
    az = az0 if azimuth is None else float(azimuth)
    el = (SINGLE_ELEVATION if mode == "single" else el0) if elevation is None else float(elevation)
    projection = projection or ("persp" if (mode == "single" and n_panels == 1) else "ortho")
    _, right, _ = camera_basis(az, el)

    def panel_points(rows):
        P = [np.zeros((1, 3))]
        for row in rows:
            rob = row["robot"]
            P.append(np.asarray(rob["backbone"] if data_mode == "simulated" else rob["spline"]))
            P.append(row["est_points"])
            if data_mode == "simulated" and mode == "single":
                for t in rob["tendons"]:
                    P.append(np.asarray(t["points"]))
        return np.vstack(P)

    base_pts = np.vstack([panel_points(rows) for rows in per])
    # panel spacing along the camera's right vector: the panel width seen by the camera plus a gap
    w = float((base_pts @ right).max() - (base_pts @ right).min())
    spacing = w * 1.25 + (2 * vis["disk_outer_radius"] if mode == "single" else 0.0)
    offsets = [(k - (n_panels - 1) / 2.0) * spacing * right for k in range(n_panels)]

    objects: Dict[str, list] = {"gt_backbones": [], "disks": [], "tendons": [], "estimates": [], "markers": [],
                                "stems": [], "spline_points": [], "base_plates": []}
    panels = []
    for pk in range(n_panels):
        off = offsets[pk]
        methods_here = [k for k in range(len(rs))] if n_panels == 1 else [pk]
        panels.append({"index": pk, "offset": _pts(off[None])[0],
                       "label": rs[pk].label if n_panels > 1 else (rs[0].label if len(rs) == 1 else "overlay"),
                       "methods": [rs[k].method_name for k in methods_here]})
        objects["base_plates"].append({"panel": pk, "center": _pts(off[None])[0], "size": vis["base_plate_size"],
                                       "thickness": vis["base_plate_thickness"]})
        rows0 = per[methods_here[0]]
        for row in rows0:
            rob = row["robot"]
            gt_r = rb if mode == "single" else rb * BATCH_GT_RADIUS_FACTOR
            if data_mode == "simulated":
                objects["gt_backbones"].append({"panel": pk, "run_id": row["run_id"],
                                                "points": _pts(np.asarray(rob["backbone"]) + off), "radius": gt_r})
                if mode == "single" or show_disks_in_batch:
                    for dsk in rob["disks"]:
                        objects["disks"].append({"panel": pk, "run_id": row["run_id"], "k": dsk["k"], "s": dsk["s"],
                                                 "sample": dsk["sample"],
                                                 "center": _pts((np.asarray(dsk["center"]) + off)[None])[0],
                                                 "rotation": dsk["rotation"],
                                                 "holes": _pts(np.asarray(dsk["holes"]) + off),
                                                 "outer_radius": vis["disk_outer_radius"], "thickness": vis["disk_thickness"],
                                                 "display_only": False})
                    for t in rob["tendons"]:
                        objects["tendons"].append({"panel": pk, "run_id": row["run_id"], "m": t["m"],
                                                   "points": _pts(np.asarray(t["points"]) + off), "radius": vis["tendon_radius"]})
            else:
                objects["gt_backbones"].append({"panel": pk, "run_id": row["run_id"], "display_spline": True,
                                                "points": _pts(np.asarray(rob["spline"]) + off), "radius": gt_r})
                objects["spline_points"].append({"panel": pk, "run_id": row["run_id"],
                                                 "points": _pts(np.asarray(rob["disk_centers"]) + off),
                                                 "radius": rb * 1.6})
                if mode == "single" or show_disks_in_batch:
                    for dsk in rob["disks"]:
                        if dsk["k"] == 0:
                            continue           # disk 0 sits on the base plate
                        objects["disks"].append({"panel": pk, "run_id": row["run_id"], "k": dsk["k"], "s": dsk["s"],
                                                 "center": _pts((np.asarray(dsk["center"]) + off)[None])[0],
                                                 "rotation": dsk["rotation"], "holes": [],
                                                 "outer_radius": vis["disk_outer_radius"], "thickness": vis["disk_thickness"],
                                                 "display_only": True})
            if markers and mode == "single":
                if data_mode == "experimental":
                    act = list(row["estimate"].active_indices)
                    pts = np.asarray(row["data"].positions)[act]
                else:
                    pts = np.asarray(meas.get(row["run_id"], []), dtype=float).reshape(-1, 3)
                for p in pts:
                    objects["markers"].append({"panel": pk, "run_id": row["run_id"], "kind": "active_measurement",
                                               "center": _pts((p + off)[None])[0], "radius": rb * MARKER_RADIUS_FACTOR,
                                               "color": list(mark_color)})
            if data_mode == "experimental" and mode == "single" and row["data"].has_tip_direction:
                d = np.asarray(row["data"].tip_direction, dtype=float)
                d = d / np.linalg.norm(d)
                p0 = np.asarray(row["data"].positions)[-1]
                objects["stems"].append({"panel": pk, "run_id": row["run_id"], "kind": "measured",
                                         "start": _pts((p0 + off)[None])[0],
                                         "end": _pts((p0 + plotting.ARROW_LEN * d + off)[None])[0],
                                         "radius": rb * STEM_RADIUS_FACTOR, "color": list(mark_color)})
        for k in methods_here:
            r = rs[k]
            for row in per[k]:
                er = rb * vis["estimate_radius_factor"]
                ent = {"panel": pk, "run_id": row["run_id"], "method": r.method_name, "label": r.label,
                       "method_color": list(r.color), "points": _pts(row["est_points"] + off),
                       "s": [float(x) for x in row["est_s"]], "radius": er,
                       "vertex_error": [float(x) for x in row["err"]],
                       "segment_error": [float(x) for x in row["seg_err"]],
                       "section_error": [float(x) for x in row["section_err"]],
                       "interpolated_between_disks": row["interpolated"]}
                if use_error_colors:
                    ent["vertex_color"] = _pts(colors_srgb(row["err"], vmax_v, cmap))
                    ent["segment_color"] = _pts(colors_srgb(row["seg_err"], vmax_v, cmap))
                else:
                    ent["vertex_color"] = [list(r.color)] * len(row["err"])
                    ent["segment_color"] = [list(r.color)] * len(row["seg_err"])
                if data_mode == "experimental":
                    ent["disk_error"] = [float(x) for x in row["disk_err"]]
                    ent["disk_sample"] = [int(x) for x in row["disk_idx"]]
                objects["estimates"].append(ent)
                if data_mode == "experimental" and mode == "single":
                    tip = row["est_points"][-1]
                    dirn = row["est_R"][-1][:, 2]
                    objects["stems"].append({"panel": pk, "run_id": row["run_id"], "kind": "estimated", "method": r.method_name,
                                             "start": _pts((tip + off)[None])[0],
                                             "end": _pts((tip + plotting.ARROW_LEN * dirn + off)[None])[0],
                                             "radius": rb * STEM_RADIUS_FACTOR, "color": list(r.color)})

    # framing
    frame_pts = [np.asarray(o["points"]) for key in ("gt_backbones", "tendons", "estimates") for o in objects[key]]
    for o in objects["disks"]:
        c, Rk, ro = np.asarray(o["center"]), np.asarray(o["rotation"]), o["outer_radius"]
        ang = np.linspace(0, 2 * np.pi, 16, endpoint=False)
        frame_pts.append(c + (ro * np.column_stack([np.cos(ang), np.sin(ang), np.zeros_like(ang)])) @ Rk.T)
    for o in objects["stems"]:
        frame_pts.append(np.asarray([o["start"], o["end"]]))
    for o in objects["base_plates"]:
        h = o["size"] / 2.0
        c = np.asarray(o["center"])
        frame_pts.append(c + np.array([[-h, -h, 0], [h, -h, 0], [h, h, 0], [-h, h, 0]]))
    allp = np.vstack(frame_pts)
    if width_px is None:
        width_px = SIZES[size]
        if preview:
            width_px = int(width_px * 0.5)
    height_px = None
    if aspect is not None:
        height_px = int(round(width_px * aspect / 2.0)) * 2
    elif size == "hd":
        height_px = int(round(width_px * 1080 / 1920 / 2.0)) * 2
    cam = fit_camera(allp, az, el, projection, width_px, height_px=height_px)
    zmin = float(allp[:, 2].min())

    scene = {
        "schema": SCHEMA,
        "units": "m", "tangent": "+z", "rotation_layout": "row-major", "color_space": "sRGB",
        "source": {"results": [str(r.path) for r in rs], "methods": [r.method_name for r in rs],
                   "labels": [r.label for r in rs], "run_ids": ids, "data_mode": data_mode,
                   "dataset": str(rs[0].dataset_path), "robot": cfg.name if cfg else None},
        "mode": mode, "layout": layout if len(rs) > 1 else None, "panels": panels,
        "coloring": {"quantity": quantity, "unit": unit, "cmap": cmap, "vmin": 0.0, "vmax": vmax_v,
                     "mode": coloring, "error_colors": use_error_colors,
                     "max_error": float(np.max(all_err)),
                     "interpolated_between_disks": data_mode == "experimental",
                     "label": ("Position error (mm)" if quantity == "position" else "Orientation error (deg)")},
        "visual": vis,
        "objects": objects,
        "camera": cam,
        "lighting": {"preset": preset, "hdri": hdri, "power": light_power, "floor_z": zmin - vis["base_plate_thickness"],
                     "extent": float(np.linalg.norm(allp.max(axis=0) - allp.min(axis=0))),
                     "center": _pts((0.5 * (allp.max(axis=0) + allp.min(axis=0)))[None])[0]},
        "render": {"engine": engine, "samples": samples or (32 if preview else 256), "seed": seed,
                   "resolution": cam["resolution"], "transparent": transparent, "view_transform": view_transform,
                   "look": "None", "denoise": True, "preview": preview,
                   "tube_segments": 12 if preview else 24, "disk_segments": 48 if preview else 96,
                   # dark preset: a faint emission of the error color keeps the low end of the colormap
                   # (dark blue for jet) visible against the near-black backdrop
                   "estimate_emission": DARK_ESTIMATE_EMISSION if preset == "dark" else 0.0,
                   "tendon_color": list(DARK_TENDON_COLOR if preset == "dark" else TENDON_COLOR)},
    }
    return scene


def write_scene(scene: dict, path: PathLike) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(scene, indent=None, separators=(",", ":")) + "\n")
    return path
