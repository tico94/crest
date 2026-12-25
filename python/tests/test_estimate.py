"""Tests of crest.estimate.

- DOF conversion, its rejections, and the method schema;
- every method preset resolves to the basis parameters of the results of [Ticozzi2026];
- every paper entry maps to one paper measurement set, one preset, and one dataset;
- the printed-metric formats of crest.paper;
- end to end through crest_estimate (skipped without the binaries): errors recomputed in Python
  from estimates.bin and the GT equal metrics.json to 1e-12; the S2 association warnings;
  states.json q of size S.
"""

import json
import math
import struct
import sys

import numpy as np
import pytest

from crest import datasets, estimate
from crest.io import binary

from conftest import REPO, bin_dir

from crest import paper

BASIS_PARAMETERS = {  # degrees, control points, or elements of the results of [Ticozzi2026]
    "M1_monomial": [4, 4, 3, 0, 1, 1], "M2_fem_linear": [5] * 6, "M3_bspline": [8, 10, 5, -1, -1, -1],
    "R_legendre": [4, 4, 3, 0, 1, 1], "R_fem_quadratic": [4, 4, 1, 0, 1, 1], "R_fem_cubic": [3, 3, 1, 0, 1, 1]}


# --- DOF conversion and method schema --------------------------------------------------------------

def test_dofs_conversion_rules():
    assert estimate.dofs_to_parameters("monomial", [5, 5, 4, 1, 2, 0]) == [4, 4, 3, 0, 1, -1]
    assert estimate.dofs_to_parameters("legendre", [1, 0, 3, 3, 3, 3]) == [0, -1, 2, 2, 2, 2]
    assert estimate.dofs_to_parameters("bspline", [4, 10, 0, 0, 0, 0]) == [4, 10, -1, -1, -1, -1]
    assert estimate.dofs_to_parameters("fem_linear", [6, 2, 0, 6, 6, 6]) == [5, 1, 0, 5, 5, 5]
    assert estimate.dofs_to_parameters("fem_quadratic", [9, 3, 0, 5, 3, 3]) == [4, 1, 0, 2, 1, 1]
    assert estimate.dofs_to_parameters("fem_cubic", [10, 4, 0, 7, 4, 4]) == [3, 1, 0, 2, 1, 1]


@pytest.mark.parametrize("basis,dofs", [("bspline", [3, 4, 4, 4, 4, 4]), ("fem_linear", [1, 6, 6, 6, 6, 6]),
                                        ("fem_quadratic", [4, 3, 3, 3, 3, 3]), ("fem_quadratic", [1, 3, 3, 3, 3, 3]),
                                        ("fem_cubic", [5, 4, 4, 4, 4, 4]), ("fem_cubic", [1, 4, 4, 4, 4, 4]),
                                        ("monomial", [-1, 1, 1, 1, 1, 1]), ("no_such_basis", [1] * 6)])
def test_dofs_conversion_rejections(basis, dofs):
    with pytest.raises(ValueError):
        estimate.dofs_to_parameters(basis, dofs)


def test_presets_resolve_to_basis_parameters():
    for name, ints in BASIS_PARAMETERS.items():
        blk = estimate.resolve_method(estimate.load_method(REPO / "configs" / "methods" / f"{name}.yaml"))
        assert blk["proposed"]["basis_parameters"] == ints, name
        assert blk["proposed"]["strain_prior_sigma"] == [3000.0] * 3 + [30.0] * 3
        assert blk["proposed"]["magnus_sigma"] == [1e-6] * 6 and blk["estimation_nodes"] == 11
    b = estimate.resolve_method(estimate.load_method(REPO / "configs" / "methods" / "B_baseline.yaml"))
    assert b["baseline"] == {"Qc_diag": [1000.0] * 3 + [1.0] * 3, "relative_error_tol": 1e-9}


def test_method_schema():
    base = {"schema": "crest/method/v1", "name": "x", "method": "proposed"}
    cfg = estimate.MethodConfig.model_validate(base)  # defaults: M2
    assert estimate.resolve_method(cfg)["proposed"]["basis_parameters"] == [5] * 6
    for bad in ({"proposed": {"basis": "bspline"}},                                    # no DOFs for a non-default basis
                {"proposed": {"dofs_per_component": [6] * 6, "basis_parameters": [5] * 6}},
                {"proposed": {"divisions": 3}},                                         # 10 not divisible by 3
                {"proposed": {"magnus_sigma": [1e-6, 1e-6]}},
                {"proposed": {"strain_prior_sigma": [0, 1, 1, 1, 1, 1]}},
                {"extra": 1}, {"schema": "crest/method/v2"}, {"estimation_nodes": 1}):
        with pytest.raises(Exception):
            estimate.MethodConfig.model_validate({**base, **bad})
    raw = estimate.MethodConfig.model_validate({**base, "proposed": {"basis": "bspline", "basis_parameters": [8, 10, 5, -1, -1, -1]}})
    assert estimate.resolve_method(raw)["proposed"]["basis_parameters"] == [8, 10, 5, -1, -1, -1]


# --- paper entries ---------------------------------------------------------------------------------

def test_every_paper_entry_maps(tmp_path):
    entries = paper.entries()
    assert len(entries) == 61
    for e in entries:
        req = estimate.paper_request(e["id"], tmp_path / e["id"])
        assert req["schema"] == "crest/estimate/v1" and req["name"] == e["id"]
        set_name = req["measurements"].rsplit("/", 1)[-1]
        if e["group"] == "exp":
            assert set_name == f"{e['scenario']}_{e['tag']}.json"
            assert req["data"]["mode"] == "experimental" and req["data"]["name"] == "uiuc_tdcr"
        elif e["group"] == "sensitivity":
            assert set_name == f"S1_c{e['c']:g}.json"
        else:
            assert set_name == f"{e['scenario']}.json"
        assert (req["method"]["method"] == "baseline") == (e["method"] == "B")


def test_printed_metric_formats():
    sim = {"data_mode": "simulated", "aggregate": {
        "avg_pos_err_m": 0.0022646707051538805, "std_pos_err_m": 0.000868635128399992,
        "max_pos_err_m": 0.0069934857227876325, "avg_rot_err_rad": 0.0698597826530429,
        "std_rot_err_rad": 0.03804845246808688, "max_rot_err_rad": 0.2541193156855537,
        "tip_pos_err": {"avg_m": 0.00187, "std_m": 0.0007, "max_m": 0.00349, "avg_rel": 0.0047, "std_rel": 0.0018,
                        "max_rel": 0.0087}, "avg_iterations": 3.8833333333333337, "std_iterations": 0.3693086634360056}}
    p = paper.printed_metrics(sim)
    # The published entry sim-S1-B printed these values (references/published-macos-arm64.json).
    assert p["Avg Pos Error"] == [2.26, 0.87] and p["Max Pos Error"] == [6.99]
    assert p["Avg Rot Error"] == [4.0, 2.18] and p["Max Rot Error"] == [14.56]
    assert p["Avg Iterations"] == [3.88, 0.37]
    exp = {"data_mode": "experimental", "aggregate": {
        "n_runs": 5, "avg_pos_err_m": 0.0018481234567, "std_pos_err_m": 0.0008, "max_pos_err_m": 0.00794,
        "tip_rot_err": {"n_runs_with_direction": 4, "avg_rad": 0.17627825445142729, "std_rad": 0.1, "max_rad": 0.3},
        "avg_iterations": 12.8, "std_iterations": 4.874423}}
    q = paper.printed_metrics(exp)
    assert q["Avg Pos Error"][0] == 1.84812 and q["Avg Tip Rot Error"][2:] == [4.0, 5.0]


# --- end to end ------------------------------------------------------------------------------------

@pytest.fixture(scope="module")
def has_estimate():
    if not (bin_dir() / "crest_estimate").is_file():
        pytest.skip("crest_estimate not built; set CREST_BIN_DIR")
    return bin_dir()


def _angle(Ra, Rb):
    """Norm of Rot3::Logmap(Ra^T Rb), the rotation metric Rot3::between(...).axisAngle().second, restated
    from GTSAM 4.3.0 (gtsam/geometry/SO3.cpp, SO3::Logmap: unnormalized quaternion by Shepperd's
    method, theta = 2 atan2(|v|, w) split into atan halves). The GT matrices are not exactly
    orthonormal (ODE integration), so other angle formulas differ at the 1e-12 rad level; the
    published setup (GTSAM 4.3a0) is not covered by this restatement."""
    R = Ra.T @ Rb
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0.0:
        w = 1.0 + tr
        v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    else:
        if R[2, 2] > R[1, 1] and R[2, 2] > R[0, 0]:
            r = math.sqrt(1.0 + 2.0 * R[2, 2] - tr); ir = 1.0 / r
            v = np.array([(R[0, 2] + R[2, 0]) * ir, (R[1, 2] + R[2, 1]) * ir, r]); w = (R[1, 0] - R[0, 1]) * ir
        elif R[1, 1] > R[0, 0]:
            r = math.sqrt(1.0 + 2.0 * R[1, 1] - tr); ir = 1.0 / r
            v = np.array([(R[0, 1] + R[1, 0]) * ir, r, (R[2, 1] + R[1, 2]) * ir]); w = (R[0, 2] - R[2, 0]) * ir
        else:
            r = math.sqrt(1.0 + 2.0 * R[0, 0] - tr); ir = 1.0 / r
            v = np.array([r, (R[1, 0] + R[0, 1]) * ir, (R[2, 0] + R[0, 2]) * ir]); w = (R[2, 1] - R[1, 2]) * ir
        if w < 0.0:
            w, v = -w, -v
    n = math.sqrt(float(v @ v))
    if n == 0.0:
        return 0.0
    theta = 2.0 * math.atan(n / w) if w > n else math.pi - 2.0 * math.atan(w / n)
    return float(np.linalg.norm((theta / n) * v))


def test_python_metrics_equal_cpp(has_estimate, tmp_path):
    req = estimate.paper_request("sim-S1-M3", tmp_path / "out")
    estimate.run_estimate(req, tmp_path / "req.json", has_estimate)
    m = json.loads((tmp_path / "out" / "metrics.json").read_text())
    est = binary.read("estimate", tmp_path / "out" / "estimates.bin")
    gt = binary.read("gt_batch", datasets.load("C1_helical").file("gt"))
    assert [r.run_id for r in est] == [r.run_id for r in gt]
    pos, rot = [], []
    for e, g, mr in zip(est, gt, m["runs"]):
        d = np.linalg.norm(e.records.data["p"] - g.records.data["p"], axis=1)
        assert abs(d.mean() - mr["avg_pos_err_m"]) <= 1e-12 and abs(d.max() - mr["max_pos_err_m"]) <= 1e-12
        Re = e.records.data["R"].reshape(-1, 3, 3).transpose(0, 2, 1)   # column-major storage
        Rg = g.records.data["R"].reshape(-1, 3, 3).transpose(0, 2, 1)
        a = np.array([_angle(x, y) for x, y in zip(Re, Rg)])
        assert abs(a.mean() - mr["avg_rot_err_rad"]) <= 1e-12
        pos.append(d.mean())
        rot.append(a.mean())
    agg = m["aggregate"]
    assert abs(np.mean(pos) - agg["avg_pos_err_m"]) <= 1e-12 and abs(np.std(pos) - agg["std_pos_err_m"]) <= 1e-12
    assert abs(np.mean(rot) - agg["avg_rot_err_rad"]) <= 1e-12
    st = json.loads((tmp_path / "out" / "states.json").read_text())
    assert all(len(r["q"]) == 23 for r in st["runs"])   # M3: S = 23


def test_s2_warnings_through_crest_estimate(has_estimate, tmp_path):
    out_b = estimate.run_estimate(estimate.paper_request("sim-S2-B", tmp_path / "b"), tmp_path / "b.json", has_estimate)
    warns = [ln for ln in out_b.stdout.splitlines() if ln.strip().startswith("warning:")]
    assert len(warns) == 120
    assert all(("node 3 (s = 0.12 m)" in w) or ("node 8 (s = 0.32 m)" in w) for w in warns)
    out_m = estimate.run_estimate(estimate.paper_request("sim-S2-M2", tmp_path / "m"), tmp_path / "m.json", has_estimate)
    assert "0 warning(s)" in out_m.stdout and "warning:" not in out_m.stdout
