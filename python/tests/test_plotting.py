"""Tests of crest.plotting.

The arrays each figure plots are compared with metrics.json, performance.bin, the measurement set,
the ground truth, and the experimental data; every figure is drawn for one and for several methods,
saved, and checked to be a non-blank image; the figure set of `crest plot` follows the rules of docs/plotting.md
(only the estimated runs; one figure per method or one comparison of all methods). Outputs come from
crest_estimate on the shipped paper measurement sets, including the parallel-routing sets beyond the
publication; skipped without a build.
"""

import json
import math

import numpy as np
import pytest

from crest import cli, datasets, estimate, lie, plotting
from crest.io import binary

from conftest import bin_dir

ENTRIES = ("sim-S1-M2", "sim-S1-B", "sim-S1-M1", "sim-S2-M2", "exp-E1-123-M2", "exp-E1-123-B",
           "exp-E2-all-M2", "exp-E2-all-B", "exp-E2-parallel-M2", "exp-E2-parallel-B")
SIM3 = ("M2_fem_linear", "B_baseline", "M1_monomial")


@pytest.fixture(scope="module")
def res(tmp_path_factory):
    if not (bin_dir() / "crest_estimate").is_file():
        pytest.skip("C++ applications not built; set CREST_BIN_DIR")
    root = tmp_path_factory.mktemp("plotting")
    out = {}
    for e in ENTRIES:
        req = estimate.paper_request(e, root / e)
        estimate.run_estimate(req, root / f"{e}.json", bin_dir())
        out[e] = root / e
    plotting.style()
    return out


def metrics(path):
    return json.loads((path / "metrics.json").read_text())


def test_orientation_formula_matches_trace_of_product():
    R1, R2 = lie.expmap([0.1, -0.2, 0.3]), lie.expmap([0.0, 0.4, 0.1])
    a = plotting.orientation_error_deg(R1.T.reshape(9), R2.T.reshape(9))     # column-major storage
    assert abs(a - math.degrees(lie.rotation_error(R2, R1))) < 1e-9
    assert plotting.orientation_error_deg(np.eye(3).reshape(9), np.eye(3).reshape(9)) == 0.0


def test_display_spline_is_not_a_knot_through_the_disks():
    from scipy.interpolate import CubicSpline
    x = datasets.load("uiuc_tdcr")
    run = binary.read("exp_posdir", x.file("runs"))[0]
    sp = plotting.display_spline(run.positions)
    assert sp.shape == (100, 3)
    assert np.array_equal(sp[0], run.positions[0]) and np.allclose(sp[-1], run.positions[-1], atol=1e-15)
    cs = CubicSpline(np.arange(1, 12.0), run.positions, axis=0, bc_type="not-a-knot")
    d3 = cs.c[0] * 6.0          # third derivative per interval
    assert np.allclose(d3[0], d3[1]) and np.allclose(d3[-1], d3[-2])   # not-a-knot at t = 2 and t = n - 1
    assert np.allclose(cs(np.arange(1, 12.0)), run.positions, atol=1e-15)


def test_labels_colors_and_file_tags(res):
    rs = plotting.load_all([res["sim-S1-B"], res["sim-S1-M2"], res["sim-S1-M1"]])
    assert [r.label for r in rs] == ["B (baseline)", "M2 (linear FEM)", "M1 (monomial)"]
    assert [r.color for r in rs] == [plotting.COLOR_BASELINE, plotting.COLOR_PROPOSED, plotting.PROPOSED_EXTRA_COLORS[0]]
    assert plotting.file_tags(rs) == ["B_baseline", "M2_fem_linear", "M1_monomial"]
    rs = plotting.load_all([res["sim-S1-M1"], res["sim-S1-M2"]])        # M2 keeps the proposed color
    assert [r.color for r in rs] == [plotting.PROPOSED_EXTRA_COLORS[0], plotting.COLOR_PROPOSED]
    assert plotting.load_all([res["sim-S1-M1"]])[0].color == plotting.COLOR_PROPOSED
    two = plotting.load_all([res["sim-S1-M2"], res["sim-S2-M2"]])
    assert plotting.file_tags(two) == ["sim-S1-M2", "sim-S2-M2"]       # same method: folder names


def test_f1_only_the_estimated_runs(res):
    gt = binary.read("gt_batch", datasets.load("C1_helical").file("gt"))
    d = plotting.f1_data([res["sim-S1-M2"]])
    assert d["run_ids"] == [r.run_id for r in gt]
    assert all(np.array_equal(p, r.records.data["p"]) for p, r in zip(d["positions"], gt))
    sub = plotting.load(res["sim-S1-M2"])
    sub.estimates = [e for e in sub.estimates if e.run_id in (4, 9, 17)]
    d = plotting.f1_data([sub])
    assert d["run_ids"] == [4, 9, 17] and len(d["positions"]) == 3
    e = plotting.f1_data([res["exp-E1-123-M2"], res["exp-E1-123-B"]])
    assert [g["tag"] for g in e["groups"]] == ["123"] and e["run_ids"] == [1, 2, 3, 4, 5]
    assert e["groups"][0]["label"].startswith("P")
    e = plotting.f1_data([res["exp-E2-all-M2"]])        # the "all" sets hold the 20 runs
    assert [g["tag"] for g in e["groups"]] == ["123", "567", "91011", "parallel"] and len(e["run_ids"]) == 20
    e = plotting.f1_data([res["exp-E2-parallel-M2"]])
    assert [g["label"] for g in e["groups"]] == ["parallel"] and e["run_ids"] == [16, 17, 18, 19, 20]
    x = {r.run_id: r for r in binary.read("exp_posdir", datasets.load("uiuc_tdcr").file("runs"))}
    assert all(np.array_equal(p, x[i].positions) for p, i in zip(e["groups"][0]["points"], e["run_ids"]))


def test_f2_against_metrics(res):
    m = metrics(res["sim-S1-M2"])
    d = plotting.f2_data(res["sim-S1-M2"])
    P, O = d["position_err_mm"], d["orientation_err_deg"]
    assert P.shape == (361, 60) and d["run_ids"] == [r["run_id"] for r in m["runs"]]
    assert d["label"] == "M2 (linear FEM)"
    for j, r in enumerate(m["runs"]):
        assert abs(P[:, j].mean() / 1000.0 - r["avg_pos_err_m"]) <= 1e-15
        assert abs(P[:, j].max() / 1000.0 - r["max_pos_err_m"]) <= 1e-15
        # acos of the trace (the scripts) versus the Logmap metric (metrics.json): rounding only
        assert abs(math.radians(O[:, j].mean()) - r["avg_rot_err_rad"]) <= 1e-7
    h = d["position_hist"]
    assert h["counts"].sum() == P.size and len(h["counts"]) == 50
    assert h["mean"] == pytest.approx(P.mean(), rel=1e-15) and h["median"] == np.median(P)
    assert h["counts"][-1] == np.sum(np.minimum(P, 10.0) >= h["edges"][-2])
    with pytest.raises(ValueError):
        plotting.f2_data(res["exp-E1-123-M2"])


def test_f3_mean_errors_against_metrics(res):
    d = plotting.f3_data([res["sim-S1-M2"], res["sim-S1-B"], res["sim-S1-M1"]])
    assert d["mode"] == "simulated"
    assert [c["label"] for c in d["curves"]] == ["M2 (linear FEM)", "B (baseline)", "M1 (monomial)"]
    for c, key in zip(d["curves"], ("sim-S1-M2", "sim-S1-B", "sim-S1-M1")):
        a = metrics(res[key])["aggregate"]
        assert c["n_runs"] == 60 and c["position_mm"].shape == d["s"].shape == (361,)
        # equal sample counts: mean over s of the mean over runs = mean of the per-run averages
        assert abs(c["position_mm"].mean() / 1000.0 - a["avg_pos_err_m"]) <= 1e-15
        assert abs(math.radians(c["orientation_deg"].mean()) - a["avg_rot_err_rad"]) <= 1e-7
    one = plotting.f3_data([res["sim-S1-B"]])
    assert len(one["curves"]) == 1 and one["curves"][0]["color"] == plotting.COLOR_BASELINE
    e = plotting.f3_data([res["exp-E2-all-M2"], res["exp-E2-all-B"]])
    assert e["mode"] == "experimental" and "orientation_deg" not in e["curves"][0]
    x = binary.read("exp_posdir", datasets.load("uiuc_tdcr").file("runs"))
    assert all(np.array_equal(r.s, e["s"]) for r in x)               # one disk grid for every run
    for c, key in zip(e["curves"], ("exp-E2-all-M2", "exp-E2-all-B")):
        a = metrics(res[key])["aggregate"]
        assert abs(c["position_mm"].mean() / 1000.0 - a["avg_pos_err_m"]) <= 1e-15
    with pytest.raises(ValueError):
        plotting.f3_data([res["sim-S1-M2"], res["exp-E1-123-M2"]])


def test_f4_arrays(res):
    d = plotting.f4_data(res["sim-S2-M2"], 7)
    est = {r.run_id: r for r in binary.read("estimate", res["sim-S2-M2"] / "estimates.bin")}[7]
    gt = {r.run_id: r for r in binary.read("gt_batch", datasets.load("C1_helical").file("gt"))}[7]
    assert np.array_equal(d["strain_est"], est.records.data["strain"]) and np.array_equal(d["strain_gt"], gt.records.data["strain"])
    e = plotting.f4_data(res["exp-E1-123-M2"])
    assert e["mode"] == "experimental" and e["run_id"] == 1 and "strain_gt" not in e and e["strain_est"].shape == (61, 6)
    with pytest.raises(ValueError):
        plotting.f4_data(res["sim-S2-M2"], 999)


def test_f6_batch_any_number_of_methods(res):
    keys = ("sim-S1-B", "sim-S1-M2", "sim-S1-M1")
    b = plotting.f6_batch_data([res[k] for k in keys], "ang")
    assert b["vmax"] == 70.0 and [s["label"] for s in b["sides"]] == ["B (baseline)", "M2 (linear FEM)", "M1 (monomial)"]
    assert all(s["hist"]["counts"].sum() == 361 * 60 for s in b["sides"])
    lin = plotting.f6_batch_data([res["sim-S1-M2"]], "lin")
    assert np.array_equal(lin["sides"][0]["errors"], plotting.f2_data(res["sim-S1-M2"])["position_err_mm"])
    assert plotting._grid_shape(2) == (1, 2) and plotting._grid_shape(4) == (2, 2) and plotting._grid_shape(7) == (3, 3)
    with pytest.raises(ValueError):
        plotting.f6_batch_data([res["sim-S1-B"]], "x")
    with pytest.raises(ValueError):
        plotting.f6_batch_data([res["exp-E1-123-B"]], "lin")


def test_f6_per_run_against_metrics_and_performance(res):
    d = plotting.f6_per_run_data([res["exp-E2-all-M2"], res["exp-E2-all-B"]])
    assert [p["tag"] for p in d["panels"]] == ["123", "567", "91011", "parallel"]
    assert [p["x_is_displacement"] for p in d["panels"]] == [True, True, True, True]
    assert d["labels"] == ["M2 (linear FEM)", "B (baseline)"]
    for which, key in ((0, "exp-E2-all-M2"), (1, "exp-E2-all-B")):
        m = {r["run_id"]: r for r in metrics(res[key])["runs"]}
        perf = binary.read("performance", res[key] / "performance.bin")
        per_run = {rid: row for rid, row in zip([r["run_id"] for r in metrics(res[key])["runs"]], perf.per_run)}
        for pan in d["panels"]:
            for rid, e in zip(pan["run_ids"], pan["err_pct"][which]):
                assert e == m[rid]["avg_pos_err_pct"] and e == per_run[rid][0]   # PER_RUN_FIELDS order
    assert list(d["panels"][0]["x"]) == [1.0, 1.5, 2.0, 2.5, 3.0] and d["panels"][0]["x_is_displacement"]
    p = plotting.f6_per_run_data([res["exp-E2-parallel-M2"]])
    (pan,) = p["panels"]
    assert pan["tag"] == "parallel" and pan["run_ids"] == [16, 17, 18, 19, 20]
    assert pan["x_is_displacement"] and list(pan["x"]) == [1.0, 1.5, 2.0, 2.5, 3.0]   # stated 2026-11-13
    with pytest.raises(ValueError):
        plotting.f6_per_run_data([res["sim-S1-M2"]])


def test_f6_per_run_without_displacements(res, monkeypatch):
    """A group whose displacements are not recorded is drawn against the run order."""
    real = plotting.datasets.load_groups

    def no_parallel_displacements(path):
        g = real(path)
        for r in g.runs:
            if r.group == "parallel":
                r.tendon_displacement_mm = None
        return g
    monkeypatch.setattr(plotting.datasets, "load_groups", no_parallel_displacements)
    (pan,) = plotting.f6_per_run_data([res["exp-E2-parallel-M2"]])["panels"]
    assert not pan["x_is_displacement"] and list(pan["x"]) == [1.0, 2.0, 3.0, 4.0, 5.0]
    fig, _ = plotting.f6_per_run([res["exp-E2-parallel-M2"]])
    assert fig.axes[0].get_xlabel() == "Run (tendon displacement not recorded)"


def test_f7_against_set_and_metrics(res):
    d = plotting.f7_data([res["exp-E1-123-M2"], res["exp-E1-123-B"]])
    assert [p["label"] for p in d["panels"]] == ["M2 (linear FEM)", "B (baseline)"]
    exp = {r.run_id: r for r in binary.read("exp_posdir", datasets.load("uiuc_tdcr").file("runs"))}
    for pan, key in zip(d["panels"], ("exp-E1-123-M2", "exp-E1-123-B")):
        ms = json.loads((res[key] / "measurements.json").read_text())
        m = {r["run_id"]: r for r in metrics(res[key])["runs"]}
        for r, mr in zip(pan["runs"], ms["runs"]):
            assert r["active"] == mr["active_indices"] == [2, 4, 6, 8, 10]
            assert np.array_equal(r["disks"], exp[r["run_id"]].positions)
            if r["meas_tip_dir"] is None:
                assert m[r["run_id"]]["tip_rot_err_rad"] is None
            else:
                t, dd = r["est_tip_dir"], exp[r["run_id"]].tip_direction
                err = math.atan2(np.linalg.norm(np.cross(t, dd)), float(t @ dd))
                assert abs(err - m[r["run_id"]]["tip_rot_err_rad"]) <= 1e-12
    p = plotting.f7_data([res["exp-E2-parallel-M2"]], run_ids=[17, 19])
    assert [r["run_id"] for r in p["panels"][0]["runs"]] == [17, 19]
    assert all(r["meas_tip_dir"] is None for r in p["panels"][0]["runs"])        # no tip directions recorded
    assert all(r["tip_rot_err_rad"] is None for r in metrics(res["exp-E2-parallel-M2"])["runs"])


def _check_png(path):
    from PIL import Image
    assert path.is_file() and path.stat().st_size > 10_000
    a = np.asarray(Image.open(path).convert("L"), dtype=float)
    assert a.std() > 5.0 and a.shape[0] > 300 and a.shape[1] > 300


@pytest.mark.parametrize("cmap", ["jet", "viridis"])
def test_every_figure_draws(res, tmp_path, cmap):
    _, plt = plotting._mpl()
    sim3 = [res["sim-S1-M2"], res["sim-S1-B"], res["sim-S1-M1"]]
    figs = {
        "F1s": lambda: plotting.f1_gt_overview([res["sim-S1-M2"]]),
        "F1e": lambda: plotting.f1_gt_overview([res["exp-E2-all-M2"]]),
        "F1p": lambda: plotting.f1_gt_overview([res["exp-E2-parallel-B"]]),
        "F2": lambda: plotting.f2_error_shapes(res["sim-S1-M2"], cmap),
        "F3s1": lambda: plotting.f3_mean_errors([res["sim-S1-M2"]]),
        "F3s3": lambda: plotting.f3_mean_errors(sim3),
        "F3e": lambda: plotting.f3_mean_errors([res["exp-E2-all-M2"], res["exp-E2-all-B"]]),
        "F4s": lambda: plotting.f4_strain_run(res["sim-S2-M2"], 1),
        "F4e": lambda: plotting.f4_strain_run(res["exp-E1-123-B"], 3),
        "F6b2": lambda: plotting.f6_batch_comparison(sim3[:2], "lin", cmap),
        "F6b3": lambda: plotting.f6_batch_comparison(sim3, "ang", cmap),
        "F6r": lambda: plotting.f6_per_run([res["exp-E2-all-M2"], res["exp-E2-all-B"]]),
        "F6p": lambda: plotting.f6_per_run([res["exp-E2-parallel-M2"]]),
        "F7": lambda: plotting.f7_experimental([res["exp-E1-123-M2"], res["exp-E1-123-B"]]),
        "F7p": lambda: plotting.f7_experimental([res["exp-E2-parallel-M2"]]),
    }
    for name, fn in figs.items():
        fig, _ = fn()
        paths = plotting.save(fig, tmp_path / name)
        plt.close(fig)
        assert [p.suffix for p in paths] == [".pdf", ".png"] and paths[0].stat().st_size > 5_000
        _check_png(paths[1])


def test_crest_plot_command(res, tmp_path, capsys):
    out = tmp_path / "figs"
    assert cli.main(["plot", str(res["sim-S1-M2"]), str(res["sim-S1-B"]), str(res["sim-S1-M1"]), "--out", str(out),
                     "--formats", "png"]) == 0
    assert sorted(p.name for p in out.iterdir()) == sorted(
        ["F1_gt_overview.png", "F3_mean_errors.png", "F6_comparison_position.png", "F6_comparison_orientation.png"]
        + [f"F2_error_shapes_{n}.png" for n in SIM3] + [f"F4_strain_{n}_run1.png" for n in SIM3])
    one = tmp_path / "one"                       # one method: no comparison figure
    assert cli.main(["plot", str(res["sim-S1-M2"]), "--out", str(one), "--formats", "png"]) == 0
    assert sorted(p.name for p in one.iterdir()) == ["F1_gt_overview.png", "F2_error_shapes_M2_fem_linear.png",
                                                     "F3_mean_errors.png", "F4_strain_M2_fem_linear_run1.png"]
    out2 = tmp_path / "figs2"
    assert cli.main(["plot", str(res["exp-E1-123-M2"]), str(res["exp-E1-123-B"]), "--figures", "F7", "f4",
                     "--run-id", "3", "--out", str(out2), "--formats", "png", "--cmap", "viridis"]) == 0
    assert sorted(p.name for p in out2.iterdir()) == ["F4_strain_B_baseline_run3.png", "F4_strain_M2_fem_linear_run3.png",
                                                      "F7_experimental.png"]
    out3 = tmp_path / "par"
    assert cli.main(["plot", str(res["exp-E2-parallel-B"]), "--out", str(out3), "--formats", "png"]) == 0
    assert sorted(p.name for p in out3.iterdir()) == ["F1_gt_overview.png", "F3_mean_errors.png",
                                                      "F4_strain_B_baseline_run16.png", "F6_per_run_error.png",
                                                      "F7_experimental.png"]
    capsys.readouterr()
    assert cli.main(["plot", str(res["sim-S1-M2"]), "--figures", "F9", "--out", str(out2)]) == 2
    assert "unknown figure ids" in capsys.readouterr().err
    assert cli.main(["plot", str(res["sim-S1-M2"]), "--figures", "F5", "--out", str(out2)]) == 2
    assert cli.main(["plot", str(res["sim-S1-M2"]), str(res["exp-E1-123-M2"]), "--out", str(out2)]) == 2
    capsys.readouterr()
    assert cli.main(["plot", str(res["exp-E1-123-M2"]), str(res["exp-E2-parallel-M2"]), "--out", str(out2)]) == 2
    assert "estimate different runs" in capsys.readouterr().err
    assert cli.main(["plot", str(res["sim-S1-M2"]), "--figures", "F4", "--run-id", "999", "--out", str(out2)]) == 2
