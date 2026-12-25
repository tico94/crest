"""Tests of the command-line interface and the Python layer behind it.

- every CLI command through `crest.cli.main` (and the console script once): doctor, methods, wizard,
  run (one or several methods; the method prompt, the non-interactive error, --methods),
  synthesize, estimate, evaluate, plot, compare, render, gt generate, datasets, paper reproduce;
- the wizard with scripted answers (presets; method sets; custom sensors moved to the disks;
  experimental disks; custom methods);
- run files: schema, resolution order, method sets, mode and run checks; the run folder layout and
  its overwrite rule; the scenario-robot check;
- crest.lie against both GTSAM Logmap restatements; crest.metrics against metrics.json (1e-12) and
  on a tampered file; crest.paper: entries, Tables II and III against the published-setup references,
  the entries beyond the publication, and the run numbering of the published estimate files.
Commands that call the C++ applications are skipped without a build (CREST_BIN_DIR).
"""

import json
import math
import shutil
import struct
import subprocess
import sys

import numpy as np
import pytest
import yaml

from crest import cli, compare, config, datasets, estimate, lie, metrics, paper, runner, synthesis, wizard

from conftest import REPO, bin_dir



@pytest.fixture(scope="module")
def built():
    if not (bin_dir() / "crest_estimate").is_file():
        pytest.skip("C++ applications not built; set CREST_BIN_DIR")
    return bin_dir()


def run_file(tmp_path, name="t", dataset="C1_helical", mode="simulated", scenario="S3_position",
             methods=("M2_fem_linear",), runs=(1, 2, 3), **extra):
    d = {"schema": "crest/run/v1", "name": name, "data": {"mode": mode, "dataset": dataset, "runs": list(runs)},
         "scenario": scenario, "output": {"directory": str(tmp_path / f"out_{name}")}}
    if methods is not None:
        d["methods"] = list(methods)
    d.update(extra)
    p = tmp_path / f"{name}.yaml"
    p.write_text(yaml.safe_dump(d, sort_keys=False))
    return p


# --- crest.lie --------------------------------------------------------------------------------

def _rot(axis, angle):
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    return lie.expmap(a * angle)


@pytest.mark.parametrize("angle", [0.0, 1e-9, 1e-4, 0.3, 2.0, math.pi - 1e-3, math.pi - 1e-7])
def test_logmap_variants_agree_on_rotations(angle):
    rng = np.random.default_rng(3)
    for _ in range(5):
        R = _rot(rng.normal(size=3), angle)
        for v in ("4.3.0", "d48b1fc"):
            w = lie.logmap(R, v)
            # d48b1fc uses a first-order formula when trace(R) + 1 < 1e-3 (theta within about 0.03 of pi)
            tol = 1e-6 if (v == "d48b1fc" and angle > 3.1) else 1e-9 * max(1.0, angle)
            assert abs(np.linalg.norm(w) - angle) <= tol
            if 1e-6 < angle < 3.0:
                assert np.allclose(lie.expmap(w), R, atol=1e-12)


def test_logmap_variant_names():
    assert lie.variant_of_gtsam("4.3.0") == "4.3.0" and lie.variant_of_gtsam("4.3a0") == "d48b1fc"
    with pytest.raises(ValueError):
        lie.variant_of_gtsam("4.2")


def test_tip_direction_and_colmajor():
    R = _rot([1, 0, 0], 0.25)
    assert abs(lie.tip_direction_error(R, R[:, 2]) - 0.0) < 1e-15
    assert abs(lie.tip_direction_error(np.eye(3), R[:, 2]) - 0.25) < 1e-14
    cm = R.T.reshape(9)       # column-major storage of R
    assert np.array_equal(lie.from_colmajor(cm), R)


# --- run files, method sets, resolution -----------------------------------------------------------

def test_run_schema_rejections(tmp_path):
    base = {"schema": "crest/run/v1", "name": "x", "data": {"mode": "simulated", "dataset": "C1_helical"},
            "scenario": "S3_position", "output": {"directory": "o"}}
    config.RunConfig.model_validate(base)
    for bad in ({"scenario": None}, {"name": False}, {"name": "a/b"}, {"extra": 1}, {"methods": []},
                {"method": "M2_fem_linear"},
                {"data": {"mode": "simulated", "dataset": "C1_helical", "runs": []}},
                {"data": {"mode": "simulated", "dataset": "C1_helical", "runs": [1, 1]}},
                {"data": {"mode": "sim", "dataset": "C1_helical"}}, {"schema": "crest/run/v2"}):
        with pytest.raises(Exception):
            config.RunConfig.model_validate({**base, **bad})


def test_method_sets_and_presets():
    presets = estimate.method_presets()
    assert set(presets) == {"B_baseline", "M1_monomial", "M2_fem_linear", "M3_bspline", "R_legendre",
                            "R_fem_quadratic", "R_fem_cubic"}
    for p in presets.values():
        m = estimate.load_method(p)
        assert m.label and m.description and m.display == m.label
    for k, v in estimate.METHOD_SETS.items():
        assert set(v) <= set(presets) and k in estimate.METHOD_SET_HELP
    res = lambda r: presets[r]  # noqa: E731
    got = estimate.resolve_methods(["proposed-vs-baseline", "M2_fem_linear", "paper"], res)
    assert [m.name for m, _ in got] == ["M2_fem_linear", "B_baseline", "M1_monomial", "M3_bspline"]
    assert len(estimate.resolve_methods(["all"], res)) == 7 and len(estimate.resolve_methods(["all-bases"], res)) == 6
    with pytest.raises(ValueError):
        estimate.resolve_methods([], res)


def test_resolution_order(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    rr = config.load_and_resolve(run_file(tmp_path))
    assert rr.scenario_path == REPO / "configs" / "scenarios" / "S3_position.yaml"
    assert [p for _, p in rr.methods] == [REPO / "configs" / "methods" / "M2_fem_linear.yaml"]
    assert rr.dataset.name == "C1_helical" and rr.runs == [1, 2, 3]
    assert rr.output_dir == tmp_path / "out_t"
    assert rr.shared_measurements == tmp_path / "out_t" / "measurements.json"
    assert rr.method_dir(rr.methods[0][0]) == tmp_path / "out_t" / "M2_fem_linear"
    rr = config.load_and_resolve(run_file(tmp_path, "r", dataset="data/sim/C2_straight",
                                          scenario="configs/scenarios/S1_pose.yaml",
                                          methods=["configs/methods/B_baseline.yaml", "paper"]))
    assert rr.dataset.name == "C2_straight"
    assert [m.name for m, _ in rr.methods] == ["B_baseline", "M1_monomial", "M2_fem_linear", "M3_bspline"]
    shutil.copy(REPO / "configs" / "scenarios" / "S1_pose.yaml", tmp_path / "S3_position")
    rr = config.load_and_resolve(run_file(tmp_path, "n", scenario="S3_position"))
    assert rr.scenario.name == "S1_pose"
    rr = config.load_and_resolve(run_file(tmp_path, "o", methods=None), methods_override=["baseline"])
    assert [m.name for m, _ in rr.methods] == ["B_baseline"]
    assert config.load_and_resolve(run_file(tmp_path, "p", methods=None)).methods == []


def test_shipped_run_files_resolve():
    got = {p.stem: config.load_and_resolve(p) for p in sorted((REPO / "configs" / "runs").glob("*.yaml"))}
    assert set(got) == {"E1", "E1_parallel", "E2", "S1_all_bases", "S3", "S3_ask_method"}
    assert [m.name for m, _ in got["S3"].methods] == ["M2_fem_linear", "B_baseline"]
    assert len(got["S1_all_bases"].methods) == 6 and got["S3_ask_method"].methods == []
    assert got["E1_parallel"].runs == [16, 17, 18, 19, 20] and got["E2"].runs is None     # None: all runs
    assert got["E1"].scenario.name == "E1" and got["E1"].runs is None


def test_resolution_errors(tmp_path):
    dup = tmp_path / "dup.yaml"
    dup.write_text((REPO / "configs" / "methods" / "M1_monomial.yaml").read_text().replace(
        "name: M1_monomial", "name: M2_fem_linear"))
    for kw, msg in (({"dataset": "nope"}, "neither a folder nor a registered dataset"),
                    ({"mode": "experimental", "dataset": "C1_helical"}, "dataset C1_helical is simulated"),
                    ({"scenario": "E1"}, "applies to experimental data"),
                    ({"runs": [1, 99]}, "runs [99] are not in dataset"),
                    ({"methods": ["M9"]}, "not found"),
                    ({"methods": ["M2_fem_linear", str(dup)]}, "two methods are named")):
        with pytest.raises(config.ResolveError, match=msg.replace("[", r"\[").replace("]", r"\]")):
            config.load_and_resolve(run_file(tmp_path, **kw))


def test_check_sensors_and_snap():
    ds = datasets.load("C2_straight")
    s3 = synthesis.load_scenario(REPO / "configs" / "scenarios" / "S3_position.yaml")
    assert config.check_sensors(s3, ds, 11) == {"errors": [], "warnings": []}
    off = s3.model_copy(update={"sensors": [synthesis.Sensor(type="position", s=[0.1234, 1.0])]})
    chk = config.check_sensors(off, ds, 11)
    assert len(chk["errors"]) == 1 and "0.471 mm from the nearest GT sample" in chk["errors"][0]
    snapped = config.snap_to_disks(off, ds)
    assert snapped.sensors[0].s == [2 / 15, 1.0] and snapped.name == "S3_position_disks"
    chk = config.check_sensors(snapped, ds, 11)
    assert not chk["errors"] and len(chk["warnings"]) == 1 and "near node 1" in chk["warnings"][0]
    assert not config.check_sensors(snapped, ds, 16)["warnings"]          # one node per disk
    out = s3.model_copy(update={"sensors": [synthesis.Sensor(type="strain", s=[1.2])]})
    assert "outside [0, L]" in config.check_sensors(out, ds, 11)["errors"][0]
    e1 = synthesis.load_scenario(REPO / "configs" / "scenarios" / "E1.yaml")
    exp = datasets.load("uiuc_tdcr")
    assert config.check_sensors(e1, exp, 11) == {"errors": [], "warnings": []}
    assert "active disks [2, 4, 6, 8] are not on the 4 estimation nodes" in config.check_sensors(e1, exp, 4)["warnings"][0]
    bad = e1.model_copy(update={"active_disks": [2, 11]})
    assert "do not exist" in config.check_sensors(bad, exp, 11)["errors"][0]


# --- paper ---------------------------------------------------------------------------------------

def test_paper_entries_and_tables():
    ids = [e["id"] for e in paper.entries()]
    assert len(ids) == 61 and len(set(ids)) == 61
    assert ids[:7] == ["sim-S1-B", "sim-S1-M1", "sim-S1-M2", "sim-S1-M3", "sim-S1-Legendre", "sim-S1-FEMQuadratic",
                       "sim-S1-FEMCubic"]
    assert len(paper.entries("sim")) == 21 and len(paper.entries("sensitivity")) == 24 and len(paper.entries("exp")) == 16
    x = [e["id"] for e in paper.entries("exp", extra=True)][16:]
    assert x == ["exp-E1-parallel-B", "exp-E1-parallel-M2", "exp-E2-parallel-B", "exp-E2-parallel-M2"]
    assert all(estimate.paper_measurement_set(i).parent.name == "extra" for i in x)
    ms = json.loads(estimate.paper_measurement_set("exp-E1-parallel-B").read_text())
    assert [r["run_id"] for r in ms["runs"]] == [16, 17, 18, 19, 20]
    assert paper.paper_row({"group": "exp", "scenario": "E2", "tag": "567", "method": "M2"}) == paper.TABLE_III[("M", "E2", "M2")]
    assert paper.paper_row({"group": "exp", "scenario": "E2", "tag": "all", "method": "M2"}) is None
    assert paper.paper_row({"group": "exp", "scenario": "E2", "tag": "parallel", "method": "M2"}) is None
    # The published-setup references reproduce every accuracy and iteration cell of Tables II and III.
    pub = json.loads((REPO / "references" / "published-macos-arm64.json").read_text())
    by_id = {x["id"]: x for x in pub["entries"]}
    n = 0
    for e in paper.entries():
        row = paper.paper_row(e)
        if row is None:
            continue
        vals = paper.table_values(e["group"], by_id[e["id"]]["printed"], [0.0, 0.0])
        keep = [i for i in range(len(row)) if not (e["group"] == "sim" and i in paper.TIMING_COLS_II)]
        assert [vals[i] for i in keep] == [row[i] for i in keep], e["id"]
        n += 1
    assert n == 24
    assert paper.table_values("exp", {"Avg Pos Error": [1.0, 0.5], "Max Pos Error": [3.0]}) == ("1.00", "0.50", "3.00", "n/a", "n/a", "n/a")


def test_reference_selection():
    mac = {"setup": "default", "machine": {"os": "Darwin 24.6.0", "arch": "arm64"}}
    lin = {"setup": "default", "machine": {"os": "Linux 6.1", "arch": "x86_64"}}
    pub = {"setup": "published", "machine": {"os": "Darwin 24.6.0", "arch": "arm64"}}
    assert paper.reference_paths(mac)["build"].name == "default-macos-arm64.json"
    assert paper.reference_paths(lin)["build"].name == "default-linux-x86_64.json"
    assert paper.reference_paths(lin)["other"].name == "published-macos-arm64.json"
    assert paper.reference_paths(pub)["build"].name == "published-macos-arm64.json"
    assert paper.reference_paths(lin)["build_extra"].name == "default-extra-linux-x86_64.json"
    assert paper.reference_paths(pub)["build_extra"].name == "published-extra-macos-arm64.json"


# --- end to end ----------------------------------------------------------------------------------

def test_doctor(built, capsys):
    assert cli.main(["doctor", "--bin-dir", str(built)]) == 0
    out = capsys.readouterr().out
    assert "crest_info: setup default, GTSAM 4.3.0" in out and "dataset C1_helical: verified" in out
    assert cli.main(["doctor", "--bin-dir", "/nonexistent", "--no-data"]) == 1
    out = capsys.readouterr().out
    assert "[FAIL] C++ applications" in out and "hint: build them" in out


def test_methods_and_datasets_commands(capsys):
    assert cli.main(["methods", "list"]) == 0
    out = capsys.readouterr().out
    assert "M2 (linear FEM)" in out and "proposed-vs-baseline" in out and "all-bases" in out
    assert cli.main(["methods", "info", "M3_bspline"]) == 0 and "basis_parameters" in capsys.readouterr().out
    assert cli.main(["methods", "info", "paper"]) == 0 and "M1_monomial, M2_fem_linear, M3_bspline, B_baseline" in capsys.readouterr().out
    assert cli.main(["methods", "info", "nope"]) == 2
    assert cli.main(["datasets", "list"]) == 0
    out = capsys.readouterr().out
    assert all(n in out for n in ("C1_helical", "C2_straight", "C3_two_helices", "uiuc_tdcr"))
    assert cli.main(["datasets", "info", "uiuc_tdcr", "--verify"]) == 0
    out = capsys.readouterr().out
    assert "kind: experimental" in out and "notice:" not in out and "verify: ok" in out
    assert cli.main(["datasets", "info", "nope"]) == 2


def test_run_one_method_layout_and_stages(built, tmp_path, monkeypatch, capsys):
    monkeypatch.chdir(tmp_path)
    rf = run_file(tmp_path, "s3")
    assert cli.main(["run", str(rf)]) == 0
    out = tmp_path / "out_s3"
    assert sorted(p.name for p in out.iterdir()) == ["M2_fem_linear", "figures", "measurements.json", "pipeline.json",
                                                     "run.yaml", "summary.md", "summary.tex", "synthesis.request.json"]
    for f in ("estimates.bin", "metrics.json", "states.json", "measurements.json", "run.resolved.json",
              "evaluation.json", "request.json"):
        assert (out / "M2_fem_linear" / f).is_file(), f
    assert (out / "measurements.json").read_bytes() == (out / "M2_fem_linear" / "measurements.json").read_bytes()
    ev = json.loads((out / "M2_fem_linear" / "evaluation.json").read_text())
    assert ev["ok"] is True and ev["compared_fields"] > 20
    pj = json.loads((out / "pipeline.json").read_text())
    assert pj["schema"] == "crest/pipeline/v1" and pj["ok"] and [m["label"] for m in pj["resolved"]["methods"]] == ["M2 (linear FEM)"]
    req = json.loads((out / "synthesis.request.json").read_text())
    assert req["data"]["runs"] == [1, 2, 3] and req["nodes"] == 11 and req["rng"]["mode"] == "paper"
    assert "| M2 (linear FEM) | " in (out / "summary.md").read_text()
    figs = sorted(p.name for p in (out / "figures").glob("*.png"))
    assert figs == ["F1_gt_overview.png", "F2_error_shapes_M2_fem_linear.png", "F3_mean_errors.png",
                    "F4_strain_M2_fem_linear_run1.png"]        # one method: no F6 comparison
    # an existing output needs overwrite; a foreign folder is never replaced
    assert cli.main(["run", str(rf)]) == 1 and "exists" in capsys.readouterr().err
    (tmp_path / "foreign").mkdir(); (tmp_path / "foreign" / "keep.txt").write_text("x")
    rfx = run_file(tmp_path, "fx", output={"directory": str(tmp_path / "foreign"), "overwrite": True})
    assert cli.main(["run", str(rfx)]) == 1 and "not a crest run output" in capsys.readouterr().err
    assert (tmp_path / "foreign" / "keep.txt").is_file()
    rfo = run_file(tmp_path, "s3", output={"directory": str(out), "overwrite": True})
    assert cli.main(["run", str(rfo)]) == 0
    # stages: synthesize writes the shared set, estimate reads it
    rf2 = run_file(tmp_path, "st", methods=["B_baseline"])
    assert cli.main(["estimate", str(rf2)]) == 1
    assert "run `crest synthesize" in capsys.readouterr().err
    assert cli.main(["synthesize", str(rf2)]) == 0
    assert (tmp_path / "out_st" / "measurements.json").is_file()
    assert cli.main(["estimate", str(rf2)]) == 0
    assert json.loads((tmp_path / "out_st" / "B_baseline" / "metrics.json").read_text())["method"] == "baseline"
    assert cli.main(["estimate", str(rf2)]) == 1 and "B_baseline" in capsys.readouterr().err   # needs overwrite
    # a further method joins the run folder: tables and figures cover both
    assert cli.main(["estimate", str(rf2), "--methods", "proposed"]) == 0
    st = tmp_path / "out_st"
    assert [m["name"] for m in json.loads((st / "pipeline.json").read_text())["resolved"]["methods"]] == \
        ["B_baseline", "M2_fem_linear"]
    assert [p.name for p in runner.method_dirs(st)] == ["B_baseline", "M2_fem_linear"]
    assert "| B (baseline) |" in (st / "summary.md").read_text() and "| M2 (linear FEM) |" in (st / "summary.md").read_text()
    assert (st / "figures" / "F6_comparison_position.png").is_file()
    # ... but not on another measurement set
    other = tmp_path / "other.json"
    ms = json.loads((st / "measurements.json").read_text())
    ms["runs"] = ms["runs"][:2]
    other.write_text(json.dumps(ms))
    capsys.readouterr()
    assert cli.main(["estimate", str(rf2), "--methods", "M3_bspline", "--measurements", str(other)]) == 1
    assert "on another measurement set" in capsys.readouterr().err
    # an existing measurement set skips synthesis and gives the same estimates
    rf3 = run_file(tmp_path, "ms", methods=["B_baseline"], measurements=str(tmp_path / "out_st" / "measurements.json"))
    assert cli.main(["run", str(rf3)]) == 0
    assert (tmp_path / "out_ms" / "B_baseline" / "estimates.bin").read_bytes() == \
        (tmp_path / "out_st" / "B_baseline" / "estimates.bin").read_bytes()
    assert not (tmp_path / "out_ms" / "synthesis.request.json").exists()
    # evaluate: run folder, method folder, tampered, not a results folder
    assert cli.main(["evaluate", str(out)]) == 0
    md = out / "M2_fem_linear"
    m = json.loads((md / "metrics.json").read_text())
    m["runs"][1]["avg_pos_err_m"] += 1e-9
    (md / "metrics.json").write_text(json.dumps(m))
    assert cli.main(["evaluate", str(md)]) == 1
    assert "mismatch runs[2].avg_pos_err_m" in capsys.readouterr().out
    assert cli.main(["evaluate", str(tmp_path / "foreign")]) == 2


def test_run_several_methods_share_the_measurements(built, tmp_path, monkeypatch, capsys):
    monkeypatch.chdir(tmp_path)
    rf = run_file(tmp_path, "cmp", methods=["proposed-vs-baseline", "M3_bspline"], runs=(1, 2))
    assert cli.main(["run", str(rf)]) == 0
    out = tmp_path / "out_cmp"
    names = ["M2_fem_linear", "B_baseline", "M3_bspline"]
    shared = (out / "measurements.json").read_bytes()
    for n in names:
        assert (out / n / "measurements.json").read_bytes() == shared
    summary = (out / "summary.md").read_text()
    assert [ln.split("|")[1].strip() for ln in summary.splitlines()[2:5]] == ["M2 (linear FEM)", "B (baseline)", "M3 (B-spline)"]
    figs = sorted(p.name for p in (out / "figures").glob("*.png"))
    assert "F6_comparison_position.png" in figs and "F6_comparison_orientation.png" in figs
    assert sum(f.startswith("F2_") for f in figs) == 3 and sum(f.startswith("F4_") for f in figs) == 3
    capsys.readouterr()
    assert cli.main(["compare", str(out), "--table", "latex"]) == 0 and "B (baseline) & " in capsys.readouterr().out
    assert cli.main(["plot", str(out), "--figures", "F3", "--out", str(tmp_path / "f3"), "--formats", "png"]) == 0
    assert [p.name for p in (tmp_path / "f3").iterdir()] == ["F3_mean_errors.png"]


def test_method_prompt(built, tmp_path, monkeypatch, capsys):
    monkeypatch.chdir(tmp_path)
    rf = run_file(tmp_path, "ask", methods=None, runs=(4,))
    assert cli.main(["run", str(rf), "--non-interactive"]) == 2
    assert "names no method; pass --methods" in capsys.readouterr().err
    answers = iter(["maybe", "3"])
    monkeypatch.setattr("builtins.input", lambda prompt="": next(answers))
    assert cli.main(["run", str(rf)]) == 0
    out = capsys.readouterr().out
    assert "Choose what to estimate with" in out and "please answer a number" in out
    assert sorted(p.name for p in (tmp_path / "out_ask").iterdir() if p.is_dir()) == ["B_baseline", "M2_fem_linear", "figures"]
    monkeypatch.setattr("builtins.input", lambda prompt="": "")      # Enter: proposed (M2)
    assert cli.main(["run", str(run_file(tmp_path, "ask2", methods=None, runs=(4,)))]) == 0
    assert (tmp_path / "out_ask2" / "M2_fem_linear").is_dir() and not (tmp_path / "out_ask2" / "B_baseline").exists()
    monkeypatch.setattr("builtins.input", lambda prompt="": "M3_bspline B_baseline")
    assert cli.main(["run", str(run_file(tmp_path, "ask3", methods=None, runs=(4,)))]) == 0
    assert (tmp_path / "out_ask3" / "M3_bspline").is_dir() and (tmp_path / "out_ask3" / "B_baseline").is_dir()

    def eof(prompt=""):
        raise EOFError
    monkeypatch.setattr("builtins.input", eof)
    assert cli.main(["run", str(run_file(tmp_path, "ask4", methods=None, runs=(4,)))]) == 2
    assert "no answer on standard input" in capsys.readouterr().err
    assert cli.main(["run", str(run_file(tmp_path, "ask5", methods=None, runs=(4,))), "--methods", "baseline",
                     "--non-interactive"]) == 0


def test_scenario_robot_check(built, tmp_path, monkeypatch, capsys):
    monkeypatch.chdir(tmp_path)
    (tmp_path / "off.yaml").write_text(yaml.safe_dump({
        "schema": "crest/scenario/v1", "name": "off_grid", "applies_to": "simulated",
        "sensors": [{"type": "position", "s": [0.1234, 1.0]}], "rng": {"mode": "portable", "seed": 7}}))
    rf = run_file(tmp_path, "g31", dataset="C2_straight", scenario="off.yaml", runs=(1, 2))
    assert cli.main(["run", str(rf)]) == 1
    err = capsys.readouterr().err
    assert "scenario does not fit the dataset" in err and "--snap-to-disks" in err
    assert not (tmp_path / "out_g31" / "M2_fem_linear").exists()
    rf = run_file(tmp_path, "g31", dataset="C2_straight", scenario="off.yaml", runs=(1, 2),
                  output={"directory": str(tmp_path / "out_g31"), "overwrite": True})
    assert cli.main(["run", str(rf), "--snap-to-disks"]) == 0
    ms = json.loads((tmp_path / "out_g31" / "measurements.json").read_text())
    assert ms["scenario"] == "off_grid_disks"
    L = ms["runs"][0]["L"]
    assert [m["s"] for m in ms["runs"][0]["measurements"]] == [2 / 15 * L, 1.0 * L]


def test_experimental_run_with_parallel_group(built, tmp_path, monkeypatch, capsys):
    monkeypatch.chdir(tmp_path)
    rf = run_file(tmp_path, "e2", dataset="uiuc_tdcr", mode="experimental", scenario="E2",
                  methods=["proposed-vs-baseline"], runs=(6, 7, 8, 9, 10, 16, 17, 18, 19, 20))
    assert cli.main(["run", str(rf)]) == 0
    out = tmp_path / "out_e2"
    for n in ("M2_fem_linear", "B_baseline"):
        ev = json.loads((out / n / "evaluation.json").read_text())
        assert ev["ok"] is True and ev["data_mode"] == "experimental"
    figs = sorted(p.name for p in (out / "figures").glob("*.png"))
    assert figs == ["F1_gt_overview.png", "F3_mean_errors.png", "F4_strain_B_baseline_run6.png",
                    "F4_strain_M2_fem_linear_run6.png", "F6_per_run_error.png", "F7_experimental.png"]
    summary = (out / "summary.md").read_text()
    m = json.loads((out / "M2_fem_linear" / "metrics.json").read_text())
    row = "| M2 (linear FEM) | " + " | ".join(paper.table_values("exp", paper.printed_metrics(m))) + " |"
    assert row in summary


def test_plot_and_render_reject_foreign_folders(tmp_path, capsys):
    assert cli.main(["plot", str(tmp_path)]) == 2 and "neither a crest run output" in capsys.readouterr().err
    assert cli.main(["render", str(tmp_path)]) == 2 and "neither a crest run output" in capsys.readouterr().err


def test_gt_generate_wiring(tmp_path, monkeypatch, capsys):
    from crest import gt
    calls = {}

    def fake_generate(robot_yaml, out_dir, work_dir, log_file, matlab=None, overrides=None):
        calls.update(robot=robot_yaml, out=out_dir, overrides=overrides, matlab=matlab)
        return {"ok": False, "returncode": 1}
    monkeypatch.setattr(gt, "generate", fake_generate)
    loads = REPO / "data" / "sim" / "C1_helical" / "loads.csv"
    rc = cli.main(["gt", "generate", str(REPO / "configs" / "robots" / "C2_straight.yaml"), "--loads", str(loads),
                   "--work", str(tmp_path / "w"), "--matlab", "/opt/matlab", "--serial", "--n-runs", "3"])
    assert rc == 1 and "did not produce" in capsys.readouterr().out
    eff = yaml.safe_load((tmp_path / "w" / "C2_straight.yaml").read_text())
    assert eff["gt_generation"]["load_cases"] == str(loads) and calls["robot"] == tmp_path / "w" / "C2_straight.yaml"
    assert calls["overrides"] == "struct('parallel', false, 'n_runs', 3)" and str(calls["matlab"]) == "/opt/matlab"
    monkeypatch.setattr(gt, "generate", lambda *a, **k: {"ok": True})
    monkeypatch.setattr(gt, "certificate_summary", lambda d: {"n_runs": 3, "n_certified": 3})
    rc = cli.main(["gt", "generate", str(REPO / "configs" / "robots" / "C2_straight.yaml"), "--work", str(tmp_path / "w2")])
    assert rc == 0 and "3 of 3 runs certified" in capsys.readouterr().out


def test_paper_reproduce(built, tmp_path, capsys):
    info = json.loads(subprocess.run([str(built / "crest_info"), "--compact"], capture_output=True, text=True).stdout)
    if not paper.reference_paths(info)["build"].is_file():
        pytest.skip("no default-setup reference for this platform")
    out = tmp_path / "pr"
    rc = cli.main(["paper", "reproduce", "--entries", "sim-S1-M2", "exp-E2-567-*", "exp-E1-parallel-M2", "--out", str(out),
                   "--plots"])
    text = capsys.readouterr().out
    rep = json.loads((out / "paper_reproduce.json").read_text())
    assert [r["id"] for r in rep["entries"]] == ["sim-S1-M2", "exp-E2-567-B", "exp-E2-567-M2", "exp-E1-parallel-M2"]
    assert (out / "paper_reproduce.md").is_file() and "## Simulation (paper Table II)" in text
    assert "## Experiments beyond the publication" in text
    for r in rep["entries"][:3]:
        assert r["vs_paper"] is not None and r["vs_other"] is not None
    xr = rep["entries"][3]
    assert xr["extra"] and xr["vs_paper"] is None
    assert {k: sorted(v) for k, v in paper.figure_groups(paper.entries(extra=True), [r["id"] for r in rep["entries"]]).items()} == \
        {"sim-S1": ["sim-S1-M2"], "exp-E2-567": ["exp-E2-567-B", "exp-E2-567-M2"], "exp-E1-parallel": ["exp-E1-parallel-M2"]}
    assert set(rep["figures"]) == {"sim-S1", "exp-E2-567", "exp-E1-parallel"}
    assert sorted(p.name for p in (out / "figures" / "exp-E2-567").glob("*.png")) == [
        "F1_gt_overview.png", "F3_mean_errors.png", "F4_strain_B_baseline_run6.png", "F4_strain_M2_fem_linear_run6.png",
        "F6_per_run_error.png", "F7_experimental.png"]
    assert (out / "figures" / "sim-S1" / "F2_error_shapes_M2_fem_linear.pdf").is_file()
    if rep["estimate_files_compared"]:         # machine of the reference type: exact
        assert rc == 0 and rep["passed"]
        assert all(r["estimate_vs_build"] == "identical" for r in rep["entries"] if r["ok"] is not None)
    assert cli.main(["paper", "reproduce", "--entries", "nothing-*", "--out", str(out)]) == 2
    assert cli.main(["paper", "reproduce", "--entries", "sim-S1-M2", "--plots", "--discard-outputs", "--out", str(out)]) == 2


def test_compare_estimate_run_id_renumbering(built, tmp_path):
    from crest import estimate
    req = estimate.paper_request("exp-E2-567-B", tmp_path / "o")
    estimate.run_estimate(req, tmp_path / "r.json", built)
    f = tmp_path / "o" / "estimates.bin"
    nb, ids = paper.estimate_without_run_ids(f)
    assert ids == [6, 7, 8, 9, 10]
    import hashlib
    ref = {"estimate": {"sha256": "0" * 64, "run_ids": [1, 2, 3, 4, 5],
                        "sha256_without_run_ids": hashlib.sha256(nb).hexdigest()}}
    assert paper.compare_estimate(f, ref, "567") == "identical up to run ids"
    assert paper.compare_estimate(f, ref, "123") == "differs"
    ref["estimate"]["sha256"] = hashlib.sha256(f.read_bytes()).hexdigest()
    assert paper.compare_estimate(f, ref, None) == "identical"


# --- wizard ----------------------------------------------------------------------------------------

def scripted(answers):
    it = iter(answers)

    def ask(prompt):
        try:
            return next(it)
        except StopIteration:
            raise AssertionError(f"unexpected question: {prompt}") from None
    return ask


def test_wizard_defaults_give_s3_m2(built, tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    lines = []
    #        mode, dataset, scenario, methods, nodes, basis, dofs, name, runs, output
    ans = ["", "", "", "", "", "", "", "", "1, 2", ""]
    p = wizard.Wizard(scripted(ans), lines.append).run(tmp_path / "w.run.yaml")
    cfg = config.load_run(p)
    assert (cfg.name, cfg.data.dataset, cfg.scenario, cfg.methods, cfg.data.runs) == (
        "S3_position_M2_fem_linear", "C1_helical", "S3_position", ["M2_fem_linear"], [1, 2])
    assert cfg.output.directory == "results/S3_position_M2_fem_linear"
    assert any("fem_linear: piecewise-linear" in ln for ln in lines)
    assert any("proposed-vs-baseline: one proposed strain basis and the baseline" in ln for ln in lines)
    assert cli.main(["run", str(p), "--non-interactive"]) == 0
    assert (tmp_path / "results" / "S3_position_M2_fem_linear" / "M2_fem_linear" / "evaluation.json").is_file()


def test_wizard_method_sets(tmp_path):
    #        mode, dataset, scenario, methods, name, runs, output
    p = wizard.Wizard(scripted(["", "", "S1_pose", "paper", "", "", ""]), lambda s: None).run(tmp_path / "a.yaml")
    rr = config.load_and_resolve(p)
    assert rr.config.methods == ["paper"] and [m.name for m, _ in rr.methods] == [
        "M1_monomial", "M2_fem_linear", "M3_bspline", "B_baseline"] and rr.config.name == "S1_pose_paper"
    #        ..., methods, nodes, basis, dofs, name, runs, output
    p = wizard.Wizard(scripted(["", "", "", "proposed-vs-baseline", "", "bspline", "", "", "", ""]),
                      lambda s: None).run(tmp_path / "b.yaml")
    rr = config.load_and_resolve(p)
    assert rr.config.methods == ["M3_bspline", "B_baseline"]      # the preset of this basis and DOFs


def test_wizard_custom_sensors_snapped_and_custom_method(tmp_path):
    lines = []
    ans = ["1", "C3_two_helices", "custom", "mine", "position", "0.1234, 0.5", "strain", "0.25", "", "5",
           "baseline", "16",
           "y",                       # move every sensor to the nearest disk (0.1234 L is no GT sample)
           "off", "all", "out/off"]
    p = wizard.Wizard(scripted(ans), lines.append).run(tmp_path / "c.run.yaml")
    cfg = config.load_run(p)
    assert cfg.name == "off"                    # quoted: YAML 1.1 would read `off` as false
    rr = config.resolve(cfg, p)
    assert rr.scenario.name == "mine_disks" and rr.scenario.rng.mode == "portable" and rr.scenario.rng.seed == 5
    assert rr.scenario.sensors[0].s == [2 / 15, 8 / 15] and rr.scenario.sensors[1].s == [4 / 15]
    (m, _), = rr.methods
    assert m.method == "baseline" and m.estimation_nodes == 16 and m.name == "baseline_n16"
    assert (tmp_path / "off.scenario.yaml").is_file() and (tmp_path / "off.baseline_n16.method.yaml").is_file()
    assert any("problem:" in ln and "0.471 mm" in ln for ln in lines)
    assert config.check_sensors(rr.scenario, rr.dataset, 16) == {"errors": [], "warnings": []}


def test_wizard_rejects_and_retries(tmp_path):
    lines = []
    ans = ["experimental", "", "custom", "", "3, 7, 10", "proposed-vs-baseline", "6", "bspline", "3, 3, 3, 0, 0, 0",
           "8, 10, 5, 0, 0, 0", "", "1", ""]
    p = wizard.Wizard(scripted(ans), lines.append).run(tmp_path / "e.run.yaml")
    rr = config.load_and_resolve(p)
    assert rr.dataset.name == "uiuc_tdcr" and rr.scenario.active_disks == [3, 7, 10]
    (mp, _), (mb, _) = rr.methods
    assert mp.proposed.basis == "bspline" and mp.proposed.dofs_per_component == [8, 10, 5, 0, 0, 0]
    assert mp.estimation_nodes == 6 and mb.method == "baseline" and mb.estimation_nodes == 6 and rr.runs == [1]
    assert any("valid: 0 or at least 4" in ln for ln in lines)
    assert any("active disks [3, 7] are not on the 6 estimation nodes" in ln for ln in lines)

    def eof(prompt):
        raise EOFError
    with pytest.raises(wizard.WizardAbort):
        wizard.Wizard(eof, lines.append).run(tmp_path / "x.yaml")


def test_console_script():
    exe = shutil.which("crest")
    if exe is None:
        pytest.skip("crest is not installed (pip install --no-build-isolation --no-deps -e python)")
    out = subprocess.run([exe, "--version"], capture_output=True, text=True)
    assert out.returncode == 0 and out.stdout.strip() == "crest 0.1.0"
    out = subprocess.run([exe, "datasets", "list"], capture_output=True, text=True)
    assert out.returncode == 0 and "C1_helical" in out.stdout


def test_run_post_render(built, tmp_path, monkeypatch, capsys):
    """post.render: the run renders through crest.blender (stubbed here) and records the outcome;
    without Blender the step is skipped with the lookup message and the run still succeeds."""
    from crest import blender
    calls = {}

    def fake_render(dirs, out_dir, **kw):
        calls["dirs"], calls["out"] = [p.name for p in dirs], out_dir
        return {"image": str(out_dir / "x.png"), "result": {"blender_version": "4.2.5 LTS", "warnings": []}}
    monkeypatch.setattr(blender, "render", fake_render)
    rf = run_file(tmp_path, "rr", methods=["proposed-vs-baseline"], runs=(2,), post={"plots": "none", "render": True})
    assert cli.main(["run", str(rf)]) == 0
    out = tmp_path / "out_rr"
    assert calls == {"dirs": ["M2_fem_linear", "B_baseline"], "out": out / "renders"}
    post = json.loads((out / "pipeline.json").read_text())["steps"]["post"]
    assert post["render"] == {"image": str(out / "renders" / "x.png"), "blender": "4.2.5 LTS", "warnings": []}

    def no_blender(dirs, out_dir, **kw):
        raise blender.driver.BlenderNotFound("Blender not found (test)")
    monkeypatch.setattr(blender, "render", no_blender)
    rf = run_file(tmp_path, "rn", methods=["M2_fem_linear"], runs=(2,), post={"plots": "none", "render": True})
    assert cli.main(["run", str(rf)]) == 0
    post = json.loads((tmp_path / "out_rn" / "pipeline.json").read_text())["steps"]["post"]
    assert post["render"] == {"skipped": "Blender not found (test)"}
    assert "render: skipped (Blender not found (test))" in capsys.readouterr().out
