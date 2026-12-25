"""Tests of crest.robot and crest.gt.

MATLAB is not needed; the MATLAB generator itself is tested separately with MATLAB.
Here: the theta0 evaluator, the robot schema and presets, the routing geometry and its
coincidences, the JSON for MATLAB, the load-case table with the new columns, dataset
packaging and comparison on files built from C1, and the MATLAB watchdog with a fake executable.
"""

import json
import math
import os
import shutil
import stat
import struct
from pathlib import Path

import pytest
import yaml

from crest import datasets, gt, robot
from crest.io import tables

from conftest import DATA, REPO

ROBOTS = REPO / "configs" / "robots"


# --- theta0 expressions ---------------------------------------------------------------------------

def bits(x):
    return struct.pack("<d", x)


def test_eval_angle_values():
    assert bits(robot.eval_angle("0")) == bits(0.0)
    assert bits(robot.eval_angle("2*pi/3")) == bits(2 * math.pi / 3)      # the C1 expression `2 * pi / 3`
    assert bits(robot.eval_angle("4*pi/3")) == bits(4 * math.pi / 3)
    assert bits(robot.eval_angle("-pi/2")) == bits(-math.pi / 2)
    assert bits(robot.eval_angle("(1+2)*pi/4")) == bits((1 + 2) * math.pi / 4)
    assert bits(robot.eval_angle(" .5 * pi ")) == bits(.5 * math.pi)
    assert bits(robot.eval_angle("1-2-3")) == bits((1 - 2) - 3)
    assert bits(robot.eval_angle("--1")) == bits(1.0)


@pytest.mark.parametrize("bad", ["2**pi", "sin(1)", "", "1/", "e", "pi pi", "(1+2", "1e3", "2pi", "1+", "pi)"])
def test_eval_angle_rejections(bad):
    with pytest.raises(robot.AngleError):
        robot.eval_angle(bad)


# --- schema and presets ---------------------------------------------------------------------------

def test_presets_parse_and_c1_matches_the_dataset():
    cfgs = {n: robot.load_robot(ROBOTS / f"{n}.yaml") for n in ("C1_helical", "C2_straight", "C3_two_helices")}
    ds = robot.load_robot(DATA / "sim" / "C1_helical" / "robot.yaml")
    a, b = cfgs["C1_helical"].model_dump(), ds.model_dump()
    a["gt_generation"]["load_cases"] = b["gt_generation"]["load_cases"] = None
    assert a == b
    for n in ("C2_straight", "C3_two_helices"):
        c = cfgs[n]
        assert c.backbone == ds.backbone and c.disks == ds.disks and c.solver == ds.solver
        assert c.gt_generation.load_case_label == "C1_case"
        assert robot.resolve_load_cases(c, ROBOTS / f"{n}.yaml") == (DATA / "sim" / "C1_helical" / "loads.csv").resolve()
    assert [t.turns for t in cfgs["C2_straight"].tendons] == [0, 0, 0]
    assert [t.turns for t in cfgs["C3_two_helices"].tendons] == [1, 2, 0]
    assert cfgs["C2_straight"].gt_generation.replacement_seed == 2
    assert cfgs["C3_two_helices"].gt_generation.replacement_seed == 3
    assert robot.resolve_load_cases(ds, DATA / "sim" / "C1_helical" / "robot.yaml") == \
        (DATA / "sim" / "C1_helical" / "loads.csv").resolve()


def base_robot():
    return yaml.safe_load((ROBOTS / "C2_straight.yaml").read_text())


@pytest.mark.parametrize("edit", [
    lambda r: r["backbone"]["cross_section"].update(inner_radius=2e-3),
    lambda r: r["backbone"]["material"].pop("youngs_modulus"),
    lambda r: r["tendons"][0].update(theta0="2**pi"),
    lambda r: r["tendons"].clear(),
    lambda r: r["solver"].update(points_per_subsegment=30),
    lambda r: r["solver"]["fsolve"].update(function_tolerance=1e-6),
    lambda r: r["gt_generation"]["tip_force"].update(min=2.0),
    lambda r: r["disks"].update(count=0),
    lambda r: r.update(extra=1),
    lambda r: r.update(schema="crest/robot/v2"),
    lambda r: r.update(name="bad name"),
])
def test_robot_rejections(edit):
    r = base_robot()
    edit(r)
    with pytest.raises(Exception):
        robot.RobotConfig.model_validate(r)


def test_custom_cross_section():
    r = base_robot()
    r["backbone"]["cross_section"] = {"type": "custom", "stiffness": {"EI_x": 0.04, "EI_y": 0.05, "GJ": 0.03,
                                                                     "GA_x": 6e4, "GA_y": 6e4, "EA": 1.7e5}}
    r["backbone"]["material"] = {"density": 6450}
    c = robot.RobotConfig.model_validate(r)
    j = robot.to_matlab_json(c, ROBOTS / "C2_straight.yaml")
    assert j["cross_section"] == {"type": "custom", "EI_x": "0.04", "EI_y": "0.05", "GJ": "0.03",
                                  "GA_x": "60000.0", "GA_y": "60000.0", "EA": "170000.0"}


def test_matlab_json_round_trips_every_number():
    c = robot.load_robot(ROBOTS / "C1_helical.yaml")
    j = robot.to_matlab_json(c, ROBOTS / "C1_helical.yaml")
    assert j["schema"] == robot.MATLAB_SCHEMA and j["n_disks"] == 15
    assert float(j["length"]) == c.backbone.length and float(j["material"]["youngs_modulus"]) == 54.0e9
    assert float(j["cross_section"]["outer_radius"]) == 1.0e-3 and float(j["tendons"][0]["radius"]) == 10.0e-3
    assert [t["theta0"] for t in j["tendons"]] == ["0", "2*pi/3", "4*pi/3"]
    g = j["gt_generation"]
    assert Path(g["loads_file"]).name == "loads.csv" and g["case_label"] == "input" and g["seed"] is None
    assert Path(g["loads_file"]).is_absolute() and g["loads_label"] == "data/sim/C1_helical/loads.csv"
    assert g["prefer"] == "direct" and g["max_attempts"] == 5 and [float(x) for x in g["tension"]] == [0.0, 20.0]
    sm = robot.load_robot(REPO / "matlab" / "tests" / "robots" / "test_small.yaml")
    gs = robot.to_matlab_json(sm, REPO / "matlab" / "tests" / "robots" / "test_small.yaml")["gt_generation"]
    assert gs["loads_file"] == "" and gs["loads_label"] == "" and gs["case_label"] == "sampled" and gs["seed"] == 7


# --- routing geometry -----------------------------------------------------------------------------

def test_hole_angles_restate_the_c1_parameters():
    c = robot.load_robot(ROBOTS / "C1_helical.yaml")
    a = robot.hole_angles(c)
    n = 15
    for k in range(1, n + 1):
        prog = k / n
        assert bits(a[0, k]) == bits(0 + prog * (2 * math.pi))      # theta1 = 0 + prog * (2 * pi)
        assert bits(a[1, k]) == bits(2 * math.pi / 3)
        assert bits(a[2, k]) == bits(4 * math.pi / 3)
    assert list(a[:, 0]) == [0.0, 2 * math.pi / 3, 4 * math.pi / 3]


def test_coincidences():
    co = {n: robot.coincidences(robot.load_robot(ROBOTS / f"{n}.yaml")) for n in ("C1_helical", "C2_straight", "C3_two_helices")}
    assert [(c["kind"], c["disk"], c["tendons"]) for c in co["C1_helical"]] == [("disk", 5, [1, 2]), ("disk", 10, [1, 3])]
    assert co["C2_straight"] == []
    c3 = co["C3_two_helices"]
    assert [(c["kind"], c.get("disk"), c["tendons"]) for c in c3] == [("disk", 10, [1, 2, 3]), ("between", None, [2, 3])]
    assert abs(c3[1]["s_m"] - 0.4 / 6) < 1e-15 and c3[1]["between_disks"] == [2, 3]    # s = L/6


def test_plot_routing(tmp_path):
    p = robot.plot_routing(robot.load_robot(ROBOTS / "C3_two_helices.yaml"), tmp_path / "r.png")
    assert p.stat().st_size > 10000 and p.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"


# --- load-case table ------------------------------------------------------------------------------

def test_load_cases_with_moment_and_sources(tmp_path):
    cases = [tables.LoadCase(1, [1.0, 2.0], [0.1, 0.2, 0.3], "sampled", [0.0, 0.01, -0.02]),
             tables.LoadCase(2, [3.0, 4.0], [0.0, 0.0, 0.0], "replacement", [0.0, 0.0, 0.0])]
    tables.write_load_cases(tmp_path / "l.csv", cases)
    assert (tmp_path / "l.csv").read_text().splitlines()[0] == \
        "run_id,F1_N,F2_N,Ftex_x_N,Ftex_y_N,Ftex_z_N,Mtex_x_Nm,Mtex_y_Nm,Mtex_z_Nm,source"
    assert tables.read_load_cases(tmp_path / "l.csv") == cases
    (tmp_path / "b.csv").write_text("run_id,F1_N,Ftex_x_N,Ftex_y_N,Ftex_z_N,source\n1,0,0,0,0,other\n")
    with pytest.raises(tables.TableError, match="source"):
        tables.read_load_cases(tmp_path / "b.csv")


# --- packaging and comparison ---------------------------------------------------------------------

def fake_generation(tmp_path, label="input", n=None):
    """A crest_generate_gt output folder built from the shipped C1 files (its first n runs)."""
    from crest.io import binary
    g = tmp_path / "gen"
    g.mkdir()
    c1 = DATA / "sim" / "C1_helical"
    if n is None:
        for f in ("gt.bin", "certificate.csv"):
            shutil.copy2(c1 / f, g / f)
    else:
        binary.write_gt_batch(g / "gt.bin", binary.read_gt_batch(c1 / "gt.bin")[:n])
        lines = (c1 / "certificate.csv").read_bytes().splitlines(keepends=True)
        (g / "certificate.csv").write_bytes(b"".join(lines[:n + 1]))
    lc = tables.read_load_cases(c1 / "loads.csv")[:n]
    tables.write_load_cases(g / "loads.csv", [tables.LoadCase(x.run_id, x.tendon_tensions, x.tip_force, label) for x in lc])
    (g / "robot.json").write_text("{}")
    (g / "generation.json").write_text(json.dumps({
        "schema": "crest/gt-generation/v1", "robot": "C1_helical", "matlab_version": "test", "computer": "test",
        "finished": "2026-10-28T10:00:00", "elapsed_s": 1.0, "n_runs": 60, "replacements": [],
        "n_direct": 57, "n_continuation": 3, "bistable_runs": [39, 60], "max_abs_res": 9.68e-7}))
    return g


def test_package_c1_files(tmp_path):
    g = fake_generation(tmp_path)
    d = gt.package(g, ROBOTS / "C1_helical.yaml", tmp_path / "ds")
    m = datasets.load_manifest(d / "manifest.yaml")
    assert m.name == "C1_helical" and m.content.n_runs == 60 and m.content.samples_per_run == 361
    assert set(m.files) == {"gt", "loads", "certificate", "robot", "generation", "routing_plot"}
    assert datasets.verify(datasets.Dataset("C1_helical", d, m)) == []
    readme = (d / "README.md").read_text()
    assert "disk 5" in readme and "disk 10" in readme and "60 of 60 runs certified" in readme
    assert "bistable runs: 39, 60" in readme and "No load case was replaced" in readme
    with pytest.raises(FileExistsError):
        gt.package(g, ROBOTS / "C1_helical.yaml", tmp_path / "ds")


def test_compare_datasets(tmp_path):
    g = fake_generation(tmp_path)
    r = gt.compare_datasets(g, DATA / "sim" / "C1_helical")
    assert r["gt_identical"] and r["certificate_equal"] and r["loads_equal"] and r["certificate_bytes_identical"]
    b = bytearray((g / "gt.bin").read_bytes())
    off = 4 + 8 + 152 * 100 + 8      # run 1, sample 100, p[0]
    x = struct.unpack_from("<d", b, off)[0]
    struct.pack_into("<d", b, off, x + 1e-9)
    (g / "gt.bin").write_bytes(bytes(b))
    r = gt.compare_datasets(g, DATA / "sim" / "C1_helical")
    assert not r["gt_identical"] and r["runs_differing"] == [1] and abs(r["max_pos_diff_m"] - 1e-9) < 1e-12


def test_compare_first_runs_and_package_subset(tmp_path):
    """Generation of the first 25 load cases (n_runs < rows of load_cases): compared with runs 1 to
    25 of the dataset; the README names the subset."""
    g = fake_generation(tmp_path, n=25)
    r = gt.compare_datasets(g, DATA / "sim" / "C1_helical")
    assert r["subset"]["runs_compared"] == 25 and r["subset"]["runs_in_dataset"] == 60
    assert r["gt_identical"] and r["certificate_equal"] and r["loads_equal"] and r["certificate_bytes_identical"]
    b = bytearray((g / "gt.bin").read_bytes())
    struct.pack_into("<d", b, 4 + 8 + 152 * 5 + 8, 1.0)
    (g / "gt.bin").write_bytes(bytes(b))
    r = gt.compare_datasets(g, DATA / "sim" / "C1_helical")
    assert not r["gt_identical"] and r["runs_differing"] == [1]
    cfg = yaml.safe_load((ROBOTS / "C1_helical.yaml").read_text())
    cfg["gt_generation"]["n_runs"] = 25
    rf = tmp_path / "C1_25.yaml"
    rf.write_text(yaml.safe_dump(cfg).replace("load_cases: data/sim", "load_cases: " + str(REPO / "data/sim")))
    g2 = tmp_path / "g2"
    shutil.copytree(tmp_path / "gen", g2)
    from crest.io import binary
    binary.write_gt_batch(g2 / "gt.bin", binary.read_gt_batch(DATA / "sim" / "C1_helical" / "gt.bin")[:25])
    d = gt.package(g2, rf, tmp_path / "ds25")
    assert "the first 25 of the 60 load cases" in (d / "README.md").read_text()


def test_n_runs_beyond_the_load_case_file():
    cfg = robot.load_robot(ROBOTS / "C2_straight.yaml")
    assert cfg.gt_generation.n_runs == 25
    assert robot.to_matlab_json(cfg, ROBOTS / "C2_straight.yaml")["gt_generation"]["n_runs"] == 25
    bad = cfg.model_copy(update={"gt_generation": cfg.gt_generation.model_copy(update={"n_runs": 61})})
    with pytest.raises(ValueError, match="61"):
        robot.to_matlab_json(bad, ROBOTS / "C2_straight.yaml")


# --- MATLAB watchdog --------------------------------------------------------------------------------

def fake_matlab(tmp_path, body):
    p = tmp_path / "matlab"
    p.write_text("#!/bin/sh\n" + body + "\n")
    p.chmod(p.stat().st_mode | stat.S_IEXEC)
    return p


def test_watchdog_stops_a_stalled_matlab(tmp_path):
    marker = tmp_path / "done"
    exe = fake_matlab(tmp_path, f"echo working; touch {marker}; sleep 600")
    r = gt.run_matlab("x", tmp_path / "log.txt", marker=marker, grace_s=1.0, poll_s=0.2, matlab=exe)
    assert r["stalled"] and r["returncode"] == 0 and r["elapsed_s"] < 60
    assert "watchdog" in (tmp_path / "log.txt").read_text()


def test_watchdog_passes_exit_codes(tmp_path):
    exe = fake_matlab(tmp_path, "echo failing; exit 3")
    r = gt.run_matlab("x", tmp_path / "log.txt", marker=tmp_path / "never", grace_s=1.0, poll_s=0.2, matlab=exe)
    assert r["returncode"] == 3 and not r["stalled"]


def test_progress_lines_are_echoed(tmp_path):
    import io
    exe = fake_matlab(tmp_path, "echo 'WARNING: java'; echo 'crest_generate_gt: [ 1/25] run 1 certified'; "
                                "echo ' run | ok'; echo 'PASS eval_angle'")
    buf = io.StringIO()
    r = gt.run_matlab("x", tmp_path / "log.txt", matlab=exe, poll_s=0.1, echo_stream=buf)
    assert r["returncode"] == 0
    assert buf.getvalue().splitlines() == ["  | crest_generate_gt: [ 1/25] run 1 certified", "  | PASS eval_angle"]
    log = (tmp_path / "log.txt").read_text()
    assert "WARNING: java" in log and " run | ok" in log and "[ 1/25]" in log


# --- guide pipeline after the MATLAB step -----------------------------------------------------------

def test_pipeline_from_an_existing_generation(tmp_path):
    """tools/gt_tool.py pipeline --gen-dir (no MATLAB): dataset, S3 at the nearest disks, one node per
    disk, M2 and baseline without association warnings (the robot guide)."""
    import subprocess
    import sys
    from conftest import bin_dir
    if not (bin_dir() / "crest_estimate").exists():
        pytest.skip("crest_estimate not built; set CREST_BIN_DIR")
    g = fake_generation(tmp_path, n=6)
    cfg = yaml.safe_load((ROBOTS / "C1_helical.yaml").read_text())
    cfg["gt_generation"]["n_runs"] = 6
    rf = tmp_path / "C1_6.yaml"
    rf.write_text(yaml.safe_dump(cfg).replace("load_cases: data/sim", "load_cases: " + str(REPO / "data/sim")))
    p = subprocess.run([sys.executable, str(REPO / "tools" / "gt_tool.py"), "pipeline", str(rf), "--work", str(tmp_path / "w"),
                        "--log", str(tmp_path / "gen.log"), "--gen-dir", str(g), "--bin-dir", str(bin_dir())],
                       capture_output=True, text=True)
    assert p.returncode == 0, p.stdout[-2000:] + p.stderr[-2000:]
    s = json.loads((tmp_path / "w" / "pipeline_summary.json").read_text())
    assert s["passed"] and s["steps"]["scenario"]["sensor_disks"] == [3, 6, 9, 12, 15]    # S3 itself for 15 disks
    assert s["steps"]["scenario"]["estimation_nodes"] == 16
    for k in ("estimate_M2_fem_linear", "estimate_B_baseline"):
        assert s["steps"][k]["n_runs"] == 6 and s["steps"][k]["warnings"] == 0 and s["steps"][k]["avg_pos_err_mm"] < 10
