"""Measurement synthesis from Python and through crest_synthesize / crest_validate."""

import json
import subprocess
import struct

import pytest

from crest import datasets, synthesis
from crest.io import measurements

from conftest import DATA, REPO, bin_dir

SC = REPO / "configs" / "scenarios"


def bits(x):
    return struct.unpack("<Q", struct.pack("<d", x))[0]


# --- portable-v1 reference -----------------------------------------------------------------------


def test_mt19937_standard_value_and_seed_42():
    g = synthesis.MT19937(5489)
    for _ in range(9999):
        g()
    assert g() == 4123659995
    g = synthesis.MT19937(42)
    assert [g() for _ in range(2)] == [1608637542, 3421126067]


def test_portable_vectors_reproduced():
    v = json.loads((REPO / "cpp" / "tests" / "data" / "portable_rng_v1.json").read_text())
    ref = synthesis.portable_vectors(v["seed"], len(v["normals"]))
    assert ref["words"] == v["words"]
    assert [bits(x) for x in ref["uniforms"]] == [bits(x) for x in v["uniforms"]]
    # Exact with the same math library; a few ulp elsewhere.
    ulp = max(abs(struct.unpack("<q", struct.pack("<d", a))[0] - struct.unpack("<q", struct.pack("<d", b))[0])
              for a, b in zip(ref["normals"], v["normals"]))
    assert ulp <= 4


def test_portable_uniform_is_open_and_exact():
    assert synthesis.portable_uniform(0, 0) == 0.5 / 2**52
    assert synthesis.portable_uniform(2**32 - 1, 2**32 - 1) == (2**52 - 0.5) / 2**52 < 1.0


# --- scenarios and requests ------------------------------------------------------------------------


@pytest.mark.parametrize("name", ["S1_pose", "S2_strain_pose", "S3_position", "E1", "E2"])
def test_presets_resolve(name):
    sc = synthesis.load_scenario(SC / f"{name}.yaml")
    ds = datasets.load("uiuc_tdcr" if sc.applies_to == "experimental" else "C1_helical", DATA)
    req = synthesis.request_from_scenario(sc, ds)
    assert req["schema"] == "crest/synthesis/v1" and req["nodes"] == 11
    assert req["data"]["sha256"] == ds.manifest.files["runs" if sc.applies_to == "experimental" else "gt"].sha256
    if sc.applies_to == "simulated":
        assert req["rng"] == {"mode": "paper", "seed": 42, "position_draw_order": "xyz"}
    else:
        assert req["rng"] == {"mode": "none", "seed": None} and "sensors" not in req


def test_sensitivity_sigmas_are_decimal_products():
    """The S1 sweep reproduces the noise literals of the published results (0.25 x 1e-3 = 0.00025)."""
    for c, pos, rot in [(0.1, 0.0001, 0.001), (0.25, 0.00025, 0.0025), (0.5, 0.0005, 0.005), (2, 0.002, 0.02),
                        (4, 0.004, 0.04), (8, 0.008, 0.08)]:
        assert synthesis.scaled(1e-3, c) == pos and synthesis.scaled(1e-2, c) == rot


def test_scenario_dataset_kind_mismatch():
    sc = synthesis.load_scenario(SC / "E1.yaml")
    with pytest.raises(ValueError, match="experimental"):
        synthesis.request_from_scenario(sc, datasets.load("C1_helical", DATA))


def test_scenario_validation():
    with pytest.raises(ValueError):
        synthesis.Scenario.model_validate({"schema": "crest/scenario/v1", "name": "x", "applies_to": "experimental",
                                           "sensors": [{"type": "position", "s": [0.5]}],
                                           "noise_model": {"position": 1e-3}})


# --- through the applications --------------------------------------------------------------------


def _exe(name):
    p = bin_dir() / name
    if not p.is_file():
        pytest.skip(f"{name} not built ({p})")
    return p


def _synth(req, tmp_path, *checks):
    exe = _exe("crest_synthesize")
    out = tmp_path / "set.json"
    (tmp_path / "req.json").write_text(json.dumps(req))
    cmd = [str(exe), str(tmp_path / "req.json"), "-o", str(out)]
    for c in checks:
        cmd += ["--check", c]
    return subprocess.run(cmd, capture_output=True, text=True), out


def test_s2_baseline_warns_at_nodes_3_and_8_and_proposed_not(tmp_path):
    sc = synthesis.load_scenario(SC / "S2_strain_pose.yaml")
    req = synthesis.request_from_scenario(sc, datasets.load("C1_helical", DATA))
    p, out = _synth(req, tmp_path, "baseline", "proposed")
    assert p.returncode == 0, p.stderr
    base, prop = p.stdout.split("association check (proposed")
    assert "association check (baseline, 11 nodes): 120 warning(s)" in base
    assert base.count("applies it at node 3 (s = 0.12 m)") == 60
    assert base.count("applies it at node 8 (s = 0.32 m)") == 60
    assert base.count("strain 1 ") == 0  # the reading at L/2 is on node 5
    assert ", 11 nodes): 0 warning(s)" in prop
    # Requested arclengths are kept: f * L with L the last GT arclength.
    mset = measurements.read(out)
    for r in mset.runs:
        assert [bits(m.s) for m in r.measurements] == [bits(f * r.L) for f in (0.25, 0.5, 0.75, 1.0)]
    # The same warnings from crest_validate.
    v = subprocess.run([str(_exe("crest_validate")), str(out), "--method", "baseline"], capture_output=True, text=True)
    assert v.returncode == 0 and v.stdout.count("warning: ") == 120


def test_position_between_nodes_names_both_nodes(tmp_path):
    sc = synthesis.Scenario.model_validate({
        "schema": "crest/scenario/v1", "name": "between", "applies_to": "simulated",
        "sensors": [{"type": "position", "s": [0.05999999999999999], "s_unit": "m"}]})
    req = synthesis.request_from_scenario(sc, datasets.load("C1_helical", DATA))
    p, out = _synth(req, tmp_path, "proposed")
    assert p.returncode == 0, p.stderr
    assert p.stdout.count("the proposed method uses node 1 (s = 0.04 m), the baseline node 2 (s = 0.08 m)") == 60
    assert measurements.read(out).runs[0].measurements[0].s == 0.05999999999999999


@pytest.mark.parametrize("s", [1.0001, -0.1])
def test_arclengths_outside_range_are_rejected(tmp_path, s):
    sc = synthesis.Scenario.model_validate({
        "schema": "crest/scenario/v1", "name": "out", "applies_to": "simulated",
        "sensors": [{"type": "pose", "s": [s]}]})
    p, out = _synth(synthesis.request_from_scenario(sc, datasets.load("C1_helical", DATA)), tmp_path)
    assert p.returncode == 1 and "outside [0, L" in p.stderr and not out.exists()


def test_experimental_tags_and_determinism(tmp_path):
    sc = synthesis.load_scenario(SC / "E2.yaml")
    ds = datasets.load("uiuc_tdcr", DATA)
    req = synthesis.request_from_scenario(sc, ds, runs=[6, 7, 8, 9, 10])
    p, out = _synth(req, tmp_path)
    assert p.returncode == 0, p.stderr
    mset = measurements.read(out)
    assert [r.run_id for r in mset.runs] == [6, 7, 8, 9, 10]
    assert all(r.active_indices == [6, 8, 10] and len(r.measurements) == 3 for r in mset.runs)
    assert mset.rng.mode == "none" and mset.generator["noise"] == "none"
    first = out.read_bytes()
    p, out = _synth(req, tmp_path)
    assert out.read_bytes() == first


def test_portable_mode_is_deterministic_and_recorded(tmp_path):
    sc = synthesis.load_scenario(SC / "S3_position.yaml")
    sc.rng.mode = "portable"
    req = synthesis.request_from_scenario(sc, datasets.load("C1_helical", DATA))
    assert "position_draw_order" not in req["rng"]
    p, out = _synth(req, tmp_path)
    assert p.returncode == 0, p.stderr
    first = out.read_bytes()
    assert measurements.read(out).generator["noise"] == "portable-v1"
    _synth(req, tmp_path)
    assert out.read_bytes() == first
