"""Headless Blender tests.

Run with Blender 4.2 LTS (verified: 4.2.5 LTS on macOS; `$CREST_BLENDER` or the usual
locations) or a Python 3.11 interpreter with `bpy==4.2.*` (`$CREST_BPY_PYTHON`); skipped when
neither is available, and run with a warning for other versions. Each test builds a scene in
Blender, reads the built geometry back (`--dump`), compares it with scene.json, renders a small
image, and checks that the image is not blank.
"""

import json

import numpy as np
import pytest

from crest import estimate
from crest.blender import blender_script as bs
from crest.blender import driver, scene as sc

from conftest import bin_dir

ENTRIES = ("sim-S3-M2", "sim-S3-B", "exp-E2-all-M2", "exp-E2-all-B")


@pytest.fixture(scope="module")
def blender_exe():
    try:
        ex = driver.find()
    except driver.BlenderNotFound as e:
        pytest.skip(str(e))
    if ex.version is None:
        pytest.skip(f"{ex.path}: Blender version not readable")
    if not ex.version.startswith("4.2"):
        print(f"warning: Blender {ex.version} is not the verified 4.2.5 LTS")
    return ex


@pytest.fixture(scope="module")
def res(tmp_path_factory):
    if not (bin_dir() / "crest_estimate").is_file():
        pytest.skip("C++ applications not built; set CREST_BIN_DIR")
    root = tmp_path_factory.mktemp("blender_headless")
    out = {}
    for e in ENTRIES:
        req = estimate.paper_request(e, root / e)
        estimate.run_estimate(req, root / f"{e}.json", bin_dir())
        out[e] = root / e
    return out


def _run(ex, S, tmp_path, name):
    sp = sc.write_scene(S, tmp_path / f"{name}.scene.json")
    res = driver.run_script(ex, sp, tmp_path / f"{name}.png", tmp_path / f"{name}.result.json",
                            dump=tmp_path / f"{name}.dump.json", device="cpu", log=tmp_path / f"{name}.log", timeout=900)
    return res, json.loads((tmp_path / f"{name}.dump.json").read_text())


def _check_common(S, res, D, png):
    from PIL import Image
    assert res["blender_version"].startswith(".".join(map(str, res["blender_version_tuple"][:2])))
    assert res["version_verified"] == (tuple(res["blender_version_tuple"]) == (4, 2, 5))
    if not res["version_verified"]:
        assert any("verified with 4.2.5 LTS" in w for w in res["warnings"])
    img = np.asarray(Image.open(png).convert("RGB")).astype(float)
    assert img.shape[1::-1] == tuple(S["render"]["resolution"])
    assert img.std() > 5.0                                                    # not blank
    cam = S["camera"]
    M = np.asarray(D["camera"]["matrix_world"])
    assert np.allclose(M[:3, :3], np.asarray(cam["rotation"]), atol=1e-6) and np.allclose(M[:3, 3], cam["location"], atol=1e-6)
    assert D["camera"]["type"] == ("ORTHO" if cam["projection"] == "ortho" else "PERSP")
    by = {o["name"]: o for o in D["objects"]}
    for e in S["objects"]["estimates"]:
        o = by[f"crest_est_p{e['panel']}_r{e['run_id']}_{e['method']}"]
        P = np.asarray(e["points"])
        assert np.max(np.abs(np.asarray(o["ring_centroids"]) - P)) < 1e-6           # float32 mesh coordinates
        assert np.max(np.abs(np.asarray(o["ring_radius"]) - e["radius"])) < 1e-6
        if S["coloring"]["mode"] == "continuous":
            assert o["color_domain"] == "POINT"
            assert np.max(np.abs(np.asarray(o["ring_colors_linear"]) - bs.srgb_to_linear(e["vertex_color"]))) < 1e-6
        else:
            assert o["color_domain"] == "CORNER"
            assert np.max(np.abs(np.asarray(o["segment_colors_linear"]) - bs.srgb_to_linear(e["segment_color"]))) < 1e-6
        pts = P[:: max(1, len(P) // 7)]
        q = sc.project(pts, cam)
        assert np.max(np.abs(np.asarray(o["camera_view"]) - q)) < 1e-6            # Python projection = Blender's
    for d in S["objects"]["disks"]:
        o = by[f"crest_disk_p{d['panel']}_r{d['run_id']}_k{d['k']}"]
        M = np.asarray(o["matrix_world"])
        assert np.allclose(M[:3, 3], d["center"], atol=1e-6) and np.allclose(M[:3, :3], d["rotation"], atol=1e-6)
    for t in S["objects"]["tendons"]:
        o = by[f"crest_tendon_p{t['panel']}_r{t['run_id']}_m{t['m']}"]
        assert np.max(np.abs(np.asarray(o["ring_centroids"]) - np.asarray(t["points"]))) < 1e-6
    n_expected = sum(len(S["objects"][k]) for k in ("gt_backbones", "tendons", "disks", "estimates", "markers",
                                                     "base_plates")) + 2 * len(S["objects"]["stems"]) + \
        sum(len(o["points"]) for o in S["objects"]["spline_points"]) + 1
    assert res["n_objects"] == n_expected


def test_simulated_side_by_side(blender_exe, res, tmp_path):
    S = sc.build_scene([res["sim-S3-M2"], res["sim-S3-B"]], run_ids=[7], width_px=240, samples=4, preview=True)
    r, D = _run(blender_exe, S, tmp_path, "sim")
    _check_common(S, r, D, tmp_path / "sim.png")
    assert r["engine"] == "cycles" and r["seed"] == 0


def test_experimental_section_coloring_ghost(blender_exe, res, tmp_path):
    S = sc.build_scene([res["exp-E2-all-M2"], res["exp-E2-all-B"]], run_ids=[1], width_px=240, samples=4, preview=True,
                       coloring="section", variant="ghost-gt", preset="dark")
    r, D = _run(blender_exe, S, tmp_path, "exp")
    _check_common(S, r, D, tmp_path / "exp.png")


def test_single_run_perspective(blender_exe, res, tmp_path):
    """One method, one run: perspective camera (portrait frame, Blender's AUTO sensor fit)."""
    S = sc.build_scene([res["sim-S3-M2"]], run_ids=[7], width_px=160, samples=4, preview=True)
    assert S["camera"]["projection"] == "persp" and S["camera"]["resolution"][1] > S["camera"]["resolution"][0]
    r, D = _run(blender_exe, S, tmp_path, "persp")
    _check_common(S, r, D, tmp_path / "persp.png")


def test_render_is_reproducible(blender_exe, res, tmp_path):
    """Fixed Cycles seed: the same scene.json renders to the same image on the same machine and device."""
    from PIL import Image
    S = sc.build_scene([res["sim-S3-M2"]], mode="batch", width_px=160, samples=4, preview=True)
    sp = sc.write_scene(S, tmp_path / "b.scene.json")
    for k in (1, 2):
        driver.run_script(blender_exe, sp, tmp_path / f"b{k}.png", tmp_path / f"b{k}.json", device="cpu", timeout=900)
    a, b = (np.asarray(Image.open(tmp_path / f"b{k}.png")).astype(int) for k in (1, 2))
    assert np.abs(a - b).max() <= 1
