"""Tests of the Blender integration without Blender.

Outputs come from crest_estimate on the shipped paper measurement sets (skipped without a build).
Checked: tube geometry (ring centroids, radii, rotation-minimizing frames); simulated scenes (disk
centers equal the GT samples, holes equal p + R r with the robot's routing law, tendon end points,
per-vertex errors equal the per-run metrics, section means, colors, panel offsets); experimental
scenes (disk centers, spline, errors at the disks and their interpolation, markers, stems); batch
scenes; camera framing and projection; rejected requests; `crest render --scene-only`; compositing.
The headless Blender tests are in test_blender_headless.py.
"""

import json
import math

import numpy as np
import pytest

from crest import blender, cli, estimate, plotting, robot
from crest.blender import blender_script as bs
from crest.blender import driver, scene as sc
from crest.io import binary

from conftest import REPO, bin_dir

ENTRIES = ("sim-S3-M2", "sim-S3-B", "sim-S1-M3", "exp-E2-all-M2", "exp-E2-all-B", "exp-E1-parallel-M2")


@pytest.fixture(scope="module")
def res(tmp_path_factory):
    if not (bin_dir() / "crest_estimate").is_file():
        pytest.skip("C++ applications not built; set CREST_BIN_DIR")
    root = tmp_path_factory.mktemp("blender")
    out = {}
    for e in ENTRIES:
        req = estimate.paper_request(e, root / e)
        estimate.run_estimate(req, root / f"{e}.json", bin_dir())
        out[e] = root / e
    return out


def metrics(path):
    return json.loads((path / "metrics.json").read_text())


# --- tubes ------------------------------------------------------------------------------------------

def test_tube_geometry_rings_and_frames():
    t = np.linspace(0.0, 1.0, 50)
    P = np.column_stack([0.1 * np.sin(3 * t), 0.05 * t ** 2, 0.4 * t])
    V, quads, caps = bs.tube_geometry(P, 1e-3, 16)
    rings = V.reshape(50, 16, 3)
    assert np.allclose(rings.mean(axis=1), P, atol=1e-15)
    assert np.allclose(np.linalg.norm(rings - P[:, None, :], axis=2), 1e-3, atol=1e-15)
    T, N = bs.rotation_minimizing_frames(P)
    assert np.allclose(np.einsum("ijk,ik->ij", rings - P[:, None, :], T), 0.0, atol=1e-15)   # rings normal to the tangent
    assert np.allclose(np.einsum("ij,ij->i", N, T), 0.0, atol=1e-14) and np.allclose(np.linalg.norm(N, axis=1), 1.0)
    assert np.min(np.einsum("ij,ij->i", N[1:], N[:-1])) > 0.99                    # no twist between samples
    T2, N2 = sc.rotation_minimizing_frames(P)                                     # one algorithm in both modules
    assert np.array_equal(T, T2) and np.array_equal(N, N2)
    assert quads.shape == (49 * 16, 4) and quads.max() == 50 * 16 - 1 and len(caps) == 2
    assert list(caps[1]) == list(range(49 * 16, 50 * 16))


def test_srgb_to_linear_and_colors():
    assert np.allclose(bs.srgb_to_linear([0.0, 0.04045, 1.0]), [0.0, 0.04045 / 12.92, 1.0])
    c = sc.colors_srgb(np.array([0.0, 5.0, 10.0, 25.0]), 10.0, "jet")
    import matplotlib
    jet = matplotlib.colormaps["jet"]
    assert np.allclose(c, np.asarray(jet([0.0, 0.5, 1.0, 1.0]))[:, :3])            # above vmax: top color
    assert [sc.nice_vmax(x) for x in (0.3, 1.9, 4.52, 14.0, 63.0, 179.99)] == [0.5, 2.0, 5.0, 15.0, 70.0, 180.0]
    assert list(driver.nice_ticks(15.0)) == [0.0, 2.5, 5.0, 7.5, 10.0, 12.5, 15.0]
    assert list(driver.nice_ticks(70.0)) == [0.0, 10.0, 20.0, 30.0, 40.0, 50.0, 60.0, 70.0]


# --- simulated scenes ---------------------------------------------------------------------------------

def test_simulated_single_run_geometry(res):
    S = sc.build_scene([res["sim-S3-M2"], res["sim-S3-B"]], run_ids=[7], width_px=400)
    assert S["schema"] == "crest/scene/v1" and S["mode"] == "single" and S["layout"] == "side-by-side"
    cfg = robot.load_robot(REPO / "data" / "sim" / "C1_helical" / "robot.yaml")
    gt = {r.run_id: r for r in binary.read("gt_batch", REPO / "data" / "sim" / "C1_helical" / "gt.bin")}[7]
    gd = gt.records.data
    n, L = cfg.disks.count, cfg.backbone.length
    holes_local = robot.hole_positions(cfg)
    O = S["objects"]
    offs = [np.asarray(p["offset"]) for p in S["panels"]]
    assert len(offs) == 2 and abs(np.linalg.norm(offs[1] - offs[0])) > 0.1
    for pk, off in enumerate(offs):
        disks = [d for d in O["disks"] if d["panel"] == pk]
        assert [d["k"] for d in disks] == list(range(1, n + 1))
        for d in disks:
            i = d["sample"]
            assert i == 24 * d["k"] and abs(gd["s"][i] - d["k"] * L / n) < 1e-16
            assert np.max(np.abs(np.asarray(d["center"]) - off - gd["p"][i])) < 1e-12
            R = np.asarray(gd["R"][i]).reshape(3, 3).T
            assert np.array_equal(np.asarray(d["rotation"]), R)
            assert np.max(np.abs(np.asarray(d["holes"]) - off - (gd["p"][i] + holes_local[d["k"]] @ R.T))) < 1e-12
        tendons = [t for t in O["tendons"] if t["panel"] == pk]
        assert [t["m"] for t in tendons] == [1, 2, 3]
        for t in tendons:
            P = np.asarray(t["points"]) - off
            assert P.shape == (n + 1, 3)
            assert np.max(np.abs(P[0] - holes_local[0, t["m"] - 1])) < 1e-15                # base holes: g(0) = I
            assert np.max(np.abs(P[1:] - np.array([np.asarray(d["holes"])[t["m"] - 1] - off for d in disks]))) < 1e-15
        (bb,) = [b for b in O["gt_backbones"] if b["panel"] == pk]
        assert np.max(np.abs(np.asarray(bb["points"]) - off - gd["p"])) < 1e-15
        assert bb["radius"] == cfg.backbone.cross_section.outer_radius
    vmax = S["coloring"]["vmax"]
    for e in O["estimates"]:
        path = res["sim-S3-M2"] if e["method"] == "M2_fem_linear" else res["sim-S3-B"]
        est = {r.run_id: r for r in binary.read("estimate", path / "estimates.bin")}[7]
        off = offs[e["panel"]]
        assert np.max(np.abs(np.asarray(e["points"]) - off - est.records.data["p"])) < 1e-15
        err = np.asarray(e["vertex_error"])
        assert np.allclose(err, np.linalg.norm(est.records.data["p"] - gd["p"], axis=1) * 1000.0, rtol=0, atol=1e-12)
        m = {r["run_id"]: r for r in metrics(path)["runs"]}[7]
        assert abs(err.mean() - m["avg_pos_err_m"] * 1000.0) < 1e-12 and abs(err.max() - m["max_pos_err_m"] * 1000.0) < 1e-12
        sec = np.asarray(e["section_error"])
        assert len(sec) == n and abs(sec[0] - err[: 25].mean()) < 1e-12 and abs(sec[-1] - err[-25:].mean()) < 1e-12
        assert len(e["segment_error"]) == len(err) - 1 and e["segment_error"][0] == sec[0] and e["segment_error"][-1] == sec[-1]
        assert np.allclose(e["vertex_color"], sc.colors_srgb(err, vmax))
        assert e["radius"] == pytest.approx(1.75e-3)            # thick-estimate variant
    assert vmax == sc.nice_vmax(S["coloring"]["max_error"])
    assert S["visual"]["status"] == "approved (robot.yaml visual block)"                  # Q27, 2026-11-13
    assert (S["visual"]["disk_outer_radius"], S["visual"]["disk_thickness"], S["visual"]["tendon_radius"]) == \
        (12.5e-3, 2.0e-3, 0.225e-3)
    assert len(O["markers"]) == 2 * 5                          # S3: five positions, one GT copy per panel
    ms = json.loads((res["sim-S3-M2"] / "measurements.json").read_text())
    vals = [m["value"] for r in ms["runs"] if r["run_id"] == 7 for m in r["measurements"]]
    assert np.allclose([m["center"] for m in O["markers"] if m["panel"] == 0], np.asarray(vals) + offs[0], atol=1e-15)


def test_simulated_orientation_and_pose_markers(res):
    S = sc.build_scene([res["sim-S1-M3"]], run_ids=[2], quantity="orientation", width_px=300, coloring="section")
    (e,) = S["objects"]["estimates"]
    gt = {r.run_id: r for r in binary.read("gt_batch", REPO / "data" / "sim" / "C1_helical" / "gt.bin")}[2]
    est = {r.run_id: r for r in binary.read("estimate", res["sim-S1-M3"] / "estimates.bin")}[2]
    assert np.allclose(e["vertex_error"], plotting.orientation_error_deg(gt.records.data["R"], est.records.data["R"]), atol=1e-12)
    m = {r["run_id"]: r for r in metrics(res["sim-S1-M3"])["runs"]}[2]
    # acos of the trace (figures) against the Logmap metric of metrics.json: equal to far below a pixel's worth
    assert abs(np.mean(e["vertex_error"]) - math.degrees(m["avg_rot_err_rad"])) < 1e-5
    assert S["coloring"]["unit"] == "deg" and S["coloring"]["mode"] == "section"
    ms = json.loads((res["sim-S1-M3"] / "measurements.json").read_text())
    poses = [mm["value"]["t"] for r in ms["runs"] if r["run_id"] == 2 for mm in r["measurements"]]
    assert np.allclose([m["center"] for m in S["objects"]["markers"]], poses, atol=1e-15)


def test_simulated_batch_and_overlay(res):
    S = sc.build_scene([res["sim-S3-M2"]], mode="batch", width_px=300)
    O = S["objects"]
    assert S["mode"] == "batch" and len(O["estimates"]) == 60 and len(O["gt_backbones"]) == 60
    assert not O["disks"] and not O["tendons"] and not O["markers"]
    assert O["gt_backbones"][0]["radius"] == pytest.approx(1e-3 * sc.BATCH_GT_RADIUS_FACTOR)
    allerr = np.concatenate([e["vertex_error"] for e in O["estimates"]])
    assert S["coloring"]["max_error"] == allerr.max() and abs(allerr.max() - metrics(res["sim-S3-M2"])["aggregate"]["max_pos_err_m"] * 1000) < 1e-9
    S = sc.build_scene([res["sim-S3-M2"], res["sim-S3-B"]], run_ids=[3], layout="overlay", width_px=300)
    assert len(S["panels"]) == 1 and not S["coloring"]["error_colors"]
    cols = {e["method"]: e["vertex_color"][0] for e in S["objects"]["estimates"]}
    assert cols == {"M2_fem_linear": list(plotting.COLOR_PROPOSED), "B_baseline": list(plotting.COLOR_BASELINE)}


# --- experimental scenes ------------------------------------------------------------------------------

def test_experimental_single_run_geometry(res):
    S = sc.build_scene([res["exp-E2-all-M2"], res["exp-E2-all-B"]], run_ids=[3], width_px=400)
    O = S["objects"]
    x = {r.run_id: r for r in binary.read("exp_posdir", REPO / "data" / "exp" / "uiuc_tdcr" / "runs.bin")}[3]
    offs = [np.asarray(p["offset"]) for p in S["panels"]]
    assert not O["tendons"]                                                        # routing not in the data
    for pk, off in enumerate(offs):
        (sp,) = [s for s in O["spline_points"] if s["panel"] == pk]
        assert np.max(np.abs(np.asarray(sp["points"]) - off - x.positions)) < 1e-15
        (bb,) = [b for b in O["gt_backbones"] if b["panel"] == pk]
        assert bb["display_spline"] and np.allclose(np.asarray(bb["points"]) - off, plotting.display_spline(x.positions), atol=1e-14)
        disks = [d for d in O["disks"] if d["panel"] == pk]
        assert [d["k"] for d in disks] == list(range(1, 11)) and all(d["display_only"] for d in disks)
        for d in disks:
            R = np.asarray(d["rotation"])
            assert np.allclose(R.T @ R, np.eye(3), atol=1e-14) and abs(np.linalg.det(R) - 1) < 1e-14
            assert np.max(np.abs(np.asarray(d["center"]) - off - x.positions[d["k"]])) < 1e-15
        marks = [m for m in O["markers"] if m["panel"] == pk]
        assert np.allclose([m["center"] for m in marks], x.positions[[6, 8, 10]] + off, atol=1e-15)
        (meas,) = [s for s in O["stems"] if s["panel"] == pk and s["kind"] == "measured"]
        d = x.tip_direction / np.linalg.norm(x.tip_direction)
        assert np.allclose(np.asarray(meas["end"]) - meas["start"], plotting.ARROW_LEN * d, atol=1e-15)
    _, disk_err = plotting._exp_errors(plotting.load(res["exp-E2-all-M2"]))
    col = {r.run_id: i for i, r in enumerate(binary.read("estimate", res["exp-E2-all-M2"] / "estimates.bin"))}[3]
    for e in O["estimates"]:
        path = res["exp-E2-all-M2"] if e["method"] == "M2_fem_linear" else res["exp-E2-all-B"]
        de = np.asarray(e["disk_error"])
        m = {r["run_id"]: r for r in metrics(path)["runs"]}[3]
        assert abs(de.mean() - m["avg_pos_err_m"] * 1000.0) < 1e-12 and abs(de.max() - m["max_pos_err_m"] * 1000.0) < 1e-12
        if e["method"] == "M2_fem_linear":
            assert np.array_equal(de, disk_err[:, col])
        v = np.asarray(e["vertex_error"])
        assert np.array_equal(v[e["disk_sample"]], de) and e["interpolated_between_disks"]
        assert e["disk_sample"] == list(range(0, 61, 6))
        assert np.allclose(v[3], 0.5 * (de[0] + de[1]))                             # linear in s between disks
        assert np.allclose(e["section_error"], 0.5 * (de[:-1] + de[1:]))
        (st,) = [s for s in O["stems"] if s["kind"] == "estimated" and s.get("method") == e["method"]]
        assert abs(np.linalg.norm(np.asarray(st["end"]) - st["start"]) - plotting.ARROW_LEN) < 1e-15
    with pytest.raises(ValueError, match="simulated"):
        sc.build_scene([res["exp-E2-all-M2"]], quantity="orientation")


def test_experimental_parallel_runs_have_no_stems(res):
    S = sc.build_scene([res["exp-E1-parallel-M2"]], run_ids=[17], width_px=300)
    assert [s["kind"] for s in S["objects"]["stems"]] == ["estimated"]           # no measured tip direction
    assert len(S["objects"]["markers"]) == 5
    S = sc.build_scene([res["exp-E1-parallel-M2"]], mode="batch", width_px=300)
    assert S["source"]["run_ids"] == [16, 17, 18, 19, 20] and not S["objects"]["disks"]


# --- camera, requests, CLI ------------------------------------------------------------------------------

@pytest.mark.parametrize("projection", ["persp", "ortho"])
def test_camera_frames_every_object(res, projection):
    S = sc.build_scene([res["sim-S3-M2"], res["sim-S3-B"]], run_ids=[9], projection=projection, width_px=500)
    cam = S["camera"]
    pts = np.vstack([np.asarray(o["points"]) for k in ("gt_backbones", "estimates", "tendons") for o in S["objects"][k]])
    q = sc.project(pts, cam)
    assert np.all(q[:, 2] > 0) and q[:, 0].min() >= 0.07 and q[:, 0].max() <= 0.93 and q[:, 1].min() >= 0.07
    R = np.asarray(cam["rotation"])
    assert np.allclose(R.T @ R, np.eye(3), atol=1e-14) and abs(R[2, 1]) < 1.0              # camera up has a +z part
    assert R[:, 1] @ [0, 0, 1] > 0
    if projection == "persp":
        tgt = sc.project(np.asarray(cam["target"])[None], cam)[0]
        assert abs(tgt[0] - 0.5) < 1e-9 and abs(tgt[1] - 0.5) < 1e-9


def test_rejected_requests(res):
    with pytest.raises(ValueError, match="not estimated"):
        sc.build_scene([res["sim-S3-M2"]], run_ids=[61])
    with pytest.raises(ValueError, match="different runs"):
        sc.build_scene([res["exp-E2-all-M2"], res["exp-E1-parallel-M2"]])
    with pytest.raises(ValueError, match="variant"):
        sc.build_scene([res["sim-S3-M2"]], variant="glass")
    with pytest.raises(ValueError, match="single mode"):
        sc.build_scene([res["sim-S3-M2"]], run_ids=[1, 2], mode="single")
    with pytest.raises(ValueError, match="mix"):
        sc.build_scene([res["sim-S3-M2"], res["exp-E2-all-M2"]])


def test_cli_scene_only_and_missing_blender(res, tmp_path, monkeypatch, capsys):
    out = tmp_path / "r"
    assert cli.main(["render", str(res["exp-E2-all-M2"]), str(res["exp-E2-all-B"]), "--run-id", "5", "--scene-only",
                     "--out", str(out), "--preset", "dark", "--coloring", "section"]) == 0
    (f,) = out.glob("*.scene.json")
    S = json.loads(f.read_text())
    assert S["source"]["run_ids"] == [5] and S["lighting"]["preset"] == "dark" and S["coloring"]["mode"] == "section"
    for k in ("CREST_BLENDER", "CREST_BPY_PYTHON"):
        monkeypatch.delenv(k, raising=False)
    rc = cli.main(["render", str(res["exp-E2-all-M2"]), "--out", str(out), "--blender", str(tmp_path / "nope")])
    assert rc == 1 and "Blender not found" in capsys.readouterr().out
    assert cli.main(["render", str(res["sim-S3-M2"]), "--run-id", "99", "--scene-only", "--out", str(out)]) == 2


def test_composite_colorbar_labels_and_legend(res, tmp_path):
    from PIL import Image
    S = sc.build_scene([res["sim-S3-M2"], res["sim-S3-B"]], run_ids=[4], width_px=400)
    raw = tmp_path / "raw.png"
    w, h = S["render"]["resolution"]
    Image.new("RGB", (w, h), (238, 238, 236)).save(raw)
    img = Image.open(driver.composite(S, raw, tmp_path / "c.png", blender.notes_for(S)))
    assert img.width > w and img.height == h                                     # colorbar to the right, no notes
    a = np.asarray(img.convert("RGB")).astype(int)
    assert a[:, w:].std() > 10                                                   # the colorbar is drawn
    assert tuple(a[2, 2]) == (238, 238, 236)                                     # canvas takes the render's background
    S2 = sc.build_scene([res["sim-S3-M2"], res["sim-S3-B"]], run_ids=[4], layout="overlay", width_px=400)
    img2 = Image.open(driver.composite(S2, raw, tmp_path / "c2.png"))
    a2 = np.asarray(img2.convert("RGB")).astype(int)
    red = np.all(np.abs(a2[:, w:] - np.array([204, 77, 77])) < 3, axis=2)            # M2 legend line (0.8, 0.3, 0.3)
    assert red.sum() > 10
    E = sc.build_scene([res["exp-E2-all-M2"]], run_ids=[4], width_px=300)
    assert any("interpolated" in n for n in blender.notes_for(E))


def test_experimental_dimensions_from_hardware_yaml(res, tmp_path):
    """hardware.yaml (Dash et al.) sets the backbone and disk radii of
    experimental renders; disk thickness stays a renderer default; dark is the default preset."""
    from crest import datasets
    d = datasets.load("uiuc_tdcr")
    hw = datasets.load_hardware(d.file("hardware"))
    assert (hw.backbone.diameter_m, hw.disks.outer_radius_m, hw.disks.count, hw.tendon.diameter_m,
            hw.tendon.radial_offset_m, hw.length_m) == (1.0e-3, 10.0e-3, 11, 0.45e-3, 8.0e-3, 0.27)
    assert datasets.verify(d) == []
    S = sc.build_scene([res["exp-E2-all-M2"]], run_ids=[1], width_px=300)
    v = S["visual"]
    assert v["backbone_radius"] == 0.5e-3 and v["disk_outer_radius"] == 10.0e-3 and v["disk_thickness"] == 2.0e-3
    assert v["status"].startswith("backbone and disk radii from hardware.yaml")
    assert all(o["outer_radius"] == 10.0e-3 for o in S["objects"]["disks"])
    assert [o["radius"] for o in S["objects"]["gt_backbones"]] == [0.5e-3]
    assert S["objects"]["estimates"][0]["radius"] == pytest.approx(1.75 * 0.5e-3)
    assert S["lighting"]["preset"] == "dark" and S["visual"]["variant"] == "thick-estimate"
    assert S["coloring"]["mode"] == "continuous"
    assert S["render"]["estimate_emission"] == sc.DARK_ESTIMATE_EMISSION
    assert S["render"]["tendon_color"] == list(sc.DARK_TENDON_COLOR)
    assert all(m["color"] == list(sc.DARK_MARKER_COLOR) for m in S["objects"]["markers"])
    assert {s["color"][0] for s in S["objects"]["stems"] if s["kind"] == "measured"} == {sc.DARK_MARKER_COLOR[0]}
    P = sc.build_scene([res["exp-E2-all-M2"]], run_ids=[1], width_px=300, preset="paper")
    assert P["render"]["estimate_emission"] == 0.0 and P["objects"]["markers"][0]["color"] == list(plotting.COLOR_ACTIVE)
    # a hardware file that contradicts the dataset is reported
    import shutil, yaml
    cp = tmp_path / "exp" / "uiuc_tdcr"
    shutil.copytree(d.path, cp)
    h = yaml.safe_load((cp / "hardware.yaml").read_text())
    h["disks"]["count"] = 12
    (cp / "hardware.yaml").write_text(yaml.safe_dump(h))
    import subprocess, sys
    subprocess.run([sys.executable, str(REPO / "tools" / "dataset_manifest.py"), "update", str(cp)], check=True,
                   capture_output=True)
    assert datasets.verify(datasets.load("uiuc_tdcr", tmp_path)) == ["hardware: disk count differs from the manifest"]
