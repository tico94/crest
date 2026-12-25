"""Dataset registry and manifests."""

import shutil

import pytest

from crest import datasets

from conftest import DATA, REPO


def test_registry_lists_the_shipped_datasets():
    names = [d.name for d in datasets.list_datasets(DATA)]
    assert names == ["uiuc_tdcr", "C1_helical", "C2_straight", "C3_two_helices"]


@pytest.mark.parametrize("name", ["C1_helical", "C2_straight", "C3_two_helices", "uiuc_tdcr"])
def test_manifests_validate(name):
    assert datasets.verify(datasets.load(name, DATA)) == []


def test_tampered_copy_fails(tmp_path):
    root = tmp_path / "data"
    shutil.copytree(DATA / "sim" / "C1_helical", root / "sim" / "C1_helical")
    p = root / "sim" / "C1_helical" / "gt.bin"
    b = bytearray(p.read_bytes())
    b[1000] ^= 1
    p.write_bytes(bytes(b))
    problems = datasets.verify(datasets.load("C1_helical", root))
    assert problems == ["gt: gt.bin SHA-256 differs from the manifest"]


def test_content_check_detects_wrong_manifest(tmp_path):
    root = tmp_path / "data"
    shutil.copytree(DATA / "exp" / "uiuc_tdcr", root / "exp" / "uiuc_tdcr")
    m = root / "exp" / "uiuc_tdcr" / "manifest.yaml"
    m.write_text(m.read_text().replace("runs_with_tip_direction: [1, 3,", "runs_with_tip_direction: [1, 2, 3,"))
    assert any("tip direction" in p for p in datasets.verify(datasets.load("uiuc_tdcr", root)))


def test_experimental_dataset_citation_and_acknowledgment():
    ds = datasets.load("uiuc_tdcr", DATA)
    assert not ds.manifest.local_only and ds.manifest.notice is None
    assert "Dash2026" in ds.manifest.citations
    readme = (ds.path / "README.md").read_text()
    assert "included with their permission" in readme
    assert "S. Dash, J. Golden, and G. Krishnan" in readme and "pp. 1011–1017" in readme
    assert "10.1109/RoboSoft67810.2026.11522832" in readme
    groups = datasets.load_groups(ds.file("groups"))
    assert {g.tag: g.paper_group_status for g in groups.groups} == {
        "123": "confirmed", "567": "confirmed", "91011": "confirmed", "parallel": None}
    assert {g.tag: g.tendon_displacement_status for g in groups.groups} == {
        "123": "confirmed", "567": "confirmed", "91011": "confirmed", "parallel": "confirmed"}
    assert all(g.tendon_displacement_mm == [10, 15, 20, 25, 30] for g in groups.groups)
    assert {r.run_id: r.tendon_displacement_mm for r in groups.runs} == {
        i: [10, 15, 20, 25, 30][(i - 1) % 5] for i in range(1, 21)}


def test_simulated_dataset_is_not_local_only():
    ds = datasets.load("C1_helical", DATA)
    assert not ds.manifest.local_only and ds.manifest.notice is None


def _write_csv(path, runs, tip_columns=True):
    with open(path, "w") as f:
        f.write("run_id,s_m,x_m,y_m,z_m" + (",tip_x,tip_y,tip_z" if tip_columns else "") + "\n")
        for r in runs:
            for s, p in zip(r.s, r.positions):
                cells = [str(r.run_id), repr(float(s))] + [repr(float(v)) for v in p]
                if tip_columns:
                    cells += [repr(float(v)) for v in r.tip_direction] if r.has_tip_direction else ["", "", ""]
                f.write(",".join(cells) + "\n")


def test_experimental_csv_round_trip_and_package(tmp_path):
    """read_experimental_csv reproduces the shipped runs bit for bit; package_experimental writes a
    dataset that verifies and whose runs equal the input (docs: Extending, own experimental data)."""
    from crest.io import binary
    runs = binary.read_exp_posdir(datasets.load("uiuc_tdcr").file("runs"))[:4]
    _write_csv(tmp_path / "disks.csv", runs)
    back = datasets.read_experimental_csv(tmp_path / "disks.csv")
    assert [r.run_id for r in back] == [1, 2, 3, 4]
    for a, b in zip(runs, back):
        assert a.s.tobytes() == b.s.tobytes() and a.positions.tobytes() == b.positions.tobytes()
        assert a.has_tip_direction == b.has_tip_direction and a.tip_direction.tobytes() == b.tip_direction.tobytes()
    ds = datasets.package_experimental(back, tmp_path / "mine", "mine", "Four runs", groups={"a": [1, 2], "b": [3, 4]})
    assert datasets.verify(ds) == []
    assert ds.manifest.content.runs_with_tip_direction == [1, 3, 4]
    assert binary.read_exp_posdir(ds.file("runs"))[2].positions.tobytes() == runs[2].positions.tobytes()
    _write_csv(tmp_path / "plain.csv", runs, tip_columns=False)
    assert not any(r.has_tip_direction for r in datasets.read_experimental_csv(tmp_path / "plain.csv"))


@pytest.mark.parametrize("text,match", [
    ("run_id,s,x,y,z\n1,0,0,0,0\n", "header"),
    ("run_id,s_m,x_m,y_m,z_m\n1,0.1,0,0,0\n1,0.0,0,0,0\n", "increase"),
    ("run_id,s_m,x_m,y_m,z_m\n1,0,0,0,0\n2,0,0,0,0\n1,0.1,0,0,0\n", "consecutive"),
    ("run_id,s_m,x_m,y_m,z_m,tip_x,tip_y,tip_z\n1,0,0,0,0,0,0,1\n1,0.1,0,0,0,0,1,0\n", "differs"),
    ("run_id,s_m,x_m,y_m,z_m,tip_x,tip_y,tip_z\n1,0,0,0,0,0,,1\n", "all three"),
    ("run_id,s_m,x_m,y_m,z_m\n1,0,0,x,0\n", "could not convert"),
])
def test_experimental_csv_rejections(tmp_path, text, match):
    (tmp_path / "bad.csv").write_text(text)
    with pytest.raises(ValueError, match=match):
        datasets.read_experimental_csv(tmp_path / "bad.csv")


def test_package_experimental_rejections(tmp_path):
    from crest.io import binary
    runs = binary.read_exp_posdir(datasets.load("uiuc_tdcr").file("runs"))[:2]
    with pytest.raises(ValueError, match="folder name"):
        datasets.package_experimental(runs, tmp_path / "other", "mine", "x")
    shifted = binary.ExperimentalRun(runs[1].run_id, runs[1].s + 1e-3, runs[1].positions, False)
    with pytest.raises(ValueError, match="arclengths differ"):
        datasets.package_experimental([runs[0], shifted], tmp_path / "mine", "mine", "x")
    with pytest.raises(ValueError, match="exactly one group"):
        datasets.package_experimental(runs, tmp_path / "mine2", "mine2", "x", groups={"a": [1]})
