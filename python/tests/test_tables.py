"""CSV tables of the simulated datasets, formats (g) and (h)."""

from dataclasses import astuple

import pytest

from crest.io import binary, tables

from conftest import DATA

C1 = DATA / "sim" / "C1_helical"


def test_certificate_read_write_read(tmp_path):
    rows = tables.read_certificate(C1 / "certificate.csv")
    assert [r.run_id for r in rows] == list(range(1, 61))
    assert all(r.certified for r in rows)
    assert max(r.max_abs_res for r in rows) == 9.68200989603929e-07
    assert [r.run_id for r in rows if r.bistable] == [39, 60]
    assert [r.run_id for r in rows if r.returned == "continuation"] == [14, 49, 57]
    assert [r.run_id for r in rows if r.direct_max_dp_m != r.direct_max_dp_m] == [14, 49, 57]  # NaN
    tables.write_certificate(tmp_path / "c.csv", rows)
    back = tables.read_certificate(tmp_path / "c.csv")
    assert binary.canonical([list(astuple(r)) for r in back]) == binary.canonical([list(astuple(r)) for r in rows])


def test_load_cases_read_write_read(tmp_path):
    cases = tables.read_load_cases(C1 / "loads.csv")
    assert [c.run_id for c in cases] == list(range(1, 61))
    assert all(len(c.tendon_tensions) == 3 and len(c.tip_force) == 3 and c.source is None for c in cases)
    assert cases[0].tendon_tensions[0] == 0.51714942161508703
    assert all(0.0 <= t <= 20.0 for c in cases for t in c.tendon_tensions)
    assert all(-1.5 <= f <= 1.5 for c in cases for f in c.tip_force)
    tables.write_load_cases(tmp_path / "l.csv", cases)
    assert tables.read_load_cases(tmp_path / "l.csv") == cases


def test_load_cases_with_source_and_four_tendons(tmp_path):
    cases = [tables.LoadCase(1, [1.0, 2.0, 3.0, 4.5], [0.1, -0.2, 0.3], "C1_case"),
             tables.LoadCase(2, [0.0, 0.5, 1.0, 1.5], [0.0, 0.0, -1.5], "replacement")]
    tables.write_load_cases(tmp_path / "l.csv", cases)
    assert (tmp_path / "l.csv").read_text().splitlines()[0] == "run_id,F1_N,F2_N,F3_N,F4_N,Ftex_x_N,Ftex_y_N,Ftex_z_N,source"
    assert tables.read_load_cases(tmp_path / "l.csv") == cases


def test_table_errors(tmp_path):
    p = tmp_path / "bad.csv"
    p.write_text("run_id,F2_N,Ftex_x_N,Ftex_y_N,Ftex_z_N\n1,0,0,0,0\n")
    with pytest.raises(tables.TableError, match="F1_N"):
        tables.read_load_cases(p)
    p.write_text((C1 / "certificate.csv").read_text().replace(",direct\n", ",maybe\n", 1))
    with pytest.raises(tables.TableError, match="returned"):
        tables.read_certificate(p)
