"""Readers and writers of the binary data formats."""

import struct

import numpy as np
import pytest

from crest.io import binary

from _fixtures import all_formats, fmt_of
from conftest import DATA

GT = DATA / "sim" / "C1_helical" / "gt.bin"
EXP = DATA / "exp" / "uiuc_tdcr" / "runs.bin"


def test_shipped_gt_round_trip_and_content():
    data = GT.read_bytes()
    runs = binary.parse_gt_batch(data)
    assert binary.serialize_gt_batch(runs) == data
    assert [r.run_id for r in runs] == list(range(1, 61))
    assert {len(r.records) for r in runs} == {361}
    r = runs[0].records
    assert r.s[0] == 0.0 and r.s[-1] == 0.39999999999999997
    # rotations are orthonormal and the strain at the base is finite
    R = r.rotations
    assert np.abs(np.einsum("nij,nkj->nik", R, R) - np.eye(3)).max() < 1e-9
    assert np.isfinite(r.strain).all()


def test_shipped_gt_matches_struct_decoding():
    """Independent decoding with struct, record by record, for the first and last run."""
    data = GT.read_bytes()
    runs = binary.parse_gt_batch(data)
    (n_runs,) = struct.unpack_from("<i", data, 0)
    assert n_runs == 60
    rid, n = struct.unpack_from("<ii", data, 4)
    vals = struct.unpack_from("<19d", data, 12)
    rec = runs[0].records.data[0]
    assert (rid, n) == (1, 361)
    assert [rec["s"], *rec["p"], *rec["R"], *rec["strain"]] == list(vals)
    last = struct.unpack_from("<19d", data, len(data) - 152)
    rec = runs[-1].records.data[-1]
    assert [rec["s"], *rec["p"], *rec["R"], *rec["strain"]] == list(last)


def test_rotation_storage_is_column_major():
    data = GT.read_bytes()
    raw = struct.unpack_from("<19d", data, 12 + 152 * 200)
    R = binary.parse_gt_batch(data)[0].records.rotations[200]
    assert R[1, 0] == raw[4 + 1] and R[0, 1] == raw[4 + 3]


def test_shipped_experimental_round_trip_and_content():
    data = EXP.read_bytes()
    runs = binary.parse_exp_posdir(data)
    assert binary.serialize_exp_posdir(runs) == data
    assert [r.run_id for r in runs] == list(range(1, 21))
    assert [r.run_id for r in runs if r.has_tip_direction] == [1, 3, 4, 5, 6, 8, 9, 10, 11, 13, 14, 15]
    for r in runs:
        assert r.positions.shape == (11, 3)
        if r.has_tip_direction:
            assert abs(np.linalg.norm(r.tip_direction) - 1.0) < 1e-15
        else:
            assert (r.tip_direction == 0).all()


@pytest.mark.parametrize("key", list(all_formats()))
def test_writer_reader_round_trip(key, tmp_path):
    fmt = fmt_of(key)
    obj = all_formats()[key]
    path = tmp_path / f"{key}.bin"
    data = binary.serialize(fmt, obj)
    path.write_bytes(data)
    back = binary.read(fmt, path)
    assert binary.serialize(fmt, back) == data
    assert binary.canonical(binary.dump_dict(fmt, back)) == binary.canonical(binary.dump_dict(fmt, obj))


def test_performance_layouts():
    f = all_formats()
    assert len(binary.serialize_performance(f["performance"])) == 240
    exp = binary.parse_performance(binary.serialize_performance(f["performance_exp"]))
    assert exp.entry_bytes == 120 and exp.per_run.shape == (2, 3) and np.isnan(exp.per_run[1, 2])
    old = binary.parse_performance(binary.serialize_performance(f["performance_116"]))
    assert old.entry_bytes == 116 and old.entries[0].N_measurements is None
    assert np.isnan(binary.parse_performance(binary.serialize_performance(f["performance"])).entries[0]["avg_rot_err"])


def test_size_errors():
    data = GT.read_bytes()
    with pytest.raises(binary.FormatError, match="truncated"):
        binary.parse_gt_batch(data[:-1])
    with pytest.raises(binary.FormatError, match="trailing"):
        binary.parse_gt_batch(data + b"\0")
    with pytest.raises(binary.FormatError):
        binary.parse_exp_posdir(data)
    with pytest.raises(binary.FormatError):
        binary.parse_gt_batch(EXP.read_bytes())
    with pytest.raises(binary.FormatError, match="matches none"):
        binary.parse_performance(b"\0" * 121)


def test_experimental_placeholders_are_checked():
    """A GT batch (non-placeholder rotations and strains) is rejected as format (c)."""
    with pytest.raises(binary.FormatError, match="placeholder"):
        binary.parse_exp_positions(GT.read_bytes())
