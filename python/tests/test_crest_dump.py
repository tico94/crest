"""Cross-check of the Python readers with crest_dump (C++).

Every shipped binary file, a Python-written fixture of every format, and measurement sets in both
directions. Comparisons are on the
bit patterns of all doubles (binary.canonical).
"""

import json
import os
from pathlib import Path

import numpy as np
import pytest

from crest import datasets
from crest.io import binary, measurements

from _fixtures import all_formats, fmt_of, random_doubles
from conftest import DATA

FORMAT_OF_ROLE = {"gt_batch": "gt_batch", "exp_posdir": "exp_posdir"}


def shipped_binaries():
    out = []
    for ds in datasets.list_datasets(DATA):
        for role, fe in ds.manifest.files.items():
            if fe.format in FORMAT_OF_ROLE:
                out.append(pytest.param(fe.format, ds.path / fe.path, id=f"{ds.name}/{fe.path}"))
    return out


@pytest.mark.parametrize("fmt,path", shipped_binaries())
def test_shipped_files(crest_dump, fmt, path):
    assert binary.canonical(crest_dump(fmt, path)) == binary.canonical(binary.dump_dict(fmt, binary.read(fmt, path)))


def test_every_shipped_binary_is_covered():
    """Guard: the shipped binary formats are those cross-checked above."""
    fmts = {fe.format for ds in datasets.list_datasets(DATA) for fe in ds.manifest.files.values()}
    assert {"gt_batch", "exp_posdir"} <= fmts
    # Text, JSON, and image files (not binary formats of crest_dump).
    assert fmts - {"gt_batch", "exp_posdir"} <= {"certificate_csv", "loads_csv", "robot_yaml", "groups_yaml",
                                                 "generation_json", "png", "hardware_yaml"}


@pytest.mark.parametrize("key", list(all_formats()))
def test_python_written_fixtures(crest_dump, key, tmp_path):
    fmt = fmt_of(key)
    obj = all_formats()[key]
    path = tmp_path / f"{key}.bin"
    path.write_bytes(binary.serialize(fmt, obj))
    assert binary.canonical(crest_dump(fmt, path)) == binary.canonical(binary.dump_dict(fmt, obj))


def test_crest_dump_rejects_wrong_format(crest_dump):
    with pytest.raises(RuntimeError, match=r"\(1\)"):
        crest_dump("exp_posdir", DATA / "sim" / "C1_helical" / "gt.bin")


# --- Measurement sets across languages ----------------------------------------------------------


def _set(rng):
    vals = iter(random_doubles(rng, 4000).tolist())
    runs = []
    for rid in (1, 2):
        L = 0.39999999999999997
        ms = []
        for t, s in (("strain", 0.25 * L), ("pose", L), ("position", 0.2 * L)):
            if t == "pose":
                value = {"R": [[next(vals) for _ in range(3)] for _ in range(3)], "t": [next(vals) for _ in range(3)]}
            else:
                value = [next(vals) for _ in range(6 if t == "strain" else 3)]
            sigma = [abs(next(vals)) + 1e-300 for _ in range(3 if t == "position" else 6)]
            ms.append({"type": t, "s": s, "value": value, "sigma": sigma})
        runs.append({"run_id": rid, "L": L, "active_indices": [2, 5, 7, 10], "measurements": ms})
    return measurements.MeasurementSet.model_validate(
        {"schema": "crest/measurements/v1", "scenario": "cross", "rng": {"mode": "paper", "seed": 42},
         "validator_nodes": 11, "dataset": {"name": "C1_helical", "sha256": "0" * 64}, "runs": runs})


@pytest.mark.parametrize("seed", range(5))
def test_measurement_sets_python_to_cpp(crest_dump, tmp_path, seed):
    mset = _set(np.random.default_rng(seed))
    p = tmp_path / "m.json"
    measurements.write(p, mset)
    cpp = crest_dump("measurements", p)["content"]
    # C++ read the Python-written file; its canonical re-serialization parses to the same doubles.
    assert binary.canonical(cpp) == binary.canonical(mset.model_dump(by_alias=True))
    # And the C++ serialization reads back in Python to the same set.
    q = tmp_path / "cpp.json"
    q.write_text(json.dumps(cpp))
    assert binary.canonical(measurements.read(q).model_dump(by_alias=True)) == binary.canonical(
        mset.model_dump(by_alias=True))
