"""Measurement-set schema crest/measurements/v1 in Python."""

import copy
import json

import numpy as np
import pytest
from pydantic import ValidationError

from crest.io import binary, measurements

from _fixtures import random_doubles


def base():
    return {
        "schema": "crest/measurements/v1",
        "scenario": "S2_strain_pose",
        "rng": {"mode": "paper", "seed": 42},
        "validator_nodes": 11,
        "dataset": {"name": "C1_helical", "sha256": "58ea82da23730417e35d641c0ed431e49e4c241ee7bbbfb18cc8a68c960a32f0"},
        "runs": [{
            "run_id": 1, "L": 0.39999999999999997, "active_indices": [2, 5, 7, 10],
            "measurements": [
                {"type": "strain", "s": 0.09999999999999999, "value": [0.1, 0.2, 0.3, 0.0, 0.0, 1.0],
                 "sigma": [0.15811388300841897] * 6},
                {"type": "pose", "s": 0.39999999999999997,
                 "value": {"R": [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], "t": [0.0, 0.0, 0.4]},
                 "sigma": [0.0316227766016838] * 3 + [0.0031622776601683794] * 3},
                {"type": "position", "s": 0.08, "value": [0.0, 0.01, 0.08], "sigma": [0.0031622776601683794] * 3},
            ]}],
    }


def test_round_trip_bit_identical(tmp_path):
    rng = np.random.default_rng(3)
    for _ in range(20):
        d = base()
        vals = iter(random_doubles(rng, 64).tolist())
        for m in d["runs"][0]["measurements"]:
            if m["type"] == "pose":
                m["value"] = {"R": [[next(vals) for _ in range(3)] for _ in range(3)], "t": [next(vals) for _ in range(3)]}
            else:
                m["value"] = [next(vals) for _ in m["value"]]
        mset = measurements.MeasurementSet.model_validate(d)
        p = tmp_path / "m.json"
        measurements.write(p, mset)
        back = measurements.read(p)
        assert binary.canonical(back.model_dump(by_alias=True)) == binary.canonical(mset.model_dump(by_alias=True))
        assert back.to_json() == mset.to_json()


def test_key_order_matches_cpp_writer():
    text = measurements.MeasurementSet.model_validate(base()).to_json()
    assert list(json.loads(text)) == ["schema", "scenario", "rng", "validator_nodes", "dataset", "generator", "runs"]
    assert list(json.loads(text)["runs"][0]["measurements"][0]) == ["type", "s", "value", "sigma"]


@pytest.mark.parametrize("mutate", [
    lambda d: d.update(schema="crest/measurements/v2"),
    lambda d: d["runs"][0]["measurements"][0].update(type="angle"),
    lambda d: d["runs"][0]["measurements"][0].update(s=0.4000000000000001),
    lambda d: d["runs"][0]["measurements"][0].update(s=-1e-12),
    lambda d: d["runs"][0]["measurements"][1]["sigma"].__setitem__(0, 0.0),
    lambda d: d["runs"][0]["measurements"][2]["value"].pop(),
    lambda d: d["runs"][0]["measurements"][2]["value"].__setitem__(0, float("nan")),
    lambda d: d["runs"][0]["measurements"][2]["value"].__setitem__(0, "0.1"),
    lambda d: d["runs"][0].update(run_id=1.0),
    lambda d: d["runs"].append(copy.deepcopy(d["runs"][0])),
    lambda d: d.update(rng={"mode": "none", "seed": 42}),
    lambda d: d.update(rng={"mode": "paper", "seed": 2**32}),
    lambda d: d.update(extra=1),
])
def test_rejections(mutate):
    d = base()
    mutate(d)
    with pytest.raises(ValidationError):
        measurements.MeasurementSet.model_validate(d)


def test_experimental_set_without_rng():
    d = base()
    d["rng"] = {"mode": "none", "seed": None}
    assert measurements.MeasurementSet.model_validate(d).rng.seed is None
