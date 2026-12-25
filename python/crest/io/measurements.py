"""Measurement-set files, schema `crest/measurements/v1`.

The same schema is read and written by `crest/io/MeasurementSetIO.h` in C++. Doubles are written by
`json.dumps` (repr, shortest round-trip) and read by `json.loads` (correctly rounded), so a write-read
cycle in either language, or across the two, is bit-identical. Non-finite values are rejected.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Annotated, Dict, List, Literal, Optional, Union

from pydantic import BaseModel, BeforeValidator, ConfigDict, Field, field_validator, model_validator

SCHEMA = "crest/measurements/v1"

PathLike = Union[str, Path]


def _no_text(v):
    if isinstance(v, (str, bool)):
        raise ValueError("expected a number")
    return v


#: A finite double; strings and booleans are rejected, integers are converted exactly.
Num = Annotated[float, BeforeValidator(_no_text), Field(allow_inf_nan=False)]
#: An integer; strings, booleans, and floats are rejected.
Int = Annotated[int, Field(strict=True)]


class _Model(BaseModel):
    model_config = ConfigDict(extra="forbid", populate_by_name=True)


class PoseValue(_Model):
    R: List[List[Num]] = Field(description="rotation matrix, row-major nested list (3 rows of 3)")
    t: List[Num] = Field(description="translation (m)")

    @field_validator("R")
    @classmethod
    def _r(cls, v):
        if len(v) != 3 or any(len(row) != 3 for row in v):
            raise ValueError("R must be 3 rows of 3 numbers")
        return v

    @field_validator("t")
    @classmethod
    def _t(cls, v):
        if len(v) != 3:
            raise ValueError("t must have 3 numbers")
        return v


_VALUE_SIZE = {"position": 3, "strain": 6}
_SIGMA_SIZE = {"position": 3, "pose": 6, "strain": 6}


class Measurement(_Model):
    """One measurement. position: value [x, y, z] (m), sigma [3]; pose: value {R, t}, sigma [6] in
    the Pose3 tangent order [rotation (rad); translation (m)]; strain: value [kx, ky, kz, px, py, pz],
    sigma [6]. Sigmas are noise-model standard deviations after variance inflation."""

    type: Literal["position", "pose", "strain"]
    s: Num = Field(ge=0.0, description="arclength (m), as requested by the scenario")
    value: Union[PoseValue, List[Num]]
    sigma: List[Num]

    @model_validator(mode="after")
    def _sizes(self):
        if self.type == "pose":
            if not isinstance(self.value, PoseValue):
                raise ValueError("pose value must be {R, t}")
        else:
            if not isinstance(self.value, list) or len(self.value) != _VALUE_SIZE[self.type]:
                raise ValueError(f"{self.type} value must have {_VALUE_SIZE[self.type]} numbers")
        if len(self.sigma) != _SIGMA_SIZE[self.type]:
            raise ValueError(f"{self.type} sigma must have {_SIGMA_SIZE[self.type]} numbers")
        if any(x <= 0.0 for x in self.sigma):
            raise ValueError("sigma must be positive")
        return self


class RunMeasurements(_Model):
    run_id: Int
    L: Num = Field(gt=0.0, description="backbone length of the run (m)")
    active_indices: List[Int] = Field(description="estimate-file header metadata")
    measurements: List[Measurement]

    @model_validator(mode="after")
    def _range(self):
        for i, m in enumerate(self.measurements):
            if m.s > self.L:
                raise ValueError(f"measurements[{i}]: arclength {m.s!r} outside [0, L = {self.L!r}]")
        return self


class Rng(_Model):
    mode: Literal["paper", "portable", "none"]
    seed: Optional[Int] = Field(ge=0, le=2**32 - 1)

    @model_validator(mode="after")
    def _seed(self):
        if (self.mode == "none") != (self.seed is None):
            raise ValueError("seed is required for paper and portable mode and absent for none")
        return self


class DatasetRef(_Model):
    name: str
    sha256: Optional[str] = None


class MeasurementSet(_Model):
    schema_: Literal["crest/measurements/v1"] = Field(SCHEMA, alias="schema")
    scenario: str = Field(min_length=1)
    rng: Rng
    validator_nodes: Optional[Int] = Field(default=None, ge=2)
    dataset: Optional[DatasetRef] = None
    generator: Optional[Dict[str, str]] = Field(
        default=None, description="provenance of the values: program, setup, GTSAM, compiler, stdlib, noise")
    runs: List[RunMeasurements]

    @model_validator(mode="after")
    def _unique(self):
        ids = [r.run_id for r in self.runs]
        if len(ids) != len(set(ids)):
            raise ValueError("duplicate run ids")
        return self

    def to_json(self) -> str:
        """Serialize with the key order of the C++ writer, two-space indentation, final newline."""
        return json.dumps(self.model_dump(by_alias=True, mode="python"), indent=2, allow_nan=False) + "\n"


def parse(text: str) -> MeasurementSet:
    return MeasurementSet.model_validate(json.loads(text))


def read(path: PathLike) -> MeasurementSet:
    return parse(Path(path).read_text())


def write(path: PathLike, mset: MeasurementSet) -> None:
    Path(path).write_text(mset.to_json())
