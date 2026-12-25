"""Measurement synthesis from Python.

- `request_from_scenario` resolves a scenario (schema `crest/scenario/v1`, the presets in
  `configs/scenarios/`) and a dataset into a synthesis request (`crest/synthesis/v1`), the input
  of `crest_synthesize`.
- `run_synthesize` calls `crest_synthesize` and returns the measurement set.
- `PortableReference` is an independent Python implementation of the portable RNG mode
  (portable-v1), used to publish and check its test vectors.

The noise values themselves are always produced by the C++ application.
"""

from __future__ import annotations

import json
import math
import os
import subprocess
import tempfile
from decimal import Decimal
from pathlib import Path
from typing import Annotated, Dict, List, Literal, Optional, Sequence, Union

import yaml
from pydantic import BaseModel, ConfigDict, Field, model_validator

from crest import datasets
from crest.io import measurements

REQUEST_SCHEMA = "crest/synthesis/v1"
SCENARIO_SCHEMA = "crest/scenario/v1"

PathLike = Union[str, Path]
Pos = Annotated[float, Field(gt=0.0, allow_inf_nan=False)]


class _Model(BaseModel):
    model_config = ConfigDict(extra="forbid", populate_by_name=True)


class Sensor(_Model):
    type: Literal["position", "pose", "strain"]
    s: List[Annotated[float, Field(allow_inf_nan=False)]] = Field(min_length=1)
    s_unit: Literal["fraction", "m"] = "fraction"


class Noise(_Model):
    position: Pos = 1.0e-3                 # m ([Ticozzi2026, Sec. IV-A])
    rotation: Pos = 1.0e-2                 # rad
    strain: List[Pos] = Field(default_factory=lambda: [0.05] * 6)

    @model_validator(mode="after")
    def _six(self):
        if len(self.strain) != 6:
            raise ValueError("strain needs 6 values")
        return self


class NoiseModel(_Model):
    variance_inflation: Pos = 10.0         # Sigma = 10 sigma^2 ([Ticozzi2026, Sec. IV-B])
    scale: Pos = 1.0                       # c of [Ticozzi2026, Sec. IV-E] (position and rotation sigmas)
    position: Optional[Pos] = None         # experimental: sigma of the position noise model (m)


class Rng(_Model):
    mode: Literal["paper", "portable"] = "portable"
    seed: Annotated[int, Field(ge=0, le=2**32 - 1, strict=True)] = 42
    position_draw_order: Optional[str] = None  # paper mode only; default "xyz" (docs/measurements.md)


class Scenario(_Model):
    schema_: Literal["crest/scenario/v1"] = Field(alias="schema")
    name: str
    description: Optional[str] = None
    applies_to: Literal["simulated", "experimental"]
    sensors: Optional[List[Sensor]] = None
    active_disks: Optional[List[Annotated[int, Field(ge=0, strict=True)]]] = None
    noise: Optional[Noise] = None
    noise_model: NoiseModel = Field(default_factory=NoiseModel)
    rng: Optional[Rng] = None

    @model_validator(mode="after")
    def _kind(self):
        if self.applies_to == "simulated":
            if not self.sensors or self.active_disks is not None:
                raise ValueError("simulated scenarios need sensors and no active_disks")
        else:
            if not self.active_disks or self.sensors is not None or self.rng is not None:
                raise ValueError("experimental scenarios need active_disks, and no sensors or rng")
            if self.noise_model.position is None:
                raise ValueError("experimental scenarios need noise_model.position")
        return self


def load_scenario(path: PathLike) -> Scenario:
    with open(path) as f:
        return Scenario.model_validate(yaml.safe_load(f))


def scaled(sigma: float, c: float) -> float:
    """The double nearest to the exact decimal product c * sigma (0.25 and 1e-3 give 0.00025), as
    in the noise sweep of [Ticozzi2026, Sec. IV-E]."""
    return float(Decimal(repr(float(c))) * Decimal(repr(float(sigma))))


def request_from_scenario(scenario: Scenario, dataset: datasets.Dataset, nodes: int = 11,
                          runs: Optional[Sequence[int]] = None, position_draw_order: Optional[str] = None,
                          scenario_name: Optional[str] = None) -> dict:
    """The synthesis request for a scenario applied to a dataset with `nodes` estimation nodes.

    The dataset path is absolute; its SHA-256 is taken from the manifest (verify the dataset with
    crest.datasets.verify first)."""
    exp = scenario.applies_to == "experimental"
    if exp != (dataset.manifest.kind == "experimental"):
        raise ValueError(f"scenario {scenario.name} applies to {scenario.applies_to} data, "
                         f"dataset {dataset.name} is {dataset.manifest.kind}")
    role = "runs" if exp else "gt"
    fe = dataset.manifest.files[role]
    req: Dict[str, object] = {
        "schema": REQUEST_SCHEMA,
        "scenario": scenario_name or scenario.name,
        "data": {"mode": scenario.applies_to, "name": dataset.name, "path": str((dataset.path / fe.path).resolve()),
                 "sha256": fe.sha256, "runs": list(runs) if runs is not None else None},
        "nodes": int(nodes),
    }
    nm = scenario.noise_model
    if exp:
        req["active_disks"] = list(scenario.active_disks)
        req["noise"] = {"position": nm.position}
        req["variance_inflation"] = nm.variance_inflation
        req["rng"] = {"mode": "none", "seed": None}
    else:
        noise = scenario.noise or Noise()
        rng = scenario.rng or Rng()
        req["sensors"] = [s.model_dump() for s in scenario.sensors]
        req["noise"] = {"position": scaled(noise.position, nm.scale), "rotation": scaled(noise.rotation, nm.scale),
                        "strain": list(noise.strain)}
        req["variance_inflation"] = nm.variance_inflation
        r: Dict[str, object] = {"mode": rng.mode, "seed": rng.seed}
        order = position_draw_order or rng.position_draw_order
        if rng.mode == "paper":
            r["position_draw_order"] = order or "xyz"
        elif order:
            raise ValueError("position_draw_order applies to paper mode only")
        req["rng"] = r
    return req


def bin_dir() -> Path:
    """`$CREST_BIN_DIR`, else build/conda/bin of the repository."""
    return Path(os.environ.get("CREST_BIN_DIR", Path(__file__).resolve().parents[2] / "build" / "conda" / "bin"))


def run_synthesize(request: dict, out: PathLike, checks: Sequence[str] = (), exe: Optional[PathLike] = None) -> str:
    """Write `request` to a temporary file, run crest_synthesize, return its standard output."""
    exe = Path(exe) if exe else bin_dir() / "crest_synthesize"
    with tempfile.NamedTemporaryFile("w", suffix=".json", delete=False) as f:
        json.dump(request, f, indent=1)
        req_path = f.name
    try:
        cmd = [str(exe), req_path, "-o", str(out)]
        for c in checks:
            cmd += ["--check", c]
        p = subprocess.run(cmd, capture_output=True, text=True)
        if p.returncode != 0:
            raise RuntimeError(f"crest_synthesize failed ({p.returncode}): {p.stderr.strip()}")
        return p.stdout
    finally:
        os.unlink(req_path)


def synthesize(scenario: Scenario, dataset: datasets.Dataset, out: PathLike, **kw) -> measurements.MeasurementSet:
    run_synthesize(request_from_scenario(scenario, dataset, **kw), out)
    return measurements.read(out)


# ------------------------------------------------------------------------------------------------
# Portable RNG mode, reference implementation (portable-v1; crest/synth/PortableRng.h)
# ------------------------------------------------------------------------------------------------

TWO_PI = 6.283185307179586


class MT19937:
    """The 32-bit Mersenne Twister as specified by the C++ standard for std::mt19937."""

    def __init__(self, seed: int):
        self.mt = [0] * 624
        self.mt[0] = seed & 0xFFFFFFFF
        for i in range(1, 624):
            prev = self.mt[i - 1]
            self.mt[i] = (1812433253 * (prev ^ (prev >> 30)) + i) & 0xFFFFFFFF
        self.index = 624

    def _twist(self) -> None:
        mt = self.mt
        for i in range(624):
            y = (mt[i] & 0x80000000) | (mt[(i + 1) % 624] & 0x7FFFFFFF)
            mt[i] = mt[(i + 397) % 624] ^ (y >> 1) ^ (0x9908B0DF if y & 1 else 0)
        self.index = 0

    def __call__(self) -> int:
        if self.index >= 624:
            self._twist()
        y = self.mt[self.index]
        self.index += 1
        y ^= y >> 11
        y ^= (y << 7) & 0x9D2C5680
        y ^= (y << 15) & 0xEFC60000
        y ^= y >> 18
        return y & 0xFFFFFFFF


def portable_uniform(a: int, b: int) -> float:
    """((a >> 6) * 2^26 + (b >> 6) + 0.5) * 2^-52, exact, in (0, 1)."""
    return ((a >> 6) * 67108864.0 + (b >> 6) + 0.5) * (1.0 / 4503599627370496.0)


class PortableReference:
    """Stream of portable-v1 normals: Box-Muller on 52-bit cell-midpoint uniforms of std::mt19937 words."""

    def __init__(self, seed: int):
        self.gen = MT19937(seed)
        self.spare: Optional[float] = None
        self.words: List[int] = []
        self.uniforms: List[float] = []

    def uniform(self) -> float:
        a, b = self.gen(), self.gen()
        self.words += [a, b]
        u = portable_uniform(a, b)
        self.uniforms.append(u)
        return u

    def next(self) -> float:
        if self.spare is not None:
            z, self.spare = self.spare, None
            return z
        u1, u2 = self.uniform(), self.uniform()
        r = math.sqrt(-2.0 * math.log(u1))
        theta = TWO_PI * u2
        self.spare = r * math.sin(theta)
        return r * math.cos(theta)


def portable_vectors(seed: int = 42, n: int = 1000) -> dict:
    """Test vectors of portable-v1: the first n normals for `seed`, with the raw words and uniforms
    they consumed."""
    ref = PortableReference(seed)
    normals = [ref.next() for _ in range(n)]
    return {"algorithm": "portable-v1", "seed": seed, "words": ref.words, "uniforms": ref.uniforms,
            "normals": normals}
