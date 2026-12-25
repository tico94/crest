"""Readers and writers of the binary data formats (docs/data_formats.md).

All formats are little-endian with int32 (4 bytes) and IEEE 754 double (8 bytes) fields and no
padding; `docs/data_formats.md` gives the byte layouts. The readers check the file size exactly
(the declared counts must consume every byte) and keep every stored double unchanged, so that
writing what was read reproduces the file byte for byte. They mirror the C++ readers of
`crest/io/FileFormats.h`, and `dump_dict` produces the JSON of `crest_dump` for the cross-check
tests.

Formats:
    (a) simulated GT batch          read_gt_batch / write_gt_batch
    (b) single-run GT               read_gt_single / write_gt_single
    (c) experimental positions      read_exp_positions / write_exp_positions
    (d) experimental positions with tip direction
                                    read_exp_posdir / write_exp_posdir
    (e) estimate file               read_estimate / write_estimate
    (f) performance file            read_performance / write_performance

Experimental files (c, d) store identity rotations and [0, 0, 0, 0, 0, 1] strains as placeholders. Their readers check the placeholders and expose positions (and tip directions) only; their
writers write the placeholders back.
"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional, Sequence, Union

import numpy as np

PathLike = Union[str, Path]

#: One 152-byte record: s, p[3], R[9] (column-major), strain[6] (GT: [u; v]; estimate: [k; p]).
RECORD_DTYPE = np.dtype([("s", "<f8"), ("p", "<f8", (3,)), ("R", "<f8", (9,)), ("strain", "<f8", (6,))])
assert RECORD_DTYPE.itemsize == 152

#: Names of the 14 doubles of a performance entry, in file order.
PERFORMANCE_FIELDS = (
    "avg_pos_err", "std_pos_err", "max_pos_err",
    "avg_rot_err", "std_rot_err", "max_rot_err",
    "avg_est_time", "std_est_time", "avg_qry_time", "std_qry_time",
    "avg_total_time", "std_total_time", "avg_iters", "std_iters",
)

#: Names of the three doubles per run appended by the experimental programs.
PER_RUN_FIELDS = ("avg_pos_err_pct", "iterations", "tip_rot_err_deg")

_IDENTITY_COLMAJOR = np.array([1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0])
_XI_STAR = np.array([0.0, 0, 0, 0, 0, 1.0])


class FormatError(ValueError):
    """A file does not match its declared format."""


# --------------------------------------------------------------------------------------------
# Data types
# --------------------------------------------------------------------------------------------


def _empty_records(n: int = 0) -> np.ndarray:
    return np.zeros(n, dtype=RECORD_DTYPE)


@dataclass
class Records:
    """Samples of one run as a structured array of RECORD_DTYPE (raw stored values)."""

    data: np.ndarray = field(default_factory=_empty_records)

    def __len__(self) -> int:
        return len(self.data)

    @property
    def s(self) -> np.ndarray:
        """Arclengths (m), shape (N,)."""
        return self.data["s"]

    @property
    def positions(self) -> np.ndarray:
        """Positions in the base frame (m), shape (N, 3)."""
        return self.data["p"]

    @property
    def rotations(self) -> np.ndarray:
        """Rotation matrices, shape (N, 3, 3), from the column-major storage."""
        return self.data["R"].reshape(-1, 3, 3).transpose(0, 2, 1)

    @property
    def strain(self) -> np.ndarray:
        """Strains [k; p] = [kx, ky, kz, px, py, pz], shape (N, 6)."""
        return self.data["strain"]

    @staticmethod
    def from_arrays(s, positions, rotations, strain) -> "Records":
        """Build records from (N,), (N,3), (N,3,3), (N,6) arrays."""
        s = np.asarray(s, dtype=float)
        out = _empty_records(len(s))
        out["s"] = s
        out["p"] = np.asarray(positions, dtype=float)
        out["R"] = np.asarray(rotations, dtype=float).transpose(0, 2, 1).reshape(-1, 9)
        out["strain"] = np.asarray(strain, dtype=float)
        return Records(out)


@dataclass
class GtRun:
    """One run of format (a) or (b)."""

    run_id: int
    records: Records


@dataclass
class ExperimentalRun:
    """One experimental run of format (c) or (d): disk arclengths and triangulated positions.

    `has_tip_direction` is None for format (c). `tip_direction` holds the stored values (unit
    tip-axis direction in the base frame, proximal to distal; zeros when the flag is false).
    """

    run_id: int
    s: np.ndarray
    positions: np.ndarray
    has_tip_direction: Optional[bool] = None
    tip_direction: np.ndarray = field(default_factory=lambda: np.zeros(3))


@dataclass
class EstimateRun:
    """One run of format (e)."""

    run_id: int
    active_indices: list
    records: Records


@dataclass
class PerformanceEntry:
    """One entry of format (f). N_measurements is None in the 116-byte layout."""

    N_nodes: int
    N_measurements: Optional[int]
    values: np.ndarray  # 14 doubles, PERFORMANCE_FIELDS order

    def __getitem__(self, name: str) -> float:
        return float(self.values[PERFORMANCE_FIELDS.index(name)])


@dataclass
class PerformanceFile:
    """Format (f): entries plus, for the experimental programs, the per-run block."""

    entry_bytes: int
    entries: list
    per_run: Optional[np.ndarray] = None  # shape (n_runs, 3), PER_RUN_FIELDS order


# --------------------------------------------------------------------------------------------
# Byte-level helpers
# --------------------------------------------------------------------------------------------


class _Cursor:
    def __init__(self, data: bytes, what: str):
        self.data = bytes(data)
        self.pos = 0
        self.what = what

    def remaining(self) -> int:
        return len(self.data) - self.pos

    def _need(self, n: int, item: str) -> None:
        if self.remaining() < n:
            raise FormatError(f"{self.what}: truncated file: cannot read {item} at byte {self.pos} of {len(self.data)}")

    def int32(self, item: str) -> int:
        self._need(4, item)
        (v,) = struct.unpack_from("<i", self.data, self.pos)
        self.pos += 4
        return v

    def count(self, item: str) -> int:
        v = self.int32(item)
        if v < 0:
            raise FormatError(f"{self.what}: negative {item} ({v}) at byte {self.pos - 4}")
        return v

    def doubles(self, n: int, item: str) -> np.ndarray:
        self._need(8 * n, item)
        out = np.frombuffer(self.data, dtype="<f8", count=n, offset=self.pos).astype(float)
        self.pos += 8 * n
        return out

    def records(self, n: int) -> Records:
        if n > self.remaining() // RECORD_DTYPE.itemsize:
            raise FormatError(f"{self.what}: truncated file: {n} records declared at byte {self.pos}, "
                              f"{self.remaining()} bytes left")
        out = np.frombuffer(self.data, dtype=RECORD_DTYPE, count=n, offset=self.pos).copy()
        self.pos += n * RECORD_DTYPE.itemsize
        return Records(out)

    def end(self) -> None:
        if self.pos != len(self.data):
            raise FormatError(f"{self.what}: {len(self.data) - self.pos} trailing bytes after the declared "
                              f"content (byte {self.pos} of {len(self.data)})")


def _i32(v: int) -> bytes:
    return struct.pack("<i", int(v))


def _f64(values) -> bytes:
    return np.asarray(values, dtype="<f8").tobytes()


def _records_bytes(records: Records) -> bytes:
    return np.ascontiguousarray(records.data, dtype=RECORD_DTYPE).tobytes()


def _read(path: PathLike) -> bytes:
    return Path(path).read_bytes()


def _write(path: PathLike, data: bytes) -> None:
    Path(path).write_bytes(data)


def _check_placeholders(records: Records, run_id: int, what: str) -> None:
    if not (records.data["R"] == _IDENTITY_COLMAJOR).all():
        raise FormatError(f"{what}: run {run_id}: rotation is not the identity placeholder")
    if not (records.data["strain"] == _XI_STAR).all():
        raise FormatError(f"{what}: run {run_id}: strain is not the [0,0,0,0,0,1] placeholder")


def _placeholder_records(s: np.ndarray, positions: np.ndarray) -> Records:
    out = _empty_records(len(s))
    out["s"] = s
    out["p"] = positions
    out["R"] = _IDENTITY_COLMAJOR
    out["strain"] = _XI_STAR
    return Records(out)


# --------------------------------------------------------------------------------------------
# (a), (b): ground truth
# --------------------------------------------------------------------------------------------


def _parse_gt_layout(data: bytes, what: str) -> list:
    c = _Cursor(data, what)
    runs = []
    for _ in range(c.count("n_runs")):
        run_id = c.int32("run_id")
        runs.append(GtRun(run_id, c.records(c.count("n_nodes"))))
    c.end()
    return runs


def parse_gt_batch(data: bytes) -> list:
    """Format (a): int32 n_runs; per run int32 run_id, int32 n_nodes, n_nodes records."""
    return _parse_gt_layout(data, "GT batch (format a)")


def serialize_gt_batch(runs: Sequence[GtRun]) -> bytes:
    parts = [_i32(len(runs))]
    for r in runs:
        parts += [_i32(r.run_id), _i32(len(r.records)), _records_bytes(r.records)]
    return b"".join(parts)


def read_gt_batch(path: PathLike) -> list:
    return parse_gt_batch(_read(path))


def write_gt_batch(path: PathLike, runs: Sequence[GtRun]) -> None:
    _write(path, serialize_gt_batch(runs))


def parse_gt_single(data: bytes) -> Records:
    """Format (b): int32 n_nodes followed by n_nodes records."""
    c = _Cursor(data, "single-run GT (format b)")
    recs = c.records(c.count("n_nodes"))
    c.end()
    return recs


def serialize_gt_single(records: Records) -> bytes:
    return _i32(len(records)) + _records_bytes(records)


def read_gt_single(path: PathLike) -> Records:
    return parse_gt_single(_read(path))


def write_gt_single(path: PathLike, records: Records) -> None:
    _write(path, serialize_gt_single(records))


# --------------------------------------------------------------------------------------------
# (c), (d): experimental data
# --------------------------------------------------------------------------------------------


def parse_exp_positions(data: bytes) -> list:
    """Format (c): layout (a) with placeholder rotations and strains."""
    what = "experimental positions (format c)"
    out = []
    for r in _parse_gt_layout(data, what):
        _check_placeholders(r.records, r.run_id, what)
        out.append(ExperimentalRun(r.run_id, r.records.s.copy(), r.records.positions.copy(), None))
    return out


def serialize_exp_positions(runs: Sequence[ExperimentalRun]) -> bytes:
    return serialize_gt_batch([GtRun(r.run_id, _placeholder_records(r.s, r.positions)) for r in runs])


def read_exp_positions(path: PathLike) -> list:
    return parse_exp_positions(_read(path))


def write_exp_positions(path: PathLike, runs: Sequence[ExperimentalRun]) -> None:
    _write(path, serialize_exp_positions(runs))


def parse_exp_posdir(data: bytes) -> list:
    """Format (d): per run the block of (a), int32 has_tip_direction (0 or 1), double d[3]."""
    what = "experimental positions with tip direction (format d)"
    c = _Cursor(data, what)
    out = []
    for _ in range(c.count("n_runs")):
        run_id = c.int32("run_id")
        recs = c.records(c.count("n_nodes"))
        flag = c.int32("has_tip_direction")
        if flag not in (0, 1):
            raise FormatError(f"{what}: invalid tip-direction flag {flag} in run {run_id} "
                              "(is this a position-only file?)")
        d = c.doubles(3, "tip direction")
        _check_placeholders(recs, run_id, what)
        out.append(ExperimentalRun(run_id, recs.s.copy(), recs.positions.copy(), bool(flag), d))
    c.end()
    return out


def serialize_exp_posdir(runs: Sequence[ExperimentalRun]) -> bytes:
    parts = [_i32(len(runs))]
    for r in runs:
        if r.has_tip_direction is None:
            raise ValueError(f"run {r.run_id}: format (d) needs has_tip_direction")
        parts += [_i32(r.run_id), _i32(len(r.s)), _records_bytes(_placeholder_records(r.s, r.positions)),
                  _i32(1 if r.has_tip_direction else 0), _f64(r.tip_direction)]
    return b"".join(parts)


def read_exp_posdir(path: PathLike) -> list:
    return parse_exp_posdir(_read(path))


def write_exp_posdir(path: PathLike, runs: Sequence[ExperimentalRun]) -> None:
    _write(path, serialize_exp_posdir(runs))


# --------------------------------------------------------------------------------------------
# (e): estimates
# --------------------------------------------------------------------------------------------


def parse_estimate(data: bytes) -> list:
    """Format (e): int32 n_runs; per run run_id, n_nodes, n_active, active[n_active], records."""
    what = "estimate file (format e)"
    c = _Cursor(data, what)
    out = []
    for _ in range(c.count("n_runs")):
        run_id = c.int32("run_id")
        n_nodes = c.count("n_nodes")
        n_active = c.count("n_active")
        if n_active > c.remaining() // 4:
            raise FormatError(f"{what}: truncated active-index list in run {run_id}")
        active = [c.int32("active index") for _ in range(n_active)]
        out.append(EstimateRun(run_id, active, c.records(n_nodes)))
    c.end()
    return out


def serialize_estimate(runs: Sequence[EstimateRun]) -> bytes:
    parts = [_i32(len(runs))]
    for r in runs:
        parts += [_i32(r.run_id), _i32(len(r.records)), _i32(len(r.active_indices))]
        parts += [_i32(a) for a in r.active_indices]
        parts.append(_records_bytes(r.records))
    return b"".join(parts)


def read_estimate(path: PathLike) -> list:
    return parse_estimate(_read(path))


def write_estimate(path: PathLike, runs: Sequence[EstimateRun]) -> None:
    _write(path, serialize_estimate(runs))


# --------------------------------------------------------------------------------------------
# (f): performance files
# --------------------------------------------------------------------------------------------

_ENTRY = 120
_ENTRY_116 = 116
_PER_RUN = 24


def parse_performance(data: bytes) -> PerformanceFile:
    """Format (f), with the layout rule of FileFormats.h: a multiple of 120 bytes gives 120-byte
    entries; otherwise the smallest k >= 1 with k entries, int32 n_runs, and n_runs * 24 bytes
    filling the file gives an experimental file; otherwise a multiple of 116 bytes gives the
    116-byte layout; anything else is an error."""
    n = len(data)

    def entries(c: _Cursor, count: int, with_meas: bool) -> list:
        out = []
        for _ in range(count):
            n_nodes = c.int32("N_nodes")
            n_meas = c.int32("N_measurements") if with_meas else None
            out.append(PerformanceEntry(n_nodes, n_meas, c.doubles(14, "performance values")))
        return out

    what = "performance file (format f)"
    if n % _ENTRY == 0:
        c = _Cursor(data, what)
        f = PerformanceFile(120, entries(c, n // _ENTRY, True))
        c.end()
        return f
    k = 1
    while k * _ENTRY + 4 <= n:
        (n_runs,) = struct.unpack_from("<i", data, k * _ENTRY)
        if n_runs >= 0 and k * _ENTRY + 4 + n_runs * _PER_RUN == n:
            c = _Cursor(data, what)
            ents = entries(c, k, True)
            c.int32("n_runs")
            per_run = c.doubles(3 * n_runs, "per-run block").reshape(n_runs, 3)
            c.end()
            return PerformanceFile(120, ents, per_run)
        k += 1
    if n % _ENTRY_116 == 0:
        c = _Cursor(data, what)
        f = PerformanceFile(116, entries(c, n // _ENTRY_116, False))
        c.end()
        return f
    raise FormatError(f"{what}: size {n} matches none of the layouts (120-byte entries, 120-byte entries "
                      "with a per-run block, 116-byte entries)")


def serialize_performance(f: PerformanceFile) -> bytes:
    if f.entry_bytes not in (120, 116):
        raise ValueError("entry_bytes must be 120 or 116")
    if f.entry_bytes == 116 and f.per_run is not None:
        raise ValueError("a per-run block requires 120-byte entries")
    parts = []
    for e in f.entries:
        parts.append(_i32(e.N_nodes))
        if f.entry_bytes == 120:
            if e.N_measurements is None:
                raise ValueError("120-byte entry without N_measurements")
            parts.append(_i32(e.N_measurements))
        elif e.N_measurements is not None:
            raise ValueError("116-byte entry with N_measurements")
        values = np.asarray(e.values, dtype=float)
        if values.shape != (14,):
            raise ValueError("a performance entry has 14 values")
        parts.append(_f64(values))
    if f.per_run is not None:
        pr = np.asarray(f.per_run, dtype=float).reshape(-1, 3)
        parts += [_i32(len(pr)), _f64(pr.reshape(-1))]
    return b"".join(parts)


def read_performance(path: PathLike) -> PerformanceFile:
    return parse_performance(_read(path))


def write_performance(path: PathLike, f: PerformanceFile) -> None:
    _write(path, serialize_performance(f))


# --------------------------------------------------------------------------------------------
# crest_dump JSON
# --------------------------------------------------------------------------------------------

FORMATS = ("gt_batch", "gt_single", "exp_positions", "exp_posdir", "estimate", "performance")

_READERS = {
    "gt_batch": read_gt_batch,
    "gt_single": read_gt_single,
    "exp_positions": read_exp_positions,
    "exp_posdir": read_exp_posdir,
    "estimate": read_estimate,
    "performance": read_performance,
}

_SERIALIZERS = {
    "gt_batch": serialize_gt_batch,
    "gt_single": serialize_gt_single,
    "exp_positions": serialize_exp_positions,
    "exp_posdir": serialize_exp_posdir,
    "estimate": serialize_estimate,
    "performance": serialize_performance,
}


def read(fmt: str, path: PathLike):
    """Read a file of the named format."""
    try:
        return _READERS[fmt](path)
    except KeyError:
        raise ValueError(f"unknown format {fmt!r} ({', '.join(FORMATS)})") from None


def serialize(fmt: str, obj) -> bytes:
    """Serialize an object returned by read(fmt, ...)."""
    return _SERIALIZERS[fmt](obj)


def json_number(v: float):
    """A double as crest_dump prints it: finite values as numbers, others as strings."""
    v = float(v)
    if math.isnan(v):
        return "NaN"
    if math.isinf(v):
        return "Infinity" if v > 0 else "-Infinity"
    return v


def _nums(a) -> list:
    return [json_number(v) for v in np.asarray(a, dtype=float).reshape(-1)]


def _records_full(r: Records) -> dict:
    return {
        "n_samples": len(r),
        "s": _nums(r.s),
        "p": [_nums(x) for x in r.data["p"]],
        "R": [_nums(x) for x in r.data["R"]],
        "strain": [_nums(x) for x in r.data["strain"]],
    }


def _exp_run(r: ExperimentalRun) -> dict:
    d = {"run_id": r.run_id, "n_samples": len(r.s), "s": _nums(r.s), "p": [_nums(x) for x in r.positions]}
    if r.has_tip_direction is not None:
        d["has_tip_direction"] = bool(r.has_tip_direction)
        d["tip_direction"] = _nums(r.tip_direction)
    return d


def dump_dict(fmt: str, obj) -> dict:
    """The JSON object that `crest_dump --format fmt` prints for the same file."""
    out = {"format": fmt}
    if fmt == "gt_batch":
        out["runs"] = [{"run_id": r.run_id, **_records_full(r.records)} for r in obj]
    elif fmt == "gt_single":
        out.update(_records_full(obj))
    elif fmt in ("exp_positions", "exp_posdir"):
        out["runs"] = [_exp_run(r) for r in obj]
    elif fmt == "estimate":
        out["runs"] = [{"run_id": r.run_id, "active_indices": list(r.active_indices), **_records_full(r.records)}
                       for r in obj]
    elif fmt == "performance":
        out["entry_bytes"] = obj.entry_bytes
        out["entries"] = [
            {"N_nodes": e.N_nodes, "N_measurements": e.N_measurements,
             **{name: json_number(v) for name, v in zip(PERFORMANCE_FIELDS, e.values)}}
            for e in obj.entries
        ]
        out["per_run"] = None if obj.per_run is None else [
            {name: json_number(v) for name, v in zip(PER_RUN_FIELDS, row)} for row in obj.per_run
        ]
    else:
        raise ValueError(f"unknown format {fmt!r} ({', '.join(FORMATS)})")
    return out


def canonical(obj):
    """Recursively map floats to their hexadecimal representation, so that two JSON objects compare
    equal only if every double is bit-identical (distinguishes -0.0 from 0.0)."""
    if isinstance(obj, float):
        return obj.hex()
    if isinstance(obj, dict):
        return {k: canonical(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [canonical(v) for v in obj]
    return obj
