"""Readers and writers of the CSV tables of the simulated datasets.

(g) GT certificate: run_id, certified, n_steps, max_abs_res, n_sign_changes, n_sigma_dips,
    min_dip_ratio, direct_converged, direct_max_dp_m, bistable, returned
    (written by MATLAB `writetable`).
(h) Load cases: run_id, F1_N, ..., Fm_N (tendon tensions, N), Ftex_x_N, Ftex_y_N, Ftex_z_N (tip
    force in the base frame, N), and, for datasets generated from reused load cases, an optional
    column `source` (`C1_case` or `replacement`).

Numbers are parsed with Python's correctly rounded float(), so a value read from the text is the
double MATLAB wrote. The writers print floats with repr(), which reads back to the same double, and
NaN and infinities as MATLAB writes them (NaN, Inf, -Inf; the certificate stores NaN as
direct_max_dp_m of runs whose direct solve did not converge). They reproduce the values, not the
exact text of a MATLAB-written file.
"""

from __future__ import annotations

import csv
import io
import re
from dataclasses import dataclass, fields
from pathlib import Path
from typing import List, Optional, Union

PathLike = Union[str, Path]


class TableError(ValueError):
    """A CSV table does not match its format."""


CERTIFICATE_COLUMNS = ("run_id", "certified", "n_steps", "max_abs_res", "n_sign_changes", "n_sigma_dips",
                       "min_dip_ratio", "direct_converged", "direct_max_dp_m", "bistable", "returned")


@dataclass
class CertificateRow:
    """One row of a GT certificate (format g)."""

    run_id: int
    certified: bool
    n_steps: int
    max_abs_res: float
    n_sign_changes: int
    n_sigma_dips: int
    min_dip_ratio: float
    direct_converged: bool
    direct_max_dp_m: float
    bistable: bool
    returned: str  # "direct" or "continuation"


@dataclass
class LoadCase:
    """One row of a load-case table (format h)."""

    run_id: int
    tendon_tensions: List[float]   # N, one per tendon
    tip_force: List[float]         # N, base frame
    source: Optional[str] = None   # LOAD_SOURCES; None if the column is absent
    tip_moment: Optional[List[float]] = None  # Nm, base frame; None if the columns are absent (zero)


# Values of the `source` column written by matlab/gt/crest_generate_gt.m: a case from a load-case
# file (`input`, or the label of the robot file, `C1_case` for the presets C2 and C3), a case drawn
# with the dataset seed (`sampled`), or a replacement of a case that failed certification.
LOAD_SOURCES = ("input", "sampled", "C1_case", "replacement")


def _bool01(text: str, where: str) -> bool:
    if text not in ("0", "1"):
        raise TableError(f"{where}: expected 0 or 1, got {text!r}")
    return text == "1"


def _int(text: str, where: str) -> int:
    try:
        return int(text)
    except ValueError:
        raise TableError(f"{where}: expected an integer, got {text!r}") from None


def _float(text: str, where: str) -> float:
    try:
        return float({"Inf": "inf", "-Inf": "-inf"}.get(text, text))
    except ValueError:
        raise TableError(f"{where}: expected a number, got {text!r}") from None


def _rows(path: PathLike):
    with open(path, newline="") as f:
        reader = csv.reader(f)
        try:
            header = next(reader)
        except StopIteration:
            raise TableError(f"{path}: empty file") from None
        rows = [r for r in reader if r]
    for i, r in enumerate(rows):
        if len(r) != len(header):
            raise TableError(f"{path}: row {i + 2} has {len(r)} fields, header has {len(header)}")
    return header, rows


def read_certificate(path: PathLike) -> List[CertificateRow]:
    header, rows = _rows(path)
    if tuple(header) != CERTIFICATE_COLUMNS:
        raise TableError(f"{path}: certificate header {header} differs from {list(CERTIFICATE_COLUMNS)}")
    out = []
    for i, r in enumerate(rows):
        w = f"{path}: row {i + 2}"
        if r[10] not in ("direct", "continuation"):
            raise TableError(f"{w}: returned must be direct or continuation, got {r[10]!r}")
        out.append(CertificateRow(
            run_id=_int(r[0], w), certified=_bool01(r[1], w), n_steps=_int(r[2], w), max_abs_res=_float(r[3], w),
            n_sign_changes=_int(r[4], w), n_sigma_dips=_int(r[5], w), min_dip_ratio=_float(r[6], w),
            direct_converged=_bool01(r[7], w), direct_max_dp_m=_float(r[8], w), bistable=_bool01(r[9], w),
            returned=r[10]))
    return out


def _float_text(v: float) -> str:
    """repr() for finite values; NaN and infinities as MATLAB writes them (NaN, Inf, -Inf)."""
    if v != v:
        return "NaN"
    if v in (float("inf"), float("-inf")):
        return "Inf" if v > 0 else "-Inf"
    return repr(v)


def _fmt(v) -> str:
    if isinstance(v, bool):
        return "1" if v else "0"
    if isinstance(v, float):
        return _float_text(v)
    return str(v)


def write_certificate(path: PathLike, rows: List[CertificateRow]) -> None:
    buf = io.StringIO()
    w = csv.writer(buf, lineterminator="\n")
    w.writerow(CERTIFICATE_COLUMNS)
    for r in rows:
        w.writerow([_fmt(getattr(r, f.name)) for f in fields(CertificateRow)])
    Path(path).write_text(buf.getvalue())


_TENSION = re.compile(r"^F(\d+)_N$")


def read_load_cases(path: PathLike) -> List[LoadCase]:
    header, rows = _rows(path)
    if not header or header[0] != "run_id":
        raise TableError(f"{path}: first column must be run_id")
    tension_cols = []
    i = 1
    while i < len(header) and _TENSION.match(header[i]):
        tension_cols.append(header[i])
        i += 1
    if not tension_cols or tension_cols != [f"F{k}_N" for k in range(1, len(tension_cols) + 1)]:
        raise TableError(f"{path}: tendon columns must be F1_N, F2_N, ... in order")
    rest = header[i:]
    force = ["Ftex_x_N", "Ftex_y_N", "Ftex_z_N"]
    moment = ["Mtex_x_Nm", "Mtex_y_Nm", "Mtex_z_Nm"]
    if rest[:3] != force or rest[3:] not in ([], ["source"], moment, moment + ["source"]):
        raise TableError(f"{path}: expected Ftex_x_N, Ftex_y_N, Ftex_z_N[, Mtex_x_Nm, Mtex_y_Nm, Mtex_z_Nm]"
                         "[, source] after the tendon columns")
    has_moment = rest[3:6] == moment
    has_source = rest[-1] == "source"
    m = len(tension_cols)
    out = []
    for j, r in enumerate(rows):
        w = f"{path}: row {j + 2}"
        src = None
        if has_source:
            src = r[-1]
            if src not in LOAD_SOURCES:
                raise TableError(f"{w}: source must be one of {', '.join(LOAD_SOURCES)}, got {src!r}")
        tm = [_float(x, w) for x in r[4 + m:7 + m]] if has_moment else None
        out.append(LoadCase(_int(r[0], w), [_float(x, w) for x in r[1:1 + m]],
                            [_float(x, w) for x in r[1 + m:4 + m]], src, tm))
    return out


def write_load_cases(path: PathLike, cases: List[LoadCase]) -> None:
    if not cases:
        raise ValueError("no load cases")
    m = len(cases[0].tendon_tensions)
    with_source = cases[0].source is not None
    with_moment = cases[0].tip_moment is not None
    if any(len(c.tendon_tensions) != m or (c.source is not None) != with_source
           or (c.tip_moment is not None) != with_moment for c in cases):
        raise ValueError("all load cases need the same number of tendons and the same optional columns")
    buf = io.StringIO()
    w = csv.writer(buf, lineterminator="\n")
    w.writerow(["run_id"] + [f"F{k}_N" for k in range(1, m + 1)] + ["Ftex_x_N", "Ftex_y_N", "Ftex_z_N"]
               + (["Mtex_x_Nm", "Mtex_y_Nm", "Mtex_z_Nm"] if with_moment else [])
               + (["source"] if with_source else []))
    for c in cases:
        w.writerow([str(c.run_id)] + [_float_text(float(v)) for v in c.tendon_tensions]
                   + [_float_text(float(v)) for v in c.tip_force]
                   + ([_float_text(float(v)) for v in c.tip_moment] if with_moment else [])
                   + ([c.source] if with_source else []))
    Path(path).write_text(buf.getvalue())
