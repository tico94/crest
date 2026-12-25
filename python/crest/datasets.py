"""Dataset registry.

A dataset is a folder `data/<kind>/<name>/` with a `manifest.yaml` of schema `crest/dataset/v1`
(`docs/data_formats.md`). The manifest lists every file with its format, size, and SHA-256, the
content (run ids, sample counts, arclength grid), the provenance, and, for data that may not be
redistributed yet, a local-only notice. `verify` checks a dataset against its manifest: file sizes
and hashes, and the content as parsed by the readers of `crest.io`.
"""

from __future__ import annotations

import hashlib
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Annotated, Dict, List, Literal, Optional, Union

import numpy as np
import yaml
from pydantic import BaseModel, ConfigDict, Field, model_validator

from crest.io import binary, tables

MANIFEST_SCHEMA = "crest/dataset/v1"
GROUPS_SCHEMA = "crest/exp-groups/v1"

Sha256 = Annotated[str, Field(pattern=r"^[0-9a-f]{64}$")]
Int = Annotated[int, Field(strict=True)]


class _Model(BaseModel):
    model_config = ConfigDict(extra="forbid", populate_by_name=True)


class FileEntry(_Model):
    path: str
    format: Literal["gt_batch", "exp_posdir", "certificate_csv", "loads_csv", "robot_yaml", "groups_yaml",
                    "generation_json", "png", "hardware_yaml"]
    bytes: Int = Field(ge=0)
    sha256: Sha256


class Source(_Model):
    path: str
    sha256: Optional[Sha256] = None
    note: Optional[str] = None


class Provenance(_Model):
    created: str
    generator: Optional[str] = None
    sources: List[Source]
    notes: List[str] = []


class SimulatedContent(_Model):
    n_runs: Int
    run_ids: List[Int]
    samples_per_run: Int
    length_m: float = Field(description="nominal backbone length L (m), from robot.yaml")
    grid: Literal["uniform"] = "uniform"
    grid_tolerance_m: float = Field(description="max |s_k - k L / (samples_per_run - 1)| allowed (m)")


class ExperimentalContent(_Model):
    n_runs: Int
    run_ids: List[Int]
    disks_per_run: Int
    disk_arclengths_m: List[float] = Field(description="stored arclengths of the disks, identical in every run")
    runs_with_tip_direction: List[Int]


class Manifest(_Model):
    schema_: Literal["crest/dataset/v1"] = Field(alias="schema")
    name: str
    kind: Literal["simulated", "experimental"]
    description: str
    files: Dict[str, FileEntry]
    content: Union[SimulatedContent, ExperimentalContent]
    provenance: Provenance
    citations: List[str] = Field(description="citation keys of docs/citing.md")
    local_only: bool
    notice: Optional[str] = None

    @model_validator(mode="after")
    def _consistent(self):
        required = {"simulated": {"gt", "loads", "certificate", "robot"}, "experimental": {"runs", "groups"}}[self.kind]
        missing = required - set(self.files)
        if missing:
            raise ValueError(f"missing file roles {sorted(missing)}")
        want = SimulatedContent if self.kind == "simulated" else ExperimentalContent
        if not isinstance(self.content, want):
            raise ValueError(f"content does not match kind {self.kind}")
        if len(self.content.run_ids) != self.content.n_runs:
            raise ValueError("n_runs differs from the number of run_ids")
        if self.local_only and not self.notice:
            raise ValueError("a local-only dataset needs a notice")
        return self


class GroupRun(_Model):
    run_id: Int
    group: str
    has_tip_direction: bool
    tendon_displacement_mm: Optional[float] = None


class Group(_Model):
    tag: str
    runs: List[Int]
    description: str
    paper_group: Optional[str] = Field(default=None, description="disk group of [Ticozzi2026, Table III]")
    paper_group_status: Optional[Literal["confirmed", "unconfirmed"]] = None
    tendon_displacement_mm: Optional[List[float]] = None
    tendon_displacement_status: Optional[Literal["confirmed", "inferred"]] = None


class Groups(_Model):
    schema_: Literal["crest/exp-groups/v1"] = Field(alias="schema")
    dataset: str
    groups: List[Group]
    runs: List[GroupRun]


class HwBackbone(_Model):
    material: Optional[str] = None
    diameter_m: float = Field(gt=0)


class HwDisks(_Model):
    count: Int = Field(ge=1)
    outer_radius_m: float = Field(gt=0)
    first_at_root: bool = False


class HwTendon(_Model):
    count: Int = Field(ge=0)
    material: Optional[str] = None
    diameter_m: float = Field(gt=0)
    radial_offset_m: float = Field(gt=0)
    routing: Optional[str] = None


class HwVisual(_Model):
    disk_thickness_m: Optional[float] = Field(default=None, gt=0)


class Hardware(_Model):
    """Physical dimensions of an experimental robot (`hardware.yaml`, `crest/exp-hardware/v1`); used for renders."""
    schema_: Literal["crest/exp-hardware/v1"] = Field(alias="schema")
    dataset: str
    source: str
    length_m: float = Field(gt=0)
    segments: Optional[Int] = None
    segment_length_m: Optional[float] = None
    backbone: HwBackbone
    disks: HwDisks
    mass_per_length_kg_per_m: Optional[float] = None
    tendon: Optional[HwTendon] = None
    visual: HwVisual = Field(default_factory=HwVisual)


def load_hardware(path: Union[str, Path]) -> Hardware:
    return Hardware.model_validate(yaml.safe_load(Path(path).read_text()))


@dataclass
class Dataset:
    name: str
    path: Path
    manifest: Manifest

    def file(self, role: str) -> Path:
        return self.path / self.manifest.files[role].path


def default_root() -> Path:
    """`$CREST_DATA_DIR`, else the `data/` folder of the repository containing this package."""
    env = os.environ.get("CREST_DATA_DIR")
    if env:
        return Path(env)
    return Path(__file__).resolve().parents[2] / "data"


def load_manifest(path: Union[str, Path]) -> Manifest:
    with open(path) as f:
        return Manifest.model_validate(yaml.safe_load(f))


def list_datasets(root: Optional[Union[str, Path]] = None) -> List[Dataset]:
    root = Path(root) if root else default_root()
    out = []
    for m in sorted(root.glob("*/*/manifest.yaml")):
        man = load_manifest(m)
        if man.name != m.parent.name:
            raise ValueError(f"{m}: manifest name {man.name!r} differs from its folder name")
        out.append(Dataset(man.name, m.parent, man))
    return out


def load(name: str, root: Optional[Union[str, Path]] = None) -> Dataset:
    for d in list_datasets(root):
        if d.name == name:
            return d
    raise KeyError(f"dataset {name!r} not found under {root or default_root()}")


def sha256_file(path: Union[str, Path]) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def load_groups(path: Union[str, Path]) -> Groups:
    with open(path) as f:
        return Groups.model_validate(yaml.safe_load(f))


def verify(ds: Dataset) -> List[str]:
    """Check a dataset against its manifest; returns the list of problems (empty if none)."""
    problems: List[str] = []
    for role, fe in ds.manifest.files.items():
        p = ds.path / fe.path
        if not p.is_file():
            problems.append(f"{role}: {fe.path} missing")
            continue
        if p.stat().st_size != fe.bytes:
            problems.append(f"{role}: {fe.path} has {p.stat().st_size} bytes, manifest {fe.bytes}")
        if sha256_file(p) != fe.sha256:
            problems.append(f"{role}: {fe.path} SHA-256 differs from the manifest")
    if problems:
        return problems
    try:
        if ds.manifest.kind == "simulated":
            problems += _verify_simulated(ds)
        else:
            problems += _verify_experimental(ds)
    except (ValueError, KeyError) as e:  # format errors of the readers
        problems.append(f"content: {e}")
    return problems


def _verify_simulated(ds: Dataset) -> List[str]:
    c: SimulatedContent = ds.manifest.content  # type: ignore[assignment]
    out = []
    runs = binary.read_gt_batch(ds.file("gt"))
    ids = [r.run_id for r in runs]
    if ids != c.run_ids:
        out.append("gt: run ids differ from the manifest")
    for r in runs:
        n = len(r.records)
        if n != c.samples_per_run:
            out.append(f"gt: run {r.run_id} has {n} samples, manifest {c.samples_per_run}")
            continue
        grid = np.arange(n) * c.length_m / (n - 1)
        dev = float(np.max(np.abs(r.records.s - grid)))
        if dev > c.grid_tolerance_m:
            out.append(f"gt: run {r.run_id}: arclength grid deviates by {dev:.3g} m (> {c.grid_tolerance_m:.3g})")
    robot = yaml.safe_load(ds.file("robot").read_text())
    if robot.get("schema") != "crest/robot/v1" or robot.get("name") != ds.name:
        out.append("robot: schema or name differs")
    if robot["backbone"]["length"] != c.length_m:
        out.append("robot: backbone length differs from content.length_m")
    n_tendons = len(robot["tendons"])
    loads = tables.read_load_cases(ds.file("loads"))
    if [x.run_id for x in loads] != ids:
        out.append("loads: run ids differ from gt")
    if any(len(x.tendon_tensions) != n_tendons for x in loads):
        out.append("loads: number of tendon tensions differs from robot.yaml")
    cert = tables.read_certificate(ds.file("certificate"))
    if [x.run_id for x in cert] != ids:
        out.append("certificate: run ids differ from gt")
    if not all(x.certified for x in cert):
        out.append("certificate: not every run is certified")
    return out


def _verify_experimental(ds: Dataset) -> List[str]:
    c: ExperimentalContent = ds.manifest.content  # type: ignore[assignment]
    out = []
    runs = binary.read_exp_posdir(ds.file("runs"))
    ids = [r.run_id for r in runs]
    if ids != c.run_ids:
        out.append("runs: run ids differ from the manifest")
    want_s = np.array(c.disk_arclengths_m)
    for r in runs:
        if len(r.s) != c.disks_per_run:
            out.append(f"runs: run {r.run_id} has {len(r.s)} disks, manifest {c.disks_per_run}")
        elif r.s.tobytes() != want_s.tobytes():
            out.append(f"runs: run {r.run_id}: disk arclengths differ from the manifest")
    tips = [r.run_id for r in runs if r.has_tip_direction]
    if tips != c.runs_with_tip_direction:
        out.append("runs: runs with a tip direction differ from the manifest")
    groups = load_groups(ds.file("groups"))
    if groups.dataset != ds.name:
        out.append("groups: dataset name differs")
    grouped = sorted(rid for g in groups.groups for rid in g.runs)
    if grouped != sorted(ids):
        out.append("groups: every run must belong to exactly one group")
    by_id = {r.run_id: r for r in runs}
    tags = {g.tag: g for g in groups.groups}
    if sorted(r.run_id for r in groups.runs) != sorted(ids):
        out.append("groups: the run list must contain every run once")
    for gr in groups.runs:
        if gr.group not in tags or gr.run_id not in tags[gr.group].runs:
            out.append(f"groups: run {gr.run_id} listed under an inconsistent group")
        if gr.run_id in by_id and by_id[gr.run_id].has_tip_direction != gr.has_tip_direction:
            out.append(f"groups: tip-direction flag of run {gr.run_id} differs from runs file")
    if "hardware" in ds.manifest.files:
        try:
            hw = load_hardware(ds.file("hardware"))
        except (ValueError, KeyError) as e:
            out.append(f"hardware: {e}")
        else:
            if hw.dataset != ds.name:
                out.append("hardware: dataset name differs")
            if hw.disks.count != c.disks_per_run:
                out.append("hardware: disk count differs from the manifest")
            if abs(hw.length_m - c.disk_arclengths_m[-1]) > 1e-12:
                out.append("hardware: length differs from the last disk arclength")
    return out


# ---------------------------------------------------------------------------------------------
# Bringing your own experimental data


EXP_CSV_COLUMNS = ("run_id", "s_m", "x_m", "y_m", "z_m")
EXP_CSV_TIP_COLUMNS = ("tip_x", "tip_y", "tip_z")


def read_experimental_csv(path: Union[str, Path]) -> List[binary.ExperimentalRun]:
    """Experimental runs from a CSV file with one row per disk.

    Header `run_id,s_m,x_m,y_m,z_m` (disk arclength and triangulated disk center, m, base frame),
    optionally followed by `tip_x,tip_y,tip_z` (measured tip direction, base frame, proximal to
    distal; normalized unless its norm is 1 within 1e-12). Rows of a run are consecutive and ordered by increasing `s_m`; runs
    keep the file order. The tip columns are either empty in every row of a run (no measured
    direction) or equal in every row of the run.

    Args:
        path: CSV file.

    Returns:
        One `crest.io.binary.ExperimentalRun` per run, in file order.

    Raises:
        ValueError: for a malformed file (header, numbers, row order, inconsistent tip columns).
    """
    import csv

    with open(path, newline="") as f:
        rows = list(csv.reader(f))
    if not rows:
        raise ValueError(f"{path}: empty file")
    header = tuple(h.strip() for h in rows[0])
    if header not in (EXP_CSV_COLUMNS, EXP_CSV_COLUMNS + EXP_CSV_TIP_COLUMNS):
        raise ValueError(f"{path}: header must be {','.join(EXP_CSV_COLUMNS)}[,{','.join(EXP_CSV_TIP_COLUMNS)}]")
    with_tip = len(header) == 8
    runs: List[binary.ExperimentalRun] = []
    order: List[int] = []
    data: Dict[int, dict] = {}
    for line, row in enumerate(rows[1:], start=2):
        if not any(c.strip() for c in row):
            continue
        if len(row) != len(header):
            raise ValueError(f"{path}:{line}: expected {len(header)} columns, got {len(row)}")
        try:
            rid = int(row[0])
            vals = [float(v) for v in row[1:5]]
        except ValueError as e:
            raise ValueError(f"{path}:{line}: {e}") from None
        if rid not in data:
            if order and rid in order:
                raise ValueError(f"{path}:{line}: rows of run {rid} are not consecutive")
            order.append(rid)
            data[rid] = {"s": [], "p": [], "tip": None, "tip_set": False}
        elif order[-1] != rid:
            raise ValueError(f"{path}:{line}: rows of run {rid} are not consecutive")
        d = data[rid]
        if d["s"] and vals[0] <= d["s"][-1]:
            raise ValueError(f"{path}:{line}: arclengths of run {rid} must increase")
        d["s"].append(vals[0])
        d["p"].append(vals[1:4])
        tip = None
        if with_tip:
            cells = [c.strip() for c in row[5:8]]
            if all(cells):
                tip = tuple(float(c) for c in cells)
            elif any(cells):
                raise ValueError(f"{path}:{line}: give all three tip columns or none")
        if not d["tip_set"]:
            d["tip"], d["tip_set"] = tip, True
        elif tip != d["tip"]:
            raise ValueError(f"{path}:{line}: tip direction of run {rid} differs between its rows")
    for rid in order:
        d = data[rid]
        tip = np.zeros(3)
        if d["tip"] is not None:
            t = np.array(d["tip"], dtype=float)
            n = float(np.linalg.norm(t))
            if not n > 0:
                raise ValueError(f"{path}: run {rid}: zero tip direction")
            tip = t if abs(n - 1.0) <= 1e-12 else t / n
        runs.append(binary.ExperimentalRun(rid, np.array(d["s"], dtype=float), np.array(d["p"], dtype=float),
                                           has_tip_direction=d["tip"] is not None, tip_direction=tip))
    if not runs:
        raise ValueError(f"{path}: no runs")
    return runs


def package_experimental(runs: List[binary.ExperimentalRun], out_dir: Union[str, Path], name: str,
                         description: str, groups: Optional[Dict[str, List[int]]] = None,
                         sources: Optional[List[str]] = None, notes: Optional[List[str]] = None,
                         local_only: bool = False, notice: Optional[str] = None) -> Dataset:
    """Write an experimental dataset folder and verify it.

    The folder `out_dir` (created; it must not exist or be empty) receives `runs.bin` (format (d)),
    `groups.yaml`, `manifest.yaml`, and `README.md`. Every run must have the same disk arclengths.
    The folder can then be named in a run file (`data.dataset: <folder>`), or placed in
    `data/exp/<name>/` to be listed by `crest datasets list`.

    Args:
        runs: experimental runs, for example from `read_experimental_csv`.
        out_dir: dataset folder; its last component must equal `name`.
        name: dataset name (letters, digits, `_`, `.`, `-`).
        description: one-line description written to the manifest and the README.
        groups: tag to run ids; every run in exactly one group (default: one group `all`).
        sources: provenance entries (for example the path of the CSV file).
        notes: provenance notes.
        local_only: mark data that may not be redistributed; requires `notice`.
        notice: text shown by `crest datasets list` and `crest doctor` for local-only data.

    Returns:
        The verified dataset.

    Raises:
        ValueError: for inconsistent input or a dataset that fails verification.
    """
    import re

    out = Path(out_dir)
    if out.name != name or not re.fullmatch(r"[A-Za-z0-9_.-]+", name):
        raise ValueError(f"the folder name must equal the dataset name {name!r} (letters, digits, _, ., -)")
    if out.exists() and any(out.iterdir()):
        raise ValueError(f"{out} exists and is not empty")
    ids = [r.run_id for r in runs]
    if len(set(ids)) != len(ids):
        raise ValueError("run ids must be unique")
    s0 = np.asarray(runs[0].s, dtype=float)
    for r in runs:
        if np.asarray(r.s, dtype=float).tobytes() != s0.tobytes():
            raise ValueError(f"run {r.run_id}: disk arclengths differ from those of run {runs[0].run_id}")
        if r.has_tip_direction is None:
            raise ValueError(f"run {r.run_id}: has_tip_direction must be True or False")
    groups = groups or {"all": ids}
    if sorted(rid for members in groups.values() for rid in members) != sorted(ids):
        raise ValueError("groups: every run must belong to exactly one group")
    out.mkdir(parents=True, exist_ok=True)
    binary.write_exp_posdir(out / "runs.bin", runs)
    by_id = {r.run_id: r for r in runs}
    tag_of = {rid: tag for tag, members in groups.items() for rid in members}
    gdoc = {"schema": GROUPS_SCHEMA, "dataset": name,
            "groups": [{"tag": str(tag), "runs": [int(i) for i in members], "description": f"group {tag}"}
                       for tag, members in groups.items()],
            "runs": [{"run_id": rid, "group": str(tag_of.get(rid, "")), "has_tip_direction": bool(by_id[rid].has_tip_direction)}
                     for rid in ids]}
    (out / "groups.yaml").write_text(yaml.safe_dump(gdoc, sort_keys=False))
    (out / "README.md").write_text(f"# {name}\n\n{description}\n\n{len(runs)} runs, {len(s0)} disks per run "
                                   f"(experimental dataset, `crest/dataset/v1`; files listed in `manifest.yaml`).\n")
    from datetime import date

    def entry(path: str, fmt: str) -> dict:
        p = out / path
        return {"path": path, "format": fmt, "bytes": p.stat().st_size, "sha256": sha256_file(p)}

    man = {"schema": MANIFEST_SCHEMA, "name": name, "kind": "experimental", "description": description,
           "files": {"runs": entry("runs.bin", "exp_posdir"), "groups": entry("groups.yaml", "groups_yaml")},
           "content": {"n_runs": len(runs), "run_ids": ids, "disks_per_run": int(len(s0)),
                       "disk_arclengths_m": [float(v) for v in s0],
                       "runs_with_tip_direction": [r.run_id for r in runs if r.has_tip_direction]},
           "provenance": {"created": date.today().isoformat(), "generator": "crest.datasets.package_experimental",
                          "sources": [{"path": s} for s in (sources or [])], "notes": list(notes or [])},
           "citations": [], "local_only": bool(local_only), "notice": notice}
    Manifest.model_validate(man)
    (out / "manifest.yaml").write_text(yaml.safe_dump(man, sort_keys=False))
    ds = Dataset(name, out, load_manifest(out / "manifest.yaml"))
    problems = verify(ds)
    if problems:
        raise ValueError("dataset verification failed: " + "; ".join(problems))
    return ds
