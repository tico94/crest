"""`crest paper reproduce`: the evaluation of the reference publication [Ticozzi2026] from the shipped
measurement sets.

Every selected entry is run through `crest_estimate` on its paper measurement set
(`crest.estimate.paper_request`). The printed metrics (the summary lines of Tables II and III,
rebuilt from `metrics.json` with the formats of the published programs, timing lines excluded) are
compared, per entry:

- with the reference of the build's setup, read from `crest_info`: the default setup on the build's
  platform for a default build (`references/default-<platform>.json`), the published setup for a
  published-setup build (`references/published-macos-arm64.json`); this comparison decides the exit
  status. On a machine of the reference type (same OS, architecture, CPU model, `GLIBC_TUNABLES`)
  the estimate file is also compared with the reference's SHA-256 (exact, or up to the run
  numbering of the published estimate files, `references/run_ids.json`);
- with the reference of the other setup, for information;
- with Tables II and III of the publication at their printed precision (two decimals); Table III's
  disk groups P, M, D are mapped to the dataset tags 123, 567, 91011 (see the dataset's
  `groups.yaml`). The timing columns are shown but never compared (machine and load dependent).
"""

from __future__ import annotations

import datetime as _dt
import hashlib
import json
import math
import os
import shutil
import struct
from pathlib import Path
from typing import Callable, Dict, List, Optional, Sequence, Tuple, Union

from crest import estimate

PathLike = Union[str, Path]
REPORT_SCHEMA = "crest/paper-reproduce/v1"
KPI = 3.14159265358979323846   # the value of pi used by the published simulation programs

# --- entries: every result of Tables II and III and of the noise sweep -----------------------
SCENARIOS = ("S1", "S2", "S3")
SIM_METHODS = ("M1", "M2", "M3", "Legendre", "FEMQuadratic", "FEMCubic")
SENSITIVITY_C = (0.1, 0.25, 0.5, 2.0, 4.0, 8.0)
EXP_TAGS = ("123", "567", "91011", "all")
EXP_SETS = ("E1", "E2")
EXTRA_TAGS = ("parallel",)   # beyond the publication: the parallel-routing runs as their own group
SUBSETS = ("sim", "exp", "sensitivity")


def extra_entries() -> List[dict]:
    """Entries beyond the publication: E1 and E2 on the parallel-routing runs, B and M2. They have
    no values in the publication; their references are runs of crest_estimate in both setups
    (references/default-extra-<platform>.json, references/published-extra-macos-arm64.json)."""
    return [{"id": f"exp-{es}-{tag}-{m}", "group": "exp", "scenario": es, "tag": tag, "method": m, "extra": True}
            for tag in EXTRA_TAGS for es in EXP_SETS for m in ("B", "M2")]


def entries(subset: Optional[str] = None, extra: bool = False) -> List[dict]:
    """The 61 entries of the publication's evaluation (simulation, noise sweep, experiments); with
    `extra`, followed by the entries beyond the publication (in the exp subset)."""
    out: List[dict] = []
    for sc in SCENARIOS:
        out.append({"id": f"sim-{sc}-B", "group": "sim", "scenario": sc, "method": "B"})
        out += [{"id": f"sim-{sc}-{m}", "group": "sim", "scenario": sc, "method": m} for m in SIM_METHODS]
    for c in SENSITIVITY_C:
        out += [{"id": f"sens-S1-{m}-c{c:g}", "group": "sensitivity", "scenario": "S1", "method": m, "c": c}
                for m in ("B", "M1", "M2", "M3")]
    for tag in EXP_TAGS:
        for es in EXP_SETS:
            out += [{"id": f"exp-{es}-{tag}-{m}", "group": "exp", "scenario": es, "tag": tag, "method": m}
                    for m in ("B", "M2")]
    if extra:
        out += extra_entries()
    if subset is not None:
        if subset not in SUBSETS:
            raise ValueError(f"subset must be one of {SUBSETS}")
        out = [e for e in out if e["group"] == subset]
    return out


# --- Tables II and III of the publication ------------------------------------------------------
# Table II: (pos mean, pos sd, pos max, tip %L mean, tip %L sd, rot mean, rot sd, rot max,
#            time mean, time sd, iters mean, iters sd)
TABLE_II: Dict[Tuple[str, str], Tuple[str, ...]] = {
    ("S1", "B"):  ("2.26", "0.87", "6.99", "0.47", "0.18", "4.00", "2.18", "14.56", "1.07", "0.45", "3.88", "0.37"),
    ("S1", "M1"): ("2.12", "0.82", "6.92", "0.47", "0.18", "3.65", "1.86", "14.39", "1.13", "0.14", "6.37", "0.52"),
    ("S1", "M2"): ("1.49", "0.39", "4.67", "0.47", "0.18", "1.69", "0.52", "7.71", "1.36", "0.16", "6.78", "0.49"),
    ("S1", "M3"): ("2.92", "1.73", "19.85", "0.46", "0.18", "4.08", "4.03", "41.49", "7.21", "10.52", "29.80", "40.53"),
    ("S2", "B"):  ("6.34", "2.63", "29.67", "0.44", "0.19", "3.67", "1.40", "11.51", "1.19", "0.54", "4.10", "0.30"),
    ("S2", "M1"): ("13.07", "8.28", "65.75", "0.44", "0.19", "22.71", "19.31", "123.11", "3.80", "3.93", "18.03", "16.47"),
    ("S2", "M2"): ("6.10", "1.77", "26.52", "0.45", "0.19", "3.96", "3.05", "43.70", "1.70", "0.75", "8.33", "2.23"),
    ("S2", "M3"): ("1.91", "1.06", "9.32", "0.45", "0.19", "1.96", "1.26", "8.17", "1.14", "0.20", "6.80", "0.93"),
    ("S3", "B"):  ("1.49", "0.30", "4.41", "0.41", "0.17", "62.39", "35.74", "179.99", "4.04", "3.27", "15.18", "9.94"),
    ("S3", "M1"): ("1.70", "0.41", "7.30", "0.40", "0.17", "43.33", "19.75", "179.99", "23.36", "15.86", "85.90", "59.03"),
    ("S3", "M2"): ("1.57", "0.32", "4.52", "0.41", "0.17", "11.59", "8.01", "53.23", "1.76", "0.35", "8.47", "1.33"),
    ("S3", "M3"): ("2.05", "0.55", "9.72", "0.39", "0.17", "38.75", "29.57", "179.93", "42.11", "11.74", "151.92", "42.37"),
}
COLS_II = ("Pos. mean", "Pos. SD", "Pos. max", "Tip %L mean", "Tip %L SD", "Rot. mean", "Rot. SD", "Rot. max",
           "Time mean", "Time SD", "Iter. mean", "Iter. SD")
TIMING_COLS_II = (8, 9)
# Table III: (pos mean, pos sd, pos max, tip rot mean, tip rot sd, tip rot max)
TABLE_III: Dict[Tuple[str, str, str], Tuple[str, ...]] = {
    ("P", "E1", "M2"): ("0.52", "0.14", "3.56", "14.96", "4.98", "20.58"),
    ("P", "E1", "B"):  ("0.80", "0.19", "3.54", "8.30", "4.46", "15.23"),
    ("P", "E2", "M2"): ("1.55", "0.30", "5.64", "14.20", "5.01", "19.30"),
    ("P", "E2", "B"):  ("4.83", "1.13", "21.38", "22.87", "8.37", "30.99"),
    ("M", "E1", "M2"): ("0.61", "0.19", "2.82", "9.77", "5.41", "17.47"),
    ("M", "E1", "B"):  ("1.17", "0.27", "3.18", "11.87", "1.15", "13.64"),
    ("M", "E2", "M2"): ("1.85", "0.80", "7.94", "10.10", "5.76", "18.28"),
    ("M", "E2", "B"):  ("7.60", "2.59", "36.59", "63.34", "23.73", "95.40"),
    ("D", "E1", "M2"): ("0.50", "0.06", "1.90", "6.28", "4.33", "12.86"),
    ("D", "E1", "B"):  ("0.73", "0.10", "1.90", "8.02", "4.91", "15.83"),
    ("D", "E2", "M2"): ("1.51", "0.32", "5.67", "6.52", "4.58", "13.46"),
    ("D", "E2", "B"):  ("4.76", "1.98", "20.24", "29.67", "8.31", "38.80"),
}
COLS_III = ("Pos. mean", "Pos. SD", "Pos. max", "Tip rot. mean", "Tip rot. SD", "Tip rot. max")
GROUP_TAG = {"P": "123", "M": "567", "D": "91011"}   # disk groups of Table III and dataset tags
TAG_GROUP = {v: k for k, v in GROUP_TAG.items()}


def paper_row(entry: dict) -> Optional[Tuple[str, ...]]:
    if entry["group"] == "sim":
        return TABLE_II.get((entry["scenario"], entry["method"]))
    if entry["group"] == "exp" and entry["tag"] in TAG_GROUP:
        return TABLE_III.get((TAG_GROUP[entry["tag"]], entry["scenario"], entry["method"]))
    return None


# --- printed metrics ---------------------------------------------------------------------------

def printed_metrics(metrics: dict) -> Dict[str, List[float]]:
    """The summary lines printed by the programs that produced the publication's tables, rebuilt
    from metrics.json with the same expressions and formats (simulation: std::fixed, 2 decimals;
    experiments: default stream format, 6 significant digits) and parsed back to numbers. Timing
    lines excluded."""
    a = metrics["aggregate"]
    if metrics["data_mode"] == "simulated":
        f = lambda *xs: [float(f"{x:.2f}") for x in xs]  # noqa: E731
        t = a["tip_pos_err"]
        return {"Avg Pos Error": f(a["avg_pos_err_m"] * 1000.0, a["std_pos_err_m"] * 1000.0),
                "Max Pos Error": f(a["max_pos_err_m"] * 1000.0),
                "Avg Rot Error": f(a["avg_rot_err_rad"] * 180.0 / KPI, a["std_rot_err_rad"] * 180.0 / KPI),
                "Max Rot Error": f(a["max_rot_err_rad"] * 180.0 / KPI),
                "Avg Tip Pos Error": f(t["avg_m"] * 1000.0, t["std_m"] * 1000.0, t["avg_rel"] * 100.0, t["std_rel"] * 100.0),
                "Max Tip Pos Error": f(t["max_m"] * 1000.0, t["max_rel"] * 100.0),
                "Avg Iterations": f(a["avg_iterations"], a["std_iterations"])}
    g = lambda *xs: [float(f"{x:.6g}") for x in xs]  # noqa: E731
    out = {"Avg Pos Error": g(a["avg_pos_err_m"] * 1000.0, a["std_pos_err_m"] * 1000.0),
           "Max Pos Error": g(a["max_pos_err_m"] * 1000.0),
           "Avg Iterations": g(a["avg_iterations"], a["std_iterations"])}
    tr = a["tip_rot_err"]
    if tr["n_runs_with_direction"] > 0:
        out["Avg Tip Rot Error"] = g(tr["avg_rad"] * 180.0 / math.pi, tr["std_rad"] * 180.0 / math.pi,
                                     tr["n_runs_with_direction"], a["n_runs"])
        out["Max Tip Rot Error"] = g(tr["max_rad"] * 180.0 / math.pi)
    return out


def table_values(group: str, printed: Dict[str, List[float]], time_ms: Optional[Sequence[float]] = None
                 ) -> Optional[Tuple[str, ...]]:
    """The Table II (sim, sensitivity) or III (exp) cells from printed metrics, two decimals."""
    f2 = lambda x: f"{x:.2f}"  # noqa: E731
    try:
        if group in ("sim", "sensitivity"):
            pos, pmax, tip = printed["Avg Pos Error"], printed["Max Pos Error"], printed["Avg Tip Pos Error"]
            rot, rmax, it = printed["Avg Rot Error"], printed["Max Rot Error"], printed["Avg Iterations"]
            tm = list(time_ms) if time_ms is not None else [float("nan")] * 2
            return tuple(f2(v) for v in (pos[0], pos[1], pmax[0], tip[2], tip[3], rot[0], rot[1], rmax[0],
                                         tm[0], tm[1], it[0], it[1]))
        pos, pmax = printed["Avg Pos Error"], printed["Max Pos Error"]
        rot, rmax = printed.get("Avg Tip Rot Error"), printed.get("Max Tip Rot Error")
        if not (rot and rmax):     # no run with a measured tip direction
            return tuple(f2(v) for v in (pos[0], pos[1], pmax[0])) + ("n/a",) * 3
        return tuple(f2(v) for v in (pos[0], pos[1], pmax[0], rot[0], rot[1], rmax[0]))
    except KeyError:
        return None


# --- references --------------------------------------------------------------------------------

def platform_tag(info: dict) -> str:
    m = info["machine"]
    osname = "macos" if m.get("os", "").startswith("Darwin") else "linux"
    arch = {"aarch64": "arm64"}.get(m.get("arch", ""), m.get("arch", ""))
    return f"{osname}-{arch}"


def references_dir() -> Path:
    return estimate.repo_root() / "references"


def reference_paths(info: dict) -> Dict[str, Path]:
    """{'build': manifest compared for the exit status, 'other': the other setup's reference}, and
    the same for the entries beyond the publication ('build_extra', 'other_extra')."""
    r = references_dir()
    pub, pub_x = r / "published-macos-arm64.json", r / "published-extra-macos-arm64.json"
    dflt, dflt_x = r / f"default-{platform_tag(info)}.json", r / f"default-extra-{platform_tag(info)}.json"
    dlabel = f"default setup ({platform_tag(info)})"
    if info["setup"] == "published":
        return {"build": pub, "build_label": "published setup", "other": r / "default-macos-arm64.json",
                "other_label": "default setup (macos-arm64)", "build_extra": pub_x, "build_extra_label": "published setup",
                "other_extra": r / "default-extra-macos-arm64.json", "other_extra_label": "default setup (macos-arm64)"}
    return {"build": dflt, "build_label": dlabel, "other": pub, "other_label": "published setup",
            "build_extra": dflt_x, "build_extra_label": dlabel,
            "other_extra": pub_x, "other_extra_label": "published setup"}


def machine_key_of_info(info: dict) -> dict:
    m = info["machine"]
    return {"os": "macos" if m.get("os", "").startswith("Darwin") else "linux",
            "arch": {"aarch64": "arm64"}.get(m.get("arch"), m.get("arch")),
            "cpu": (m.get("cpu_model") or "").strip(), "GLIBC_TUNABLES": m.get("GLIBC_TUNABLES")}


def machine_key_of_reference(ref: dict) -> dict:
    m = ref["machine"]
    return {k: m.get(k) for k in ("os", "arch", "cpu", "GLIBC_TUNABLES")}


def _load(p: Path) -> Optional[dict]:
    return json.loads(p.read_text()) if p.is_file() else None


def _ref_entry(man: Optional[dict], eid: str) -> Optional[dict]:
    if man is None:
        return None
    for e in man["entries"]:
        if e["id"] == eid:
            return e
    return None


def estimate_without_run_ids(path: PathLike) -> Tuple[bytes, List[int]]:
    """Bytes of a format (e) file with the run-id field of every run header set to zero, and the ids."""
    b = bytearray(Path(path).read_bytes())
    (n_runs,) = struct.unpack_from("<i", b, 0)
    off, ids = 4, []
    for _ in range(n_runs):
        run_id, n_nodes, n_active = struct.unpack_from("<3i", b, off)
        ids.append(run_id)
        b[off:off + 4] = b"\0\0\0\0"
        off += 12 + 4 * n_active + 152 * n_nodes
    return bytes(b), ids


def renumbering_allowed(ids_a: List[int], ids_b: List[int], tag: Optional[str]) -> bool:
    """True if the two run-id lists are exactly the published and the dataset numbering of a tag
    (references/run_ids.json): the published estimate files number the runs of each disk group
    from 1."""
    m = json.loads((references_dir() / "run_ids.json").read_text())
    if tag is None or tag not in m:
        return False
    return sorted([ids_a, ids_b]) == sorted([m[tag]["published"], m[tag]["dataset"]]) and ids_a != ids_b


def compare_estimate(new_file: Path, ref_entry: dict, tag: Optional[str]) -> str:
    """'identical', 'identical up to run ids', or 'differs' against the reference's SHA-256."""
    out = ref_entry["estimate"]
    data = Path(new_file).read_bytes()
    if hashlib.sha256(data).hexdigest() == out["sha256"]:
        return "identical"
    nb, ids = estimate_without_run_ids(new_file)
    ref_norm, ref_ids = out.get("sha256_without_run_ids"), out.get("run_ids")
    if ref_norm is None or ref_ids is None:
        return "differs (the reference has no run-id-normalized hash)"
    if hashlib.sha256(nb).hexdigest() == ref_norm and renumbering_allowed(ids, ref_ids, tag):
        return "identical up to run ids"
    return "differs"


def _metrics_diff(printed: Dict[str, List[float]], ref_entry: Optional[dict]) -> Optional[dict]:
    if ref_entry is None:
        return None
    ref = ref_entry["printed"]
    return {k: {"crest": v, "ref": ref.get(k)} for k, v in printed.items() if ref.get(k) != v}


def _time_of(ref_entry: Optional[dict]) -> Optional[List[float]]:
    if ref_entry is None:
        return None
    return ref_entry["printed"].get("Avg Total Time")


# --- reproduce ---------------------------------------------------------------------------------

PLOT_METHODS = ("M1", "M2", "M3", "B")      # the methods of Tables II and III, in table order


def figure_groups(sel: Sequence[dict], ok_ids: Sequence[str]) -> Dict[str, List[str]]:
    """Entries plotted together by `crest paper reproduce --plots`: per simulated scenario
    and per experimental scenario and tag (the parallel-routing tag included), the paper methods
    that ran; the regression-only bases and the noise sweep are not plotted."""
    groups: Dict[str, List[str]] = {}
    for e in sel:
        if e["id"] not in ok_ids or e["method"] not in PLOT_METHODS or e["group"] == "sensitivity":
            continue
        key = f"sim-{e['scenario']}" if e["group"] == "sim" else f"exp-{e['scenario']}-{e['tag']}"
        groups.setdefault(key, []).append(e)
    return {k: [e["id"] for e in sorted(v, key=lambda e: PLOT_METHODS.index(e["method"]))] for k, v in groups.items()}


def reproduce(out_dir: PathLike, subset: Optional[str] = None, ids: Optional[Sequence[str]] = None,
              bin_directory: Optional[PathLike] = None, echo: Callable[[str], None] = print,
              keep_outputs: bool = True, extra: bool = True, plots: bool = False,
              plot_formats: Sequence[str] = ("pdf", "png")) -> dict:
    if plots and not keep_outputs:
        raise ValueError("--plots needs the outputs of the entries; drop --discard-outputs")
    out_dir = Path(out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    bdir = estimate.bin_dir(bin_directory)
    info = estimate.crest_info(bdir)
    refs = reference_paths(info)
    build_ref, other_ref = _load(refs["build"]), _load(refs["other"])
    build_x, other_x = _load(refs["build_extra"]), _load(refs["other_extra"])
    exact = build_ref is not None and machine_key_of_info(info) == machine_key_of_reference(build_ref)
    exact_x = build_x is not None and machine_key_of_info(info) == machine_key_of_reference(build_x)
    sel = entries(subset, extra=extra)
    if ids:
        import fnmatch
        sel = [e for e in sel if any(fnmatch.fnmatchcase(e["id"], p) for p in ids)]
        if not sel:
            raise ValueError(f"no entry matches {list(ids)}")
    echo(f"paper reproduce: {len(sel)} entries; setup {info['setup']} (GTSAM {info['gtsam_version_string']}); "
         f"build reference {refs['build_label']}" + ("" if build_ref else " (missing)") +
         f"; estimate files compared: {'yes (machine of the reference type)' if exact else 'no (other machine type)'}")
    rows = []
    for e in sel:
        eid = e["id"]
        odir = out_dir / eid
        req = estimate.paper_request(eid, odir, overwrite=True)
        p = estimate.run_estimate(req, out_dir / "requests" / f"{eid}.json", bdir, check=False)
        row: Dict[str, object] = {"id": eid, "group": e["group"]}
        if p.returncode != 0:
            row["error"] = p.stderr.strip()
            row["ok"] = False
            rows.append(row)
            echo(f"  {eid}: crest_estimate FAILED: {row['error']}")
            continue
        m = json.loads((odir / "metrics.json").read_text())
        printed = printed_metrics(m)
        row["printed"] = printed
        a = m["aggregate"]
        row["table"] = table_values(e["group"], printed, [a["avg_total_time_ms"], a["std_total_time_ms"]])
        is_x = bool(e.get("extra"))
        b_ent = _ref_entry(build_x if is_x else build_ref, eid)
        o_ent = _ref_entry(other_x if is_x else other_ref, eid)
        row["extra"] = is_x
        row["vs_build"] = _metrics_diff(printed, b_ent)
        row["vs_other"] = _metrics_diff(printed, o_ent)
        row["build_table"] = table_values(e["group"], b_ent["printed"], _time_of(b_ent)) if b_ent else None
        row["other_table"] = table_values(e["group"], o_ent["printed"], _time_of(o_ent)) if o_ent else None
        row["paper"] = paper_row(e)
        if row["paper"] is not None and row["table"] is not None:
            skip = TIMING_COLS_II if e["group"] == "sim" else ()
            cols = COLS_II if e["group"] == "sim" else COLS_III
            row["vs_paper"] = [cols[i] for i, (x, y) in enumerate(zip(row["table"], row["paper"])) if i not in skip and x != y]
        else:
            row["vs_paper"] = None
        ex = exact_x if is_x else exact
        if ex and b_ent is not None:
            row["estimate_vs_build"] = compare_estimate(odir / "estimates.bin", b_ent, e.get("tag"))
        if is_x and b_ent is None:
            row["ok"] = None          # beyond the publication, no reference for this build yet
        else:
            row["ok"] = b_ent is not None and not row["vs_build"] and \
                (not ex or str(row.get("estimate_vs_build", "")).startswith("identical"))
        rows.append(row)
        bl, ol = (refs["build_extra_label"], refs["other_extra_label"]) if is_x else (refs["build_label"], refs["other_label"])
        echo(f"  {eid}{' (beyond the publication)' if is_x else ''}: "
             f"{'no reference' if row['ok'] is None else ('ok' if row['ok'] else 'DIFFERS')}; {bl}: "
             f"{'equal' if b_ent and not row['vs_build'] else ('missing' if not b_ent else 'differs ' + json.dumps(row['vs_build']))}"
             + (f", estimate {row['estimate_vs_build']}" if 'estimate_vs_build' in row else "")
             + f"; {ol}: " + ("missing" if o_ent is None else
                                               ("equal" if not row["vs_other"] else f"{len(row['vs_other'])} line(s) differ"))
             + "; paper: " + ("no table value" if row["vs_paper"] is None else
                           ("equal" if not row["vs_paper"] else "differs in " + ", ".join(row["vs_paper"]))))
        if not keep_outputs:
            shutil.rmtree(odir, ignore_errors=True)
    figures: Dict[str, Dict[str, List[str]]] = {}
    if plots:
        from crest import plotting
        groups = figure_groups(sel, [r["id"] for r in rows if "error" not in r])
        echo(f"figures: {len(groups)} groups in {out_dir / 'figures'}")
        for key, gids in groups.items():
            try:
                figures[key] = plotting.default_figures([out_dir / i for i in gids], out_dir / "figures" / key,
                                                        formats=tuple(plot_formats))
                echo(f"  {key} ({', '.join(gids)}): {sum(len(v) for v in figures[key].values())} files")
            except ValueError as exc:
                echo(f"  {key}: no figures ({exc})")
    report = {"schema": REPORT_SCHEMA, "created": _dt.datetime.now(_dt.timezone.utc).isoformat(timespec="seconds"),
              "crest_info": info, "build_reference": str(refs["build"]), "build_label": refs["build_label"],
              "other_reference": str(refs["other"]), "other_label": refs["other_label"],
              "extra_labels": [refs["build_extra_label"], refs["other_extra_label"]],
              "estimate_files_compared": exact, "entries": rows, "figures": figures,
              "passed": bool(rows) and all(r["ok"] is not False for r in rows) and any(r["ok"] for r in rows)}
    (out_dir / "paper_reproduce.json").write_text(json.dumps(report, indent=1, default=str) + "\n")
    md = markdown_report(report)
    (out_dir / "paper_reproduce.md").write_text(md)
    echo("")
    echo(md)
    return report


def _cell(x: str, b: Optional[str], o: Optional[str], s: Optional[str], timing: bool, labels: Tuple[str, str]) -> str:
    notes = []
    if b is not None and b != x:
        notes.append(f"{labels[0]} {b}")
    if o is not None and o != x:
        notes.append(f"{labels[1]} {o}")
    if s is not None and s != x and not timing:
        notes.append(f"paper {s}")
    return x if not notes else f"**{x}** ({'; '.join(notes)})"


def _other_lines(rows: Sequence[dict], other: str, other_x: str) -> List[str]:
    """Summary lines on the other setup's reference, counted over the entries that have one."""
    out = []
    for xflag, lab, what in ((False, other, "Entries"), (True, other_x, "Entries beyond the publication")):
        sel = [r for r in rows if bool(r.get("extra")) == xflag]
        have = [r for r in sel if r.get("other_table") is not None]
        if not sel:
            continue
        line = f"- {what} whose printed metrics differ from {lab}: {sum(1 for r in have if r.get('vs_other'))} of {len(have)}"
        if len(have) < len(sel):
            line += f" ({len(sel) - len(have)} without a {lab} reference)"
        out.append(line + ".")
    return out


def markdown_report(report: dict) -> str:
    labels = (report["build_label"], report["other_label"])
    L = ["# crest paper reproduce", "",
         f"Setup `{report['crest_info']['setup']}`, GTSAM {report['crest_info']['gtsam_version_string']}, "
         f"{report['crest_info']['machine'].get('cpu_model', '')}. Build reference: {labels[0]}; other reference: "
         f"{labels[1]}; paper: Tables II and III of [Ticozzi2026] (Table III groups P, M, D mapped to tags 123, 567, 91011).",
         "A cell shows the crest value; where a reference prints another value it follows in parentheses. "
         "Timing columns are this machine's times and are not compared with the paper.", ""]
    xlabels = tuple(report.get("extra_labels") or labels)
    for group, cols, title, xflag in (
            ("sim", COLS_II, "Simulation (paper Table II)", False),
            ("sensitivity", COLS_II, "Noise sensitivity, S1 (paper Sec. IV-E; no table in the paper)", False),
            ("exp", COLS_III, "Experiments (paper Table III)", False),
            ("exp", COLS_III, "Experiments beyond the publication (parallel-routing runs; no paper values; "
                              f"references: {xlabels[0]}, {xlabels[1]})", True)):
        rows = [r for r in report["entries"] if r["group"] == group and bool(r.get("extra")) == xflag]
        if not rows:
            continue
        L += [f"## {title}", "", "| Entry | " + " | ".join(cols) + " |", "|---|" + "---|" * len(cols)]
        for r in rows:
            if r.get("table") is None:
                L.append(f"| {r['id']} | " + ("crest_estimate failed" if "error" in r else "no tip direction") +
                         " |" + " |" * (len(cols) - 1))
                continue
            cells = []
            for i, x in enumerate(r["table"]):
                timing = group != "exp" and i in TIMING_COLS_II
                b = r["build_table"][i] if r.get("build_table") and not timing else None
                o = r["other_table"][i] if r.get("other_table") and not timing else None
                s = r["paper"][i] if r.get("paper") else None
                cells.append(_cell(x, b, o, s, timing, xlabels if xflag else labels))
            L.append(f"| {r['id']} | " + " | ".join(cells) + " |")
        L.append("")
    n = len(report["entries"])
    ok = sum(1 for r in report["entries"] if r["ok"])
    noref = [r["id"] for r in report["entries"] if r["ok"] is None]
    L += ["## Summary", "",
          f"- {ok} of {n} entries reproduce {labels[0]} (printed metrics" +
          (", estimate files" if report["estimate_files_compared"] else "") + ")" +
          (f"; the entries beyond the publication are compared with the {xlabels[0]} run of crest_estimate" if any(r.get("extra") for r in report["entries"]) else "") + ".",
          *( [f"- Without a reference for this build: {', '.join(noref)}."] if noref else []),
          *_other_lines(report["entries"], labels[1], xlabels[1]),
          f"- Entries with a paper table row whose accuracy or iteration cells differ from the paper: "
          f"{sum(1 for r in report['entries'] if r.get('vs_paper'))} of "
          f"{sum(1 for r in report['entries'] if r.get('vs_paper') is not None)}.", ""]
    return "\n".join(L)
