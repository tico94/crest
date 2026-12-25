"""`crest compare`: summary tables of results folders in the layout of [Ticozzi2026, Tables II and III].

Values are those of `metrics.json`, printed as in the summaries of [Ticozzi2026] and then
rounded to two decimals (`crest.paper.table_values`), so a table built from a paper reproduction
equals the printed metrics of the reference it reproduces. Simulated and experimental results go
into separate tables; times are the means and population standard deviations of the total time per
run (ms) on the machine that produced the results.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import List, Sequence, Tuple

from crest import paper, plotting

SIM_COLS = ("Pos. mean (mm)", "Pos. SD", "Pos. max", "Tip mean (%L)", "Tip SD", "Rot. mean (deg)", "Rot. SD",
            "Rot. max", "Time mean (ms)", "Time SD", "Iter. mean", "Iter. SD")
EXP_COLS = ("Pos. mean (mm)", "Pos. SD", "Pos. max", "Tip rot. mean (deg)", "Tip rot. SD", "Tip rot. max")


def rows(results: Sequence[Path]) -> Tuple[List[Tuple[str, Tuple[str, ...]]], List[Tuple[str, Tuple[str, ...]]]]:
    sim, exp = [], []
    for r in results:
        m = json.loads((Path(r) / "metrics.json").read_text())
        a = m["aggregate"]
        name = json.loads((Path(r) / "run.resolved.json").read_text())["request"]["method"]["name"]
        label = plotting.method_label(Path(r), name)
        if m["data_mode"] == "simulated":
            vals = paper.table_values("sim", paper.printed_metrics(m), [a["avg_total_time_ms"], a["std_total_time_ms"]])
            sim.append((label, vals))
        else:
            exp.append((label, paper.table_values("exp", paper.printed_metrics(m))))
    return sim, exp


def _md(cols, data) -> List[str]:
    out = ["| Result | " + " | ".join(cols) + " |", "|---|" + "---|" * len(cols)]
    out += [f"| {lab} | " + " | ".join(v) + " |" for lab, v in data]
    return out


def _tex_escape(s: str) -> str:
    return s.replace("\\", "\\textbackslash{}").replace("_", "\\_").replace("%", "\\%").replace("&", "\\&")


def _latex(cols, data, caption: str) -> List[str]:
    out = ["\\begin{table}[t]", "\\centering", f"\\caption{{{caption}}}",
           "\\begin{tabular}{l" + "r" * len(cols) + "}", "\\toprule",
           "Result & " + " & ".join(_tex_escape(c) for c in cols) + " \\\\", "\\midrule"]
    out += [_tex_escape(lab) + " & " + " & ".join(v) + " \\\\" for lab, v in data]
    out += ["\\bottomrule", "\\end{tabular}", "\\end{table}"]
    return out


def compare_table(results: Sequence[Path], fmt: str = "markdown") -> str:
    sim, exp = rows(results)
    lines: List[str] = []
    for cols, data, cap in ((SIM_COLS, sim, "Simulation results (layout of Table II of [Ticozzi2026])."),
                            (EXP_COLS, exp, "Experimental results (layout of Table III of [Ticozzi2026]).")):
        if not data:
            continue
        lines += (_md(cols, data) if fmt == "markdown" else _latex(cols, data, cap)) + [""]
    return "\n".join(lines)
