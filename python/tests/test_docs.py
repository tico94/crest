"""Documentation tests: every command of the user documentation is executed or checked.

The documentation is README.md, docs/*.md, and docs/api/*.md. Every fenced block has a language;
every `bash`, `sh`, `console`, or `python` block carries a marker on the line before it:

    <!-- docs-test: run [needs=blender|matlab] [setup=NAME] -->   executed here
    <!-- docs-test: usage -->            command synopses: every --option must appear in --help
    <!-- docs-test: ci -->               installation commands: verbatim in tools/ci_local.sh
    <!-- docs-test: mac-published -->    published-setup recipe (macOS arm64 only; run by hand)
    <!-- docs-test: file=PATH -->        (yaml blocks) the block equals PATH without its leading comments

`run` blocks of one page run in order, in a scratch folder per page that links the repository's
configs/, data/, references/, docs/, tools/, scripts/, env/, and build/, with the C++ applications
of $CREST_BIN_DIR (or build/conda/bin). Further checks: the style of the pages, citations in the
source headers, and the strict MkDocs build when $CREST_MKDOCS names the mkdocs of the documentation
environment.
"""

from __future__ import annotations

import os
import re
import shlex
import shutil
import subprocess
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional

import pytest

from conftest import REPO, bin_dir

USER_PAGES = [REPO / "README.md"] + sorted((REPO / "docs").glob("*.md")) + sorted((REPO / "docs" / "api").glob("*.md"))
COMMAND_LANGS = {"bash", "sh", "console", "python"}
MARKER = re.compile(r"^\s*<!--\s*docs-test:\s*(.*?)\s*-->\s*$")
FENCE = re.compile(r"^(\s*)```(.*)$")
KINDS = {"run", "usage", "ci", "mac-published"}
LINKED = ("configs", "data", "references", "docs", "tools", "build", "scripts", "env")


@dataclass
class Block:
    path: Path
    line: int
    lang: str
    code: str
    kind: Optional[str] = None
    opts: Dict[str, str] = field(default_factory=dict)

    @property
    def where(self) -> str:
        return f"{self.path.relative_to(REPO)}:{self.line}"


def parse_blocks(path: Path) -> List[Block]:
    lines = path.read_text().splitlines()
    blocks, i = [], 0
    while i < len(lines):
        m = FENCE.match(lines[i])
        if not m:
            i += 1
            continue
        indent, lang = m.group(1), m.group(2).strip()
        j = i + 1
        body = []
        while j < len(lines) and not (lines[j].strip() == "```" and lines[j].startswith(indent)):
            body.append(lines[j][len(indent):] if lines[j].startswith(indent) else lines[j])
            j += 1
        prev = next((lines[k] for k in range(i - 1, -1, -1) if lines[k].strip()), "")
        b = Block(path, i + 1, lang, "\n".join(body))
        mm = MARKER.match(prev)
        if mm:
            parts = mm.group(1).split()
            for p in parts:
                if "=" in p:
                    k, v = p.split("=", 1)
                    b.opts[k] = v
                else:
                    b.kind = p
        blocks.append(b)
        i = j + 1
    return blocks


ALL_BLOCKS = [b for p in USER_PAGES for b in parse_blocks(p)]


def _id(b: Block) -> str:
    return b.where


# ---------------------------------------------------------------------------------------------
# Classification


def test_every_block_has_a_language_and_every_command_a_marker():
    problems = []
    for b in ALL_BLOCKS:
        if not b.lang:
            problems.append(f"{b.where}: fenced block without a language")
        elif b.lang in COMMAND_LANGS and b.kind not in KINDS:
            problems.append(f"{b.where}: {b.lang} block without a docs-test marker (run, usage, ci, mac-published)")
        elif b.kind is not None and b.kind not in KINDS:
            problems.append(f"{b.where}: unknown docs-test kind {b.kind!r}")
        unknown = set(b.opts) - {"needs", "setup", "file"}
        if unknown:
            problems.append(f"{b.where}: unknown options {sorted(unknown)}")
    assert not problems, "\n".join(problems)


def _lines(code: str) -> List[str]:
    out = []
    for ln in code.splitlines():
        ln = ln.split(" #")[0].rstrip() if not ln.lstrip().startswith("#") else ""
        if ln.strip():
            out.append(ln.strip())
    return out


@pytest.mark.parametrize("kind,script", [("ci", "tools/ci_local.sh")])
def test_ci_commands_are_in_their_scripts(kind, script):
    text = (REPO / script).read_text()
    script_lines = {ln.strip() for ln in text.splitlines()}
    missing = [f"{b.where}: {ln}" for b in ALL_BLOCKS if b.kind == kind for ln in _lines(b.code) if ln not in script_lines]
    assert not missing, f"commands missing from {script} (verbatim, one per line):\n" + "\n".join(missing)


def test_yaml_blocks_equal_their_files():
    def strip_leading_comments(t: str) -> str:
        ls = t.splitlines()
        while ls and (ls[0].startswith("#") or not ls[0].strip()):
            ls.pop(0)
        return "\n".join(ls).rstrip()

    checked = [b for b in ALL_BLOCKS if "file" in b.opts]
    assert checked, "no file= blocks"
    for b in checked:
        assert strip_leading_comments(b.code) == strip_leading_comments((REPO / b.opts["file"]).read_text()), b.where


# ---------------------------------------------------------------------------------------------
# Usage synopses


def _usage_program(line: str) -> List[str]:
    toks = shlex.split(line.split(" [")[0]) if "[" in line else shlex.split(line)
    if toks[0] == "crest":
        sub = [t for t in toks[1:3] if not t.startswith("-") and t.upper() != t and not t.endswith((".yaml", ".json"))]
        return ["crest"] + sub[:2]
    if toks[0].startswith("crest_"):
        return [str(bin_dir() / toks[0])]
    if toks[0] in ("python", "python3") and toks[1].startswith("tools/"):
        return [sys.executable, str(REPO / toks[1])]
    raise AssertionError(f"unknown program in usage line: {line}")


def _usage_lines(code: str) -> List[str]:
    """Synopsis lines; a line that starts with `[` continues the previous one."""
    out: List[str] = []
    for ln in _lines(code):
        if ln.startswith("[") and out:
            out[-1] += " " + ln
        else:
            out.append(ln)
    return out


USAGE_LINES = [(b, ln) for b in ALL_BLOCKS if b.kind == "usage" for ln in _usage_lines(b.code)]


@pytest.mark.parametrize("block,line", USAGE_LINES, ids=[f"{b.where}:{ln.split()[0]}" for b, ln in USAGE_LINES])
def test_usage_options_exist(block, line):
    prog = _usage_program(line)
    if prog[0] != "crest" and not Path(prog[0]).exists() and prog[0] != sys.executable:
        pytest.skip(f"{prog[0]} not built")
    if prog[0] == "crest" and shutil.which("crest") is None:
        prog = [sys.executable, "-m", "crest.cli"] + prog[1:]
    out = subprocess.run(prog + ["--help"], capture_output=True, text=True, cwd=REPO,
                         env=dict(os.environ, CREST_BIN_DIR=str(bin_dir())))
    text = out.stdout + out.stderr
    assert out.returncode in (0, 2), f"{prog} --help failed: {text}"
    opts = set(re.findall(r"(?<![\w-])(--[a-z][a-z0-9-]*)", line))
    missing = sorted(o for o in opts if o not in text)
    assert not missing, f"{block.where}: options not in `{' '.join(prog)} --help`: {missing}"


# ---------------------------------------------------------------------------------------------
# Executed blocks


def _setup(name: str, cwd: Path) -> None:
    if name == "s3_results":
        if not (cwd / "results" / "S3" / "M2_fem_linear" / "metrics.json").is_file():
            _sh("crest run configs/runs/S3.yaml", cwd)
    elif name in ("experimental_csv", "experimental_csv_packaged"):
        from crest import datasets
        from crest.io import binary
        runs = binary.read_exp_posdir(datasets.load("uiuc_tdcr").file("runs"))[:3]
        if not (cwd / "my_disks.csv").is_file():
            with open(cwd / "my_disks.csv", "w") as f:
                f.write("run_id,s_m,x_m,y_m,z_m,tip_x,tip_y,tip_z\n")
                for r in runs:
                    for s, p in zip(r.s, r.positions):
                        tip = [repr(float(v)) for v in r.tip_direction] if r.has_tip_direction else ["", "", ""]
                        f.write(",".join([str(r.run_id), repr(float(s))] + [repr(float(v)) for v in p] + tip) + "\n")
        if name == "experimental_csv_packaged":
            assert (cwd / "my_tdcr" / "manifest.yaml").is_file(), "the packaging block of the page must run first"
            (cwd / "my_run.yaml").write_text(
                "schema: crest/run/v1\nname: E2_mine\ndata: {mode: experimental, dataset: my_tdcr}\nscenario: E2\n"
                "methods: [proposed-vs-baseline]\noutput: {directory: results/E2_mine, overwrite: true}\n")
    else:
        raise AssertionError(f"unknown setup {name!r}")


def _env() -> dict:
    env = dict(os.environ, CREST_BIN_DIR=str(bin_dir()), MPLBACKEND="Agg", PYTHONUNBUFFERED="1")
    env["PATH"] = str(Path(sys.executable).parent) + os.pathsep + env.get("PATH", "")
    return env


def _sh(code: str, cwd: Path) -> None:
    out = subprocess.run(["bash", "-e", "-o", "pipefail", "-c", code], cwd=cwd, env=_env(),
                         capture_output=True, text=True, timeout=1800)
    assert out.returncode == 0, f"command failed ({out.returncode}):\n{code}\n--- stdout\n{out.stdout[-4000:]}\n--- stderr\n{out.stderr[-4000:]}"


def _py(code: str, cwd: Path) -> None:
    out = subprocess.run([sys.executable, "-c", code], cwd=cwd, env=_env(), capture_output=True, text=True, timeout=1800)
    assert out.returncode == 0, f"python block failed:\n{code}\n--- stdout\n{out.stdout[-4000:]}\n--- stderr\n{out.stderr[-4000:]}"


def _available(tool: str) -> bool:
    if tool == "blender":
        from crest.blender import driver
        try:
            driver.find(None, None)
            return True
        except Exception:
            return False
    if tool == "matlab":
        from crest import gt
        return gt.find_matlab() is not None
    raise AssertionError(f"unknown requirement {tool!r}")


RUN_PAGES = sorted({b.path for b in ALL_BLOCKS if b.kind == "run"})


@pytest.mark.parametrize("page", RUN_PAGES, ids=[str(p.relative_to(REPO)) for p in RUN_PAGES])
def test_run_blocks(page, tmp_path):
    if not (bin_dir() / "crest_estimate").is_file():
        pytest.skip("C++ applications not built; set CREST_BIN_DIR")
    for name in LINKED:
        if (REPO / name).exists():
            (tmp_path / name).symlink_to(REPO / name)
    skipped = []
    for b in [b for b in ALL_BLOCKS if b.path == page and b.kind == "run"]:
        need = b.opts.get("needs")
        if need and not _available(need):
            skipped.append(f"{b.where} (needs {need})")
            continue
        if "setup" in b.opts:
            _setup(b.opts["setup"], tmp_path)
        (_py if b.lang == "python" else _sh)(b.code, tmp_path)
    if skipped:
        pytest.skip("blocks skipped: " + "; ".join(skipped))


# ---------------------------------------------------------------------------------------------
# Release markers, style, citations, links


FORBIDDEN = [
    (re.compile("—"), "em dash"),
    (re.compile(r"IMPLEMENTATION[_]SPEC"), "reference to a private development document"),
    (re.compile(r"\b[DRIAQX][0-9]+\b"), "identifier of the developer notes"),
    (re.compile(r"\bG[1-9][0-9]*\b"), "gotcha identifier"),
    (re.compile(r"\bS[4-9]\b"), "source identifier"),
    (re.compile(r"\bPhase [0-9]+\b"), "implementation phase"),
    (re.compile(r"\bLorenzo\b"), "personal name (write: the authors)"),
    (re.compile(r"\b(V1|G0)\b|\bgolden\b|[Ll]egacy|research code|developer notes"),
     "development vocabulary (write: published setup, default setup, reference results)"),
    (re.compile(r"[Ss]hape estimat"), "wording (write: state estimation)"),
]


@pytest.mark.parametrize("page", USER_PAGES, ids=[str(p.relative_to(REPO)) for p in USER_PAGES])
def test_user_page_style(page):
    problems = []
    in_code = False
    for n, ln in enumerate(page.read_text().splitlines(), 1):
        if FENCE.match(ln):
            in_code = not in_code
            continue
        if in_code or MARKER.match(ln) or "RELEASE-TODO" in ln:
            continue
        text = re.sub(r"`[^`]*`", "", ln)            # inline code (file names, identifiers of code)
        unquoted = re.sub(r'"[^"]*"', "", text)       # quoted titles of cited works
        for rx, what in FORBIDDEN:
            if rx.search(ln if what == "em dash" else unquoted):
                problems.append(f"{page.relative_to(REPO)}:{n}: {what}: {ln.strip()[:120]}")
    assert not problems, "\n".join(problems)


PAPER_LABEL = re.compile(r"\b(M[1-3]|S[1-3]|E[12]|B)\b")


def test_readme_has_no_paper_labels():
    """The labels of the methods and scenarios of [Ticozzi2026] appear only in code, figures, and paths."""
    problems = []
    in_code = False
    for n, ln in enumerate((REPO / "README.md").read_text().splitlines(), 1):
        if FENCE.match(ln):
            in_code = not in_code
            continue
        if in_code or ln.lstrip().startswith(("<!--", "<img", "![", "<p", "</p")):
            continue
        text = re.sub(r"`[^`]*`|\]\([^)]*\)|<[^>]*>", "", ln)
        if PAPER_LABEL.search(text):
            problems.append(f"README.md:{n}: {ln.strip()[:120]}")
    assert not problems, "\n".join(problems)


HEADER_CITATIONS = {
    "core/SoftRobotModel.h": ["Ticozzi2026", "Mathew2025", "Mathew2026", "Magnus1954", "Sola2018"],
    "core/factors/MagnusFactor.h": ["Ticozzi2026", "Mathew2025", "Mathew2026", "Magnus1954", "Sola2018"],
    "core/factors/MagnusStrainFactor.h": ["Ticozzi2026", "Mathew2025", "Mathew2026", "Magnus1954", "Sola2018"],
    "core/factors/LilgePriorFactor.h": ["Lilge2022", "Anderson2015", "Barfoot2014", "Barfoot2024", "Sola2018"],
    "estimators/LilgeBatchEstimator.h": ["Lilge2022", "Anderson2015", "Barfoot2014", "Barfoot2024", "Sola2018"],
    "core/MathUtils.h": ["Lilge2022", "Anderson2015", "Barfoot2014", "Barfoot2024", "Sola2018"],
    "estimators/MagnusBatchEstimator.h": ["Ticozzi2026", "Dellaert2017", "GTSAM"],
}


def test_source_headers_cite_their_references():
    keys = set(re.findall(r'<a id="([a-z0-9]+)"></a>\*\*\[(\w+)\]\*\*', (REPO / "docs" / "citing.md").read_text()))
    known = {k for _, k in keys}
    problems = []
    for f, want in HEADER_CITATIONS.items():
        text = (REPO / "cpp" / "include" / "crest" / f).read_text()
        problems += [f"{f}: [{k}]" for k in want if f"[{k}]" not in text]
        problems += [f"{f}: [{k}] not in docs/citing.md" for k in want if k not in known]
    for f in ("matlab/gt/crest_tdcr_solve_1seg.m", "matlab/third_party/tdcr_modeling/NOTICE.md"):
        if "Rao" not in (REPO / f).read_text():
            problems.append(f"{f}: Rao et al.")
    for f in ("README.md", "CITATION.cff"):
        if "2604.15619" not in (REPO / f).read_text():
            problems.append(f"{f}: reference publication")
    assert not problems, "missing citations:\n" + "\n".join(problems)


def test_keys_cited_in_user_pages_exist():
    known = set(re.findall(r'\*\*\[(\w+)\]\*\*', (REPO / "docs" / "citing.md").read_text()))
    used = set()
    for p in USER_PAGES[1:]:
        used |= set(re.findall(r"\[\[?([A-Z][A-Za-z]+20[0-9]{2}|GTSAM)[\],]", p.read_text()))
    assert used - known == set(), f"keys without entry in docs/citing.md: {sorted(used - known)}"


def test_readme_links_resolve():
    text = (REPO / "README.md").read_text()
    bad = [t for t in re.findall(r"\]\(([^)#\s]+)(?:#[^)]*)?\)", text)
           if not t.startswith(("http://", "https://")) and not (REPO / t).exists()]
    assert not bad, f"README links to missing files: {bad}"


def test_mkdocs_build_strict(tmp_path):
    exe = os.environ.get("CREST_MKDOCS")
    if not exe:
        pytest.skip("MkDocs not available (set CREST_MKDOCS to the mkdocs of the docs environment)")
    env = dict(os.environ, NO_MKDOCS_2_WARNING="1")
    env["PATH"] = str(Path(exe).parent) + os.pathsep + env.get("PATH", "")
    out = subprocess.run([exe, "build", "--strict", "-d", str(tmp_path / "site")], cwd=REPO, env=env,
                         capture_output=True, text=True, timeout=900)
    assert out.returncode == 0, out.stdout[-3000:] + out.stderr[-3000:]
    assert (tmp_path / "site" / "api" / "cpp-reference" / "index.html").is_file()
