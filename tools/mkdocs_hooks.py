"""MkDocs hooks of the documentation site (mkdocs.yml).

on_post_build runs Doxygen with cpp/Doxyfile and writes the C++ API reference into
<site_dir>/api/cpp-reference/. The Doxyfile sets WARN_AS_ERROR = FAIL_ON_WARNINGS, so a Doxygen
warning fails the build, as a strict MkDocs build fails on its own warnings.
"""
from __future__ import annotations

import os
import shutil
import subprocess
from pathlib import Path

from mkdocs.exceptions import PluginError


def on_post_build(config, **kwargs):
    root = Path(config["config_file_path"]).resolve().parent
    out = Path(config["site_dir"]).resolve() / "api" / "cpp-reference"
    doxygen = shutil.which("doxygen")
    if doxygen is None:
        raise PluginError("doxygen not found: build the documentation in the docs environment (env/docs.yml)")
    shutil.rmtree(out, ignore_errors=True)
    out.mkdir(parents=True)
    # OUTPUT_DIRECTORY of the Doxyfile is overridden through stdin so that site_dir is honored.
    cfg = (root / "cpp" / "Doxyfile").read_text() + f"\nOUTPUT_DIRECTORY = {out}\n"
    proc = subprocess.run([doxygen, "-"], input=cfg, text=True, cwd=root, capture_output=True,
                          env=dict(os.environ))
    msg = (proc.stdout + proc.stderr).strip()
    if proc.returncode != 0 or "warning" in msg.lower() or "error" in msg.lower():
        raise PluginError(f"Doxygen failed (exit {proc.returncode}):\n{msg}")
