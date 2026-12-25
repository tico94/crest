"""Shared fixtures of the Python tests."""

import os
import shutil
import subprocess
import json
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
DATA = REPO / "data"

# A relative CREST_BIN_DIR (as in the Mac scripts: build/conda/bin) is relative to the folder pytest
# starts in; tests that change the working directory need it absolute.
if os.environ.get("CREST_BIN_DIR"):
    os.environ["CREST_BIN_DIR"] = str(Path(os.environ["CREST_BIN_DIR"]).resolve())


def bin_dir():
    """`$CREST_BIN_DIR`, else build/conda/bin of the repository."""
    return Path(os.environ.get("CREST_BIN_DIR", REPO / "build" / "conda" / "bin"))


@pytest.fixture(scope="session")
def crest_dump():
    exe = bin_dir() / "crest_dump"
    if not exe.is_file():
        pytest.skip(f"crest_dump not built ({exe}); set CREST_BIN_DIR")

    def run(fmt, path):
        out = subprocess.run([str(exe), "--format", fmt, str(path)], capture_output=True, text=True)
        if out.returncode != 0:
            raise RuntimeError(f"crest_dump failed ({out.returncode}): {out.stderr.strip()}")
        return json.loads(out.stdout)

    return run
