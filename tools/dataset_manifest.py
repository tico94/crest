#!/usr/bin/env python3
"""Check or refresh the `files:` entries of dataset manifests.

    python3 tools/dataset_manifest.py check  [DATASET_DIR ...]   # default: every data/*/*/
    python3 tools/dataset_manifest.py update DATASET_DIR ...

`update` rewrites only the `bytes:` and `sha256:` values of the one-line entries under `files:`,
keeping the rest of the file (comments, order) unchanged. `check` runs crest.datasets.verify on each
dataset and exits 1 on any problem. Run with the Python of the `crest` environment.
"""

import argparse
import hashlib
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))

BLOCK_PATH = re.compile(r"^(    path: )(\S+)$")
BLOCK_FORMAT = re.compile(r"^    format: \w+$")
BLOCK_BYTES = re.compile(r"^(    bytes: )(\d+)$")
BLOCK_SHA = re.compile(r"^(    sha256: )([0-9a-f]{64})$")
ENTRY = re.compile(r"^(  \w+: \{path: )([^,]+)(, format: \w+, bytes: )(\d+)(, sha256: )([0-9a-f]{64})(\}.*)$")


def update(d: Path) -> int:
    man = d / "manifest.yaml"
    lines = man.read_text().splitlines(keepends=True)
    changed = 0
    for i, line in enumerate(lines):
        m = ENTRY.match(line.rstrip("\n"))
        if not m:
            continue
        p = d / m.group(2)
        data = p.read_bytes()
        new = (m.group(1) + m.group(2) + m.group(3) + str(len(data)) + m.group(5)
               + hashlib.sha256(data).hexdigest() + m.group(7) + "\n")
        if new != line:
            lines[i] = new
            changed += 1
    # block-style entries (written by crest.gt.package): path, format, bytes, sha256 on their own lines
    for i, line in enumerate(lines):
        m = BLOCK_PATH.match(line.rstrip("\n"))
        if not m or i + 3 >= len(lines):
            continue
        mb, ms = BLOCK_BYTES.match(lines[i + 2].rstrip("\n")), BLOCK_SHA.match(lines[i + 3].rstrip("\n"))
        if not (BLOCK_FORMAT.match(lines[i + 1].rstrip("\n")) and mb and ms):
            continue
        data = (d / m.group(2)).read_bytes()
        nb = mb.group(1) + str(len(data)) + "\n"
        ns = ms.group(1) + hashlib.sha256(data).hexdigest() + "\n"
        if (nb, ns) != (lines[i + 2], lines[i + 3]):
            lines[i + 2], lines[i + 3] = nb, ns
            changed += 1
    man.write_text("".join(lines))
    return changed


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("command", choices=["check", "update"])
    ap.add_argument("dirs", nargs="*")
    a = ap.parse_args()
    if a.command == "update":
        if not a.dirs:
            ap.error("update needs dataset folders")
        for d in a.dirs:
            print(f"{d}: {update(Path(d))} entries changed")
        return 0
    from crest import datasets

    dsets = datasets.list_datasets()
    if a.dirs:
        wanted = {Path(d).resolve() for d in a.dirs}
        dsets = [x for x in dsets if x.path.resolve() in wanted]
    bad = 0
    for ds in dsets:
        problems = datasets.verify(ds)
        print(f"{ds.name}: {'ok' if not problems else 'FAILED'}")
        for p in problems:
            print(f"  {p}")
        bad += bool(problems)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
