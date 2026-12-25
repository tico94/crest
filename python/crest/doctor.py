"""`crest doctor`: installation check with remediation hints.

Checks, in order: the Python version and packages; the C++ applications and `crest_info` (setup,
GTSAM version, solvers); the shipped datasets against their manifests; MATLAB (optional, for
`crest gt generate`); Blender (optional, for `crest render`; verified version 4.2.5 LTS).
A failed required check makes the exit status 1; optional tools only warn.
"""

from __future__ import annotations

import glob
import importlib
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Callable, List, Optional, Tuple, Union

from crest import datasets, estimate, gt

PathLike = Union[str, Path]
OK, WARN, FAIL = "ok", "warn", "FAIL"
REQUIRED_PY = ("numpy", "yaml", "pydantic")
OPTIONAL_PY = ("matplotlib", "scipy", "PIL")
EXPECTED_GTSAM = {"default": "4.3.0", "published": "4.3a0"}


def find_blender(explicit: Optional[PathLike] = None) -> Optional[Path]:
    if explicit:
        return Path(explicit)
    p = shutil.which("blender")
    if p:
        return Path(p)
    cands = sorted(glob.glob("/Applications/Blender*.app/Contents/MacOS/Blender")) + \
        sorted(glob.glob(str(Path.home() / "Applications" / "Blender*.app" / "Contents" / "MacOS" / "Blender")))
    return Path(cands[0]) if cands else None


def checks(bin_directory: Optional[PathLike] = None, verify_data: bool = True, matlab: Optional[PathLike] = None,
           blender: Optional[PathLike] = None, probe_versions: bool = False) -> List[Tuple[str, str, str, str]]:
    """(status, item, detail, hint) for every check."""
    out: List[Tuple[str, str, str, str]] = []
    v = sys.version_info
    out.append((OK if v >= (3, 10) else FAIL, "python", f"{sys.executable} {v.major}.{v.minor}.{v.micro}",
                "use the Python of the crest environment (conda activate crest)"))
    for mod in REQUIRED_PY + OPTIONAL_PY:
        try:
            m = importlib.import_module(mod)
            out.append((OK, f"python package {mod}", getattr(m, "__version__", "present"), ""))
        except ImportError:
            req = mod in REQUIRED_PY
            out.append((FAIL if req else WARN, f"python package {mod}", "missing",
                        "recreate the environment from env/explicit-<platform>.txt (scripts/install.sh)"))
    bdir = estimate.bin_dir(bin_directory)
    missing = [a for a in ("crest_synthesize", "crest_estimate", "crest_info", "crest_validate", "crest_dump")
               if not (bdir / a).is_file()]
    out.append((FAIL if missing else OK, "C++ applications", f"{bdir}" + (f"; missing {', '.join(missing)}" if missing else ""),
                "build them: cmake --preset conda && cmake --build build/conda (or scripts/install.sh), "
                "or point CREST_BIN_DIR at a build's bin folder"))
    if not missing:
        try:
            info = estimate.crest_info(bdir)
            want = EXPECTED_GTSAM.get(info["setup"])
            good = info["gtsam_version_string"] == want
            out.append((OK if good else FAIL, "crest_info",
                        f"setup {info['setup']}, GTSAM {info['gtsam_version_string']}, {info['compiler']}, "
                        f"proposed: {info['linear_solver']['proposed']}",
                        f"the {info['setup']} setup needs GTSAM {want}"))
            if info["setup"] == "published":
                out.append((WARN, "setup", "published setup: reproduces the reference publication, not the supported "
                            "user configuration", ""))
        except (subprocess.CalledProcessError, OSError, ValueError) as e:
            out.append((FAIL, "crest_info", f"does not run: {e}",
                        "missing shared libraries: rebuild in the crest environment (RPATH points to its lib folder)"))
    if verify_data:
        try:
            for d in datasets.list_datasets():
                probs = datasets.verify(d)
                out.append((OK if not probs else FAIL, f"dataset {d.name}",
                            "verified against manifest.yaml" + (" (local only)" if d.manifest.local_only else "")
                            if not probs else "; ".join(probs[:3]),
                            "restore the dataset folder from git (git checkout -- data/)"))
        except Exception as e:  # noqa: BLE001 (any manifest problem is reported, not raised)
            out.append((FAIL, "datasets", str(e), "restore data/ from git"))
    ml = gt.find_matlab(matlab)
    out.append((OK if ml else WARN, "MATLAB (optional)", str(ml) if ml else "not found",
                "needed only for crest gt generate: MATLAB with the Optimization Toolbox; pass --matlab PATH"))
    from crest.blender import driver as bdriver
    try:
        ex = bdriver.find(blender, check_version=probe_versions)
        detail = ("bpy module: " if ex.kind == "bpy" else "") + str(ex.path)
        status = OK
        if probe_versions:
            detail += f" ({ex.version or 'version not read'})"
            if ex.version and not ex.version.startswith("4.2"):
                status = WARN
                detail += "; untested version"
    except bdriver.BlenderNotFound:
        status, detail = WARN, "not found"
    out.append((status, "Blender (optional)", detail,
                "needed only for crest render: Blender 4.2 LTS, verified with 4.2.5 LTS; pass --blender PATH "
                "(or --bpy-python for a Python 3.11 interpreter with bpy==4.2.*)"))
    return out


def run(echo: Callable[[str], None] = print, **kw) -> int:
    res = checks(**kw)
    for status, item, detail, hint in res:
        echo(f"[{status:>4}] {item}: {detail}")
        if status != OK and hint:
            echo(f"       hint: {hint}")
    n_fail = sum(1 for r in res if r[0] == FAIL)
    echo(f"crest doctor: {len(res)} checks, {n_fail} failed, {sum(1 for r in res if r[0] == WARN)} warning(s)")
    return 1 if n_fail else 0
