#!/usr/bin/env python3
"""Print, as bash assignments, the GTSAM commit, compiler, and CMake options recorded in
references/published_gtsam.json (used by scripts/build_gtsam_published.sh).
User options only: GTSAM_COMPILE_* and GTSAM_CMAKE_* are derived by GTSAM's CMake from them."""
import json
import shlex
import sys

rec = json.load(open(sys.argv[1]))["gtsam"]
cache = rec["build_cache"]
skip = {"GTSAM_BINARY_DIR", "GTSAM_SOURCE_DIR", "GTSAM_IS_TOP_LEVEL", "GTSAM_SHARED_LIB"}
derived = ("GTSAM_COMPILE_", "GTSAM_CMAKE_")
opts = [f"-D{k}={v}" for k, v in sorted(cache.items())
        if k.startswith("GTSAM_") and k not in skip and not k.startswith(derived)
        and not k.endswith(("-ADVANCED", "-STRINGS"))]
for k in ("CMAKE_BUILD_TYPE", "CMAKE_OSX_ARCHITECTURES", "CMAKE_POLICY_VERSION_MINIMUM"):
    if cache.get(k):
        opts.append(f"-D{k}={cache[k]}")
print("GTSAM_COMMIT=" + shlex.quote(rec["source"]["head"]))
print("GTSAM_OPTS=(" + " ".join(shlex.quote(o) for o in opts) + ")")
print("GTSAM_CXX=" + shlex.quote(cache.get("CMAKE_CXX_COMPILER", "/usr/bin/c++")))
