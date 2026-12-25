#!/usr/bin/env bash
# Rebuild the GTSAM of the published setup (macOS arm64 only).
#
# The results of the reference publication were computed with GTSAM 4.3a0 (borglab/gtsam commit
# d48b1fc8402e28d5b6af8f59cce8dbe87e66cf0c), compiled with Apple Clang (/usr/bin/c++) against Boost
# and TBB from conda-forge, with the CMake options recorded in references/published_gtsam.json.
# This script repeats that build:
#   1. creates the environment `crest-published` from env/published-osx-arm64.txt (the environment
#      in which crest is built for the published setup);
#   2. creates the environment `crest-published-gtsam` from env/published-gtsam-osx-arm64.txt
#      (Boost, TBB, CMake, and Ninja for the GTSAM build);
#   3. clones GTSAM at the recorded commit;
#   4. configures it with Apple Clang, no conda compiler flags, and exactly the recorded options,
#      then builds and installs it into $PREFIX (default ~/.local/crest-published/gtsam);
#   5. prints the value to export as CREST_PUBLISHED_GTSAM_DIR.
# Usage: bash scripts/build_gtsam_published.sh [PREFIX]
set -euo pipefail
cd "$(dirname "$0")/.."
ROOT=$(pwd)
PREFIX="${1:-$HOME/.local/crest-published/gtsam}"
WORK="${CREST_PUBLISHED_WORK:-$HOME/.local/crest-published/src}"
CONDA="${CONDA_EXE:-$(command -v conda || echo "$HOME/miniforge3/bin/conda")}"
RECORD=references/published_gtsam.json

[ "$(uname -s)-$(uname -m)" = "Darwin-arm64" ] || { echo "macOS arm64 only"; exit 1; }
for f in "$RECORD" env/published-osx-arm64.txt env/published-gtsam-osx-arm64.txt; do
  [ -f "$f" ] || { echo "missing $f"; exit 1; }
done

env_prefix() { "$CONDA" env list | awk -v n="$1" '$1==n {print $NF}'; }
for pair in "crest-published:env/published-osx-arm64.txt" "crest-published-gtsam:env/published-gtsam-osx-arm64.txt"; do
  name=${pair%%:*}; lock=${pair#*:}
  if [ -z "$(env_prefix "$name")" ]; then "$CONDA" create -y -n "$name" --file "$lock"; fi
done
GENV=$(env_prefix crest-published-gtsam)

# Source commit and CMake options from the record.
# (a separate script: macOS /bin/bash 3.2 mis-parses here-documents inside $(...))
eval "$(python3 scripts/published_gtsam_options.py "$RECORD")"
echo "GTSAM commit $GTSAM_COMMIT, compiler $GTSAM_CXX, ${#GTSAM_OPTS[@]} recorded options"

mkdir -p "$WORK"
rm -rf "$WORK/gtsam-build"   # always configure from scratch
[ -d "$WORK/gtsam/.git" ] || git clone https://github.com/borglab/gtsam.git "$WORK/gtsam"
git -C "$WORK/gtsam" fetch -q origin "$GTSAM_COMMIT" || true
git -C "$WORK/gtsam" checkout -q --detach "$GTSAM_COMMIT"
test -z "$(git -C "$WORK/gtsam" status --porcelain --untracked-files=no)"

START=$(date +%s)
# No conda activation: the recorded build has empty CMAKE_CXX_FLAGS (Apple Clang, no conda flags).
# CMake and Ninja of the GTSAM build environment, as in the recorded build.
env -u CFLAGS -u CXXFLAGS -u CPPFLAGS -u LDFLAGS -u CC -u CXX \
  "$GENV/bin/cmake" -S "$WORK/gtsam" -B "$WORK/gtsam-build" -G Ninja -DCMAKE_MAKE_PROGRAM="$GENV/bin/ninja" \
    -DCMAKE_CXX_COMPILER="$GTSAM_CXX" -DCMAKE_C_COMPILER="${GTSAM_CXX%c++}cc" \
    -DCMAKE_INSTALL_PREFIX="$PREFIX" -DCMAKE_PREFIX_PATH="$GENV" \
    -DBoost_DIR="$GENV/lib/cmake/Boost-$(ls "$GENV/lib/cmake" | sed -n 's/^Boost-//p' | head -1)" \
    -DTBB_DIR="$GENV/lib/cmake/TBB" \
    "${GTSAM_OPTS[@]}"
"$GENV/bin/cmake" --build "$WORK/gtsam-build"
"$GENV/bin/cmake" --install "$WORK/gtsam-build"
echo "GTSAM built and installed in $(( $(date +%s) - START )) s"
echo "export CREST_PUBLISHED_GTSAM_DIR=$PREFIX/lib/cmake/GTSAM"
