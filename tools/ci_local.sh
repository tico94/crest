#!/usr/bin/env bash
# Continuous integration on a local machine (macOS arm64 or Linux x86_64). Everything happens in a
# work folder:
#   1. a clone of the committed state of this repository (the clone command of README.md, with this
#      repository in place of the remote);
#   2. a fresh Miniforge (conda) in the work folder, so that no existing environment is used;
#   3. the installation of README.md and docs/installation.md, word for word (scripts/install.sh,
#      then the manual route of docs/installation.md in a recreated environment);
#   4. the documentation environment, the strict documentation build, and the documentation tests
#      with that build.
# The installation commands of the documentation must appear verbatim in this file
# (python/tests/test_docs.py checks it).
#   bash tools/ci_local.sh [WORK]          # WORK defaults to a new temporary folder
set -euo pipefail
SRC=$(cd "$(dirname "$0")/.." && pwd)
WORK=${1:-$(mktemp -d "${TMPDIR:-/tmp}/crest-ci.XXXXXX")}
mkdir -p "$WORK"
LOG="$WORK/ci_local.log"
exec > >(tee -a "$LOG") 2>&1
START=$(date +%s)
step() { echo; echo "=== $1 ($(( $(date +%s) - START )) s)"; }

step "Miniforge"
case "$(uname -s)-$(uname -m)" in
  Darwin-arm64) MF=Miniforge3-MacOSX-arm64.sh ;;
  Linux-x86_64) MF=Miniforge3-Linux-x86_64.sh ;;
  *) echo "unsupported platform $(uname -s)-$(uname -m)"; exit 1 ;;
esac
curl -fsSL -o "$WORK/$MF" "https://github.com/conda-forge/miniforge/releases/latest/download/$MF"
bash "$WORK/$MF" -b -p "$WORK/miniforge" >/dev/null
export PATH="$WORK/miniforge/bin:$PATH"
export CONDA_EXE="$WORK/miniforge/bin/conda"
# Keep the machine's own conda configuration and environments out of the run.
: > "$WORK/condarc"
export CONDARC="$WORK/condarc" CONDA_ENVS_PATH="$WORK/miniforge/envs" CONDA_PKGS_DIRS="$WORK/miniforge/pkgs"
export PYTHONNOUSERSITE=1
unset CREST_BIN_DIR CREST_GOLDEN_DIR CREST_PUBLISHED_GTSAM_DIR
eval "$(conda shell.bash hook)"

step "clone of $SRC at $(git -C "$SRC" rev-parse --short HEAD)"
cd "$WORK"
git() {
  if [ "$*" = "clone https://github.com/tico94/crest.git" ]; then command git clone -q "$SRC" crest; else command git "$@"; fi
}
git clone https://github.com/tico94/crest.git
unset -f git
cd crest

step "installation script (README.md, docs/installation.md)"
bash scripts/install.sh
conda activate crest
crest doctor

step "manual installation (docs/installation.md)"
conda deactivate
conda env remove -y -n crest
case "$(uname -s)" in
  Darwin)
    conda create -y -n crest --file env/explicit-osx-arm64.txt
    ;;
  Linux)
    conda create -y -n crest --file env/explicit-linux-64.txt
    ;;
esac
conda activate crest
cmake --preset conda
cmake --build --preset conda
ctest --preset conda
python -m pip install --no-build-isolation --no-deps -e python
python -m pytest -q python/tests

step "documentation"
case "$(uname -s)" in
  Darwin)
    conda create -y -n crest-docs --file env/docs-explicit-osx-arm64.txt
    ;;
  Linux)
    conda create -y -n crest-docs --file env/docs-explicit-linux-64.txt
    ;;
esac
conda run -n crest-docs mkdocs build --strict
CREST_MKDOCS="$(conda run -n crest-docs which mkdocs)" python -m pytest -q python/tests/test_docs.py

step "done"
echo "ci_local: passed in $(( $(date +%s) - START )) s; work folder $WORK; log $LOG"
