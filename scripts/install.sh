#!/usr/bin/env bash
# Install crest in the default setup: conda environment `crest`,
# CMake build with the `conda` preset, C++ tests, the Python package (editable, from this repository),
# Python tests, and `crest doctor`. Run from the repository root.
#   bash scripts/install.sh            # create the environment if missing, build, test
set -euo pipefail
cd "$(dirname "$0")/.."
ENV_NAME="${CREST_ENV:-crest}"
CONDA="${CONDA_EXE:-$(command -v conda || echo "$HOME/miniforge3/bin/conda")}"
[ -x "$CONDA" ] || { echo "conda not found; install Miniforge (https://conda-forge.org/download/)"; exit 1; }

case "$(uname -s)-$(uname -m)" in
  Darwin-arm64) LOCK=env/explicit-osx-arm64.txt ;;
  Linux-x86_64) LOCK=env/explicit-linux-64.txt ;;
  *) LOCK="" ;;
esac

if "$CONDA" env list | awk '{print $1}' | grep -qx "$ENV_NAME"; then
  echo "environment $ENV_NAME exists; leaving it unchanged"
elif [ -n "$LOCK" ] && [ -f "$LOCK" ]; then
  "$CONDA" create -y -n "$ENV_NAME" --file "$LOCK"
else
  echo "no lock file for this platform: creating $ENV_NAME from environment.yml (not the locked environment)"
  "$CONDA" env create -n "$ENV_NAME" -f environment.yml
fi

RUN=("$CONDA" run --no-capture-output -n "$ENV_NAME")
"${RUN[@]}" cmake --preset conda
"${RUN[@]}" cmake --build --preset conda
"${RUN[@]}" ctest --preset conda
# Python package: editable install from the repository (presets, datasets, and reference results
# live here); setuptools comes from the locked environment, hence no build isolation and no
# dependency resolution by pip.
"${RUN[@]}" python -m pip install --no-build-isolation --no-deps -e python
"${RUN[@]}" python -m pytest -q python/tests
"${RUN[@]}" crest doctor
echo "crest built in build/conda and installed in the environment $ENV_NAME; tests passed"
echo "use it with: conda activate $ENV_NAME && crest --help"
