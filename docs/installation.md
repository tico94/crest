# Installation

`crest` is installed from its repository into a conda environment that holds every dependency: the C++ compiler, CMake, Ninja, GTSAM 4.3.0, Eigen, Boost, TBB, and the Python packages, all from conda-forge.
This is the only supported installation.
It has been verified on macOS (Apple Silicon) and Linux (x86_64).

## Requirements

- A conda installation, for example [Miniforge](https://conda-forge.org/download/). `scripts/install.sh` uses `$CONDA_EXE`, else `conda` on the `PATH`, else `~/miniforge3/bin/conda`.
- About 3 GB of disk space for the environment and the build (2.8 GB for the environment on Linux x86_64).
- Optional: MATLAB with the Optimization Toolbox, to generate simulated ground truth for new robots ([Robot configurations](robots.md)).
- Optional: Blender 4.2 LTS, for renders ([Blender renders](rendering.md)).

## Install

Clone the repository and run the installation script from its root:

<!-- docs-test: ci -->
```bash
git clone https://github.com/tico94/crest.git
cd crest
bash scripts/install.sh
```

The script:

1. creates the environment `crest` from the lock file of the platform, `env/explicit-osx-arm64.txt` or `env/explicit-linux-64.txt` (on other platforms, from `environment.yml`, with a message that the result is not the locked environment); an existing environment `crest` is left unchanged, and `CREST_ENV` selects another name;
2. configures and builds the C++ library and applications with the CMake preset `conda` into `build/conda/`;
3. runs the C++ tests (`ctest`);
4. installs the Python package in editable mode from `python/` (the package reads the presets in `configs/`, the datasets in `data/`, and the reference results in `references/` of its repository, so it cannot be installed elsewhere);
5. runs the Python tests and `crest doctor`.

With a fresh Miniforge, the script takes about 6 minutes on an Apple M4 Pro and about 14 minutes on a two-core Linux machine, most of it in the tests.

Then activate the environment:

<!-- docs-test: ci -->
```bash
conda activate crest
crest doctor
```

The same steps by hand, for example to rebuild after a change:

<!-- docs-test: ci -->
```bash
conda create -y -n crest --file env/explicit-linux-64.txt
conda activate crest
cmake --preset conda
cmake --build --preset conda
ctest --preset conda
python -m pip install --no-build-isolation --no-deps -e python
python -m pytest -q python/tests
```

On macOS the lock file is `env/explicit-osx-arm64.txt`.
The lock files fix every package to the build used for the reference results of the default setup; `environment.yml` lists the direct dependencies and serves only to regenerate the locks.

## `crest doctor`

`crest doctor` checks the Python packages, the C++ applications and the build they come from (`crest_info`: setup, GTSAM version, linear solvers), every dataset against its manifest, and the optional tools.
Each problem comes with a hint; the exit status is 1 if a required check fails.

<!-- docs-test: run -->
```bash
crest doctor --versions
```

The C++ applications are taken from `--bin-dir`, else `$CREST_BIN_DIR`, else `build/conda/bin`.

## Blender (optional)

Renders need Blender 4.2 LTS; the scripts are verified with Blender 4.2.5 LTS on macOS (Apple Silicon).
Blender 4.2 LTS reached the end of its support in July 2026; other versions, 5.x in particular (Blender 5.0 changed the Python API), are untested, and the Blender script prints a warning for any version other than 4.2.
Downloads of 4.2 releases: [download.blender.org/release/Blender4.2](https://download.blender.org/release/Blender4.2/).

`crest render` looks for Blender in this order: `--blender PATH`, `$CREST_BLENDER`, `blender` on the `PATH`, `/Applications/Blender*.app` and `~/Applications/Blender*.app` on macOS.
Instead of the application, a Python 3.11 interpreter with the `bpy` module 4.2 (`pip install "bpy==4.2.*"` in its own environment; the `crest` environment has Python 3.13, which `bpy` 4.2 does not support) can be given with `--bpy-python PATH` or `$CREST_BPY_PYTHON`; the tests of `crest` also run with `bpy` 4.2.23 on Linux x86_64.

## MATLAB (optional)

`crest gt generate` needs MATLAB with `readmatrix`, `jsondecode`, `writetable`, and `-batch` (R2019a or later; tested with R2024b) and the Optimization Toolbox (`fsolve`); the Parallel Computing Toolbox is used when present.
GNU Octave is not supported.
`--matlab PATH` selects the executable; otherwise `matlab` is looked up on the `PATH`, then as `/Applications/MATLAB_R*.app/bin/matlab` (macOS; the latest release).

## Troubleshooting

| Symptom | Cause and remedy |
|---|---|
| `crest doctor` reports that the C++ applications are missing | Build them (`cmake --build --preset conda`) or point `--bin-dir` or `CREST_BIN_DIR` at the folder that holds `crest_estimate` |
| A C++ application stops with a missing shared library (`libgtsam`, `libmetis-gtsam`, `libtbb`) | The applications find their libraries through the run path of the environment they were built in. Run them with that environment present; after recreating the environment, rebuild (`cmake --build --preset conda`) |
| A crash such as "double free or corruption" in the estimators | Eigen objects compiled with different instruction sets or Eigen versions. Build `crest` only with the compiler flags of the environment: no `-march=native`, `-mfma`, or `-ffast-math`, and never a second Eigen on the include path |
| CMake stops with a GTSAM version error | The default setup needs GTSAM 4.3.0 (`GTSAM_VERSION_STRING` in `gtsam/config.h`); the published setup needs the GTSAM build of [Reproducing the paper](reproducing.md) |
| Blender not found | Install Blender 4.2 LTS and pass `--blender PATH`, or set `CREST_BLENDER` |
| MATLAB not found | Pass `--matlab PATH`; MATLAB is needed only for new simulated datasets |
| Results on another machine differ in the last digits from the reference values | Expected: the reference results are bit-identical only on machines of the same type (operating system, architecture, CPU model). Elsewhere `crest paper reproduce` compares the printed metrics ([Reproducing the paper](reproducing.md)) |
