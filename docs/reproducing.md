# Reproducing the paper

`crest paper reproduce` reruns every result of Tables II and III of [[Ticozzi2026]](citing.md#ticozzi2026) from the measurement sets of the publication, which `crest` ships.
`crest` implements the same method as the paper, with the same factors, noise models, priors, two-pass schedule, and tolerances.
The paper results were computed with a pre-release of GTSAM that no package manager provides, so `crest` offers two setups.

| | Default setup | Published setup |
|---|---|---|
| GTSAM | 4.3.0 from conda-forge | 4.3a0 (commit `d48b1fc`), built from source |
| Linear solver of the proposed method | QR | Cholesky |
| Platforms | macOS (Apple Silicon), Linux (x86_64) | macOS (Apple Silicon) only |
| Use | New work; installed by `scripts/install.sh` | Exact reproduction of the published numbers |

## Running

In the default setup:

<!-- docs-test: run -->
```bash
crest paper reproduce --subset exp --out results/paper_exp
crest paper reproduce --out results/paper_all --discard-outputs
```

In the published setup, after the default installation:

<!-- docs-test: mac-published -->
```bash
bash scripts/build_gtsam_published.sh
export CREST_PUBLISHED_GTSAM_DIR=$HOME/.local/crest-published/gtsam/lib/cmake/GTSAM
conda run -n crest-published cmake --preset published
conda run -n crest-published cmake --build --preset published
conda activate crest
CREST_BIN_DIR=build/published/bin crest paper reproduce
```

These commands take about 2.5 minutes on an Apple M4 Pro, apart from the downloads.
`scripts/build_gtsam_published.sh` rebuilds GTSAM at the recorded commit with the recorded compiler and CMake options (`references/published_gtsam.json`); the preset `published` builds `crest` against it with GTSAM's default Cholesky solver.

The command compares every entry with the reference results of its setup in `references/` and with the tables of the paper, and writes `paper_reproduce.md` and `paper_reproduce.json` into `--out`.
`--subset sim|exp|sensitivity` and `--entries PATTERN` select entries, `--plots` adds the figures per scenario ([Figures and tables](plotting.md)), and `--discard-outputs` removes the outputs of each entry after the comparison.

## What to expect

- **Published setup.** On an Apple M4 Pro, the machine of the publication, the results equal the published ones bit for bit; on other machines, the weakly constrained entries below can differ slightly.
- **Default setup.** The experimental results and most simulated results equal the published ones at the printed precision. Entries where the estimate is weakly constrained, such as the orientation from positions only or the highest noise levels, can change by up to about 10 cm, because there the result depends on the path that Levenberg-Marquardt (LM) takes.
- **Run times** depend on the machine and on the solver: QR costs more per iteration than Cholesky, so the timing statements of [Ticozzi2026] (Secs. IV-D and V-B) hold for the published setup only.


## Where the differences come from

The fine LM pass weighs the Magnus factors with $\Sigma_M = 10^{-12} I_6$ against angular strain-prior variances of $3000^2$, so the normal equations are badly scaled, and some directions, such as the torsion of the tip, are constrained only by the strain prior.
Two changes between GTSAM 4.3a0 and 4.3.0 act on these problems:

1. **Cholesky pivot test.** GTSAM 4.3.0 rejects a pivot $r_{ii}$ with $r_{ii}^2 < A_{ii}/4096^2$ (`choleskyPartial`, `gtsam/base/cholesky.cpp`), where GTSAM 4.3a0 accepted it. LM treats a rejected pivot as a failed step and increases its damping, so it converges along a different path and can stop at a different point. QR factors the whitened Jacobian without such a test; with QR, GTSAM 4.3.0 matches the published results in the well-constrained entries, and its results are stable across machines. The default setup therefore uses QR in both LM passes of the proposed estimator.
2. **Pose-prior Jacobian.** GTSAM 4.3.0 linearizes pose measurements with the exact Jacobian of their error instead of the identity. This matters only where pose measurements keep a residual at the optimum, as for the bases that cannot fit both poses of S1 exactly.

The baseline is not affected by the pivot test and keeps Cholesky in both setups.

Within one setup, the results are bit-identical between executions and between machines of the same operating system, architecture, and CPU model.
On other CPUs, the math library can differ in the last digit, which changes the default-setup estimates by less than $10^{-12}$ m but can move the Cholesky path of the published setup more; `crest paper reproduce` therefore compares estimate files only on machines of the reference type, and the printed metrics everywhere.

## Measurement sets

The simulated noise was drawn with `std::normal_distribution`, whose output differs between C++ standard libraries, so synthesizing the scenarios again on another toolchain gives other measurements ([Measurements](measurements.md#paper-mode)).
`data/paper/measurements/` holds the measurement sets of the publication (`index.json` lists them with their SHA-256), and `crest paper reproduce` always uses them, so every difference between the setups comes from the setup itself.
`data/paper/extra/` holds the sets of four entries beyond the publication: the parallel-routing runs 16 to 20 of the experimental dataset.
