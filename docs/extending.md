# Extending

This page describes how to add a robot configuration, a strain basis, or a measurement type, and how to use your own data.
Every extension comes with tests; `ctest` and `pytest` must pass before and after it.

## A new robot configuration

A new single-segment tendon-driven robot is a robot file (`crest/robot/v1`): backbone, disks, tendons with their routing, and the ranges of the random load cases.
The steps (write the file, check the routing plot, generate the ground truth with MATLAB, inspect the certificate, package the dataset, run a scenario) are in [Robot configurations](robots.md#defining-a-new-robot).
The example robot `configs/robots/examples/T4_hollow_half_turn.yaml` (hollow backbone, four tendons, half-turn helix, 12 disks) goes through all of them in `tools/gt_tool.py pipeline`, which needs MATLAB.

## A new strain basis

A strain basis is part of the estimation core: the strain model, the estimator's prior, and the Jacobians of the Magnus factors all depend on it.
Adding one therefore changes the estimation core ([Methods](methods.md#estimation-core)); `crest paper reproduce` then shows that the existing bases still give their reference results.

The steps below add, for example, a Chebyshev basis, $T_k(2\bar s - 1)$ with $T_{k+1}(x) = 2x\,T_k(x) - T_{k-1}(x)$ (about 40 lines in 8 files).

1. **Enumerator.** Add the basis to `BasisType` in `cpp/include/crest/core/SoftRobotModel.h`, with a one-line Doxygen comment.
2. **Coefficient count.** In the `SoftRobotModel` constructor (`cpp/src/core/SoftRobotModel.cpp`), count the coefficients of each component from its integer in `DivisionParams::poly_degrees`, and decide which integers fix the component to $\xi^*$. A polynomial basis indexed by its degree can share the polynomial branch (degree $d$ gives $d + 1$ coefficients, $d < 0$ fixes the component).
3. **Evaluation.** Implement the basis in both `computeStrain` and `computeStrainAndBasis` (same file). The two must agree to the last bit: the Magnus factors use the second, the samplers the first. The polynomial branch, for example, needs an `else if (basis_type_ == BasisType::Chebyshev)` with the recurrence in both functions; without it, the new enumerator would silently fall into the Legendre recurrence.
4. **Estimator prior.** The `dimDOF` lambda of `runMagnusEstimator` (`cpp/src/estimators/MagnusBatchEstimator.cpp`) repeats the coefficient count to assign the prior sigmas; it must give the same count as step 2 for every integer.
5. **Name.** Map the configuration name to the enumerator in `basisFromName` of `cpp/src/run/EstimationRun.cpp` (used by `crest_estimate`).
6. **Python.** Add the name to `BASES` and to the `basis` literal of `ProposedConfig` in `python/crest/estimate.py`, and the conversion from DOFs to the integer of step 2 to `dofs_to_parameters`. Optionally add a description and default DOFs to `python/crest/wizard.py`.
7. **Tests.**
   - Add one or more cases to `basisCases()` in `cpp/tests/test_core.cpp`. Every test that loops over these cases then covers the new basis: coefficient counts, agreement between the model and the estimator's count, `MagnusFactor` and `MagnusStrainFactor` Jacobians (`EXPECT_CORRECT_FACTOR_JACOBIANS`), the finite-difference check of $\partial\Omega/\partial q$, the zero-strain Magnus vector $[0, 0, 0, 0, 0, h]$, and the agreement of `computeStrain` with `computeStrainAndBasis`. Exclude the basis from `PartitionOfUnity` unless its functions sum to one.
   - Add a test of the basis values against an independent formula (for Chebyshev, $T_k(x) = \cos(k \arccos x)$). The tests of the previous item check consistency, so a basis defined wrongly in the same way in both functions passes them; changing the recurrence of `computeStrainAndBasis` alone made 38 checks of `test_core` fail.
   - Add the DOF conversion to `test_dofs_conversion_rules` in `python/tests/test_estimate.py`.
   - Run a scenario end to end with a method file that uses the basis (below).

```yaml
schema: crest/method/v1
name: C_chebyshev
label: Chebyshev
method: proposed
estimation_nodes: 11
proposed:
  basis: chebyshev
  dofs_per_component: [5, 5, 4, 1, 2, 2]   # the span of M1 and R_legendre
  divisions: 1
  strain_prior_sigma: [3000, 3000, 3000, 30, 30, 30]
  magnus_sigma: 1.0e-6
```

With this file, S1 on robot C1 gave a mean position error of 1.48 mm for the Chebyshev basis, against 1.39 mm for `R_legendre` and 2.15 mm for M1 on the same measurements: the three bases span the same polynomials, and the results differ because the diagonal strain prior acts on the coefficients, whose meaning depends on the basis ([Strain bases](bases.md#choosing-a-basis)).

## A new measurement type

A measurement type touches the measurement set, the synthesis, the association of measurements with nodes, and the factor graph of each estimator that should use it:

1. **Factor.** A GTSAM factor class with analytic Jacobians in `cpp/include/crest/core/factors/`, and a Jacobian test with `EXPECT_CORRECT_FACTOR_JACOBIANS` at several linearization points (see the tests of `PoseTranslationFactor`).
2. **Measurement container.** A struct in `cpp/include/crest/io/BatchTypes.h` and a vector of it in `MeasurementSet`.
3. **Graph construction.** The loop that adds the factor in `runMagnusEstimator` and, if the baseline should use it, in `runLilgeEstimator` (both in the estimation core), with the node or arclength at which it acts.
4. **Measurement set.** The type name, the sizes of `value` and `sigma`, and the reader and writer in `cpp/src/io/MeasurementSetIO.cpp` and `python/crest/io/measurements.py`, with round-trip tests; the format in [Data formats](data_formats.md#measurement-sets-crestmeasurementsv1-json).
5. **Synthesis.** The perturbation in `cpp/src/synth/Synthesis.cpp` (paper and portable modes) and the sensor type in the scenario schema (`python/crest/synthesis.py`).
6. **Association.** The rule in `cpp/src/synth/Association.cpp`, so that the validator warns when a reading is moved to a node.
7. **Pipeline.** The conversion from the measurement set to `MeasurementSet` in `cpp/src/run/EstimationRun.cpp`.
8. **Documentation.** [Measurements](measurements.md), [Concepts and conventions](concepts.md#how-measurements-are-attached-to-nodes), and this page.

## Your own data

### Measurement sets

Any measurement set of schema `crest/measurements/v1` ([Data formats](data_formats.md#measurement-sets-crestmeasurementsv1-json)) can be estimated: name it in the run file (`measurements: my_set.json`), and `crest run` skips the synthesis and estimates it with every method of the run.
The set must belong to the run's dataset (run ids, lengths, and the dataset hash, when recorded, are checked), because the errors are evaluated against that dataset's ground truth.

### Experimental datasets

Triangulated disk centers, with or without measured tip directions, become a dataset through a CSV file with one row per disk:

```text
run_id,s_m,x_m,y_m,z_m,tip_x,tip_y,tip_z
1,0.0,0.0,0.0,0.0,0.83095,-0.04215,0.55474
1,0.027,0.00145,-0.00014,0.02779,0.83095,-0.04215,0.55474
...
2,0.0,0.0,0.0,0.0,,,
```

The rows above are the first disks of runs 1 and 2 of the shipped experimental dataset, rounded to five decimals (run 2 has no measured tip direction).
Columns: run id, disk arclength (m), disk center in the base frame (m), and optionally the measured tip direction (base frame, proximal to distal), repeated on every row of a run or left empty.
Rows of a run are consecutive and ordered by arclength; every run has the same disk arclengths.

<!-- docs-test: run setup=experimental_csv -->
```python
from crest import datasets

runs = datasets.read_experimental_csv("my_disks.csv")
ds = datasets.package_experimental(runs, "my_tdcr", "my_tdcr", "My robot, 3 runs",
                                   sources=["my_disks.csv"])
print(ds.path, datasets.verify(ds))
```

`package_experimental` writes `runs.bin`, `groups.yaml`, `manifest.yaml`, and `README.md` into the folder and verifies it.
A run file then names the folder (`data: {mode: experimental, dataset: my_tdcr}`, relative to the run file), with an experimental scenario such as E1 or E2, whose `active_disks` must exist in the data.

<!-- docs-test: run setup=experimental_csv_packaged -->
```bash
crest run my_run.yaml
```

### Simulated datasets

Simulated datasets are produced by the MATLAB generator (`crest gt generate`, [Robot configurations](robots.md)), which certifies every equilibrium and records the load cases; the manifest of a simulated dataset requires these files.
