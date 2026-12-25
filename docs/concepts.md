# Concepts and conventions

This page fixes the notation used by the code, the configuration files, and the outputs.
Equation numbers refer to the reference publication [[Ticozzi2026]](citing.md#ticozzi2026) and to the baseline paper [[Lilge2022]](citing.md#lilge2022).

## Backbone, frames, and strain

The configuration of the robot is the backbone curve $g(s) \in SE(3)$, $s \in [0, L]$, with $g(0) = I_4$ and the kinematics

$$
g'(s) = g(s)\,\hat\xi(s)
$$

[Ticozzi2026, Eq. (1)], that is, the strain $\xi(s) \in \mathfrak{se}(3)$ acts by right multiplication, in the cross-sectional frame.
The base frame is the world frame: the ground-truth solver starts from $R(0) = I$, $p(0) = 0$.

| Quantity | Convention |
|---|---|
| Strain ordering | $\xi = [k; p]$, angular components first: $k = [k_x, k_y, k_z]$ (bending about $x$, bending about $y$, torsion), $p = [p_x, p_y, p_z]$ (shear along $x$, shear along $y$, extension). The same ordering as GTSAM's `Pose3` tangent space $[\omega; v]$ |
| Reference strain | $\xi^* = [0, 0, 0, 0, 0, 1]$: straight, unstretched rod with the backbone tangent along the local $+z$ axis [Ticozzi2026, Eq. (4)] |
| Strain field of the proposed method | $\xi(s) = \Phi_\xi(s)\,q + \xi^*$ [Ticozzi2026, Eq. (4)]: the coefficients $q$ are offsets from $\xi^*$ ([Strain bases](bases.md)) |
| Pose noise | Right perturbation $\tilde T = T\,\mathrm{Exp}(n)$, $n = [n_\omega; n_v]$ (`gtsam::Pose3::expmap`) |
| Units | SI: m, rad, N, Pa; angular strain in 1/m, linear strain dimensionless. Output files store errors in m and rad and times in ms; tables and figures print mm, percent of $L$, and degrees |
| Rotations in binary files | 9 doubles in column-major order ([Data formats](data_formats.md)) |
| Rotations in JSON files | Row-major $3 \times 3$ (measurement sets, `states.json`) |
| Gravity | Not modeled: the ground-truth solver has no distributed loads |

## Data modes

| Mode | Ground truth | Measurements | Errors evaluated |
|---|---|---|---|
| Simulated | Exact: the static equilibrium of the Cosserat-rod solver at every sample (361 samples per run for the shipped robots) | Ground-truth samples at the sensor arclengths, corrupted by Gaussian noise ([Measurements](measurements.md)) | Position and orientation at every ground-truth sample |
| Experimental | Reconstructed: the triangulated centers of the 11 disks, and for 12 of the 20 runs the measured tip direction | A subset of the disk centers, without added noise | Position at the 11 disks; tip direction where it was measured |

Experimental data carry no orientation and no strain ground truth; the tip direction constrains only the tilt of the tip frame, not its rotation about the tip axis [Ticozzi2026, Sec. V-A].

## Estimation nodes

Both methods estimate the poses at $n$ uniform nodes $s_i = i\,\Delta s$, $\Delta s = L/(n-1)$, $i = 0, \dots, n-1$ (the paper writes $N = n - 1$ intervals and $h = \Delta s$); the default is $n = 11$.
The proposed method also estimates the strain coefficients $q$; the baseline estimates a strain $\varepsilon_i$ at every node.
Between the nodes, each method has its own interpolation: the Magnus expansion of the estimated strain field for the proposed method [Ticozzi2026, Eq. (7)], Gaussian-process interpolation for the baseline [Lilge2022, Sec. 2.2.8].

Queries along the estimate (dense output, errors at the ground-truth samples) must be made at non-decreasing arclengths: both samplers advance through the segments and do not go back.

## How measurements are attached to nodes

Measurements keep the arclength at which they were taken.
Each estimator then attaches them to its variables as in the published results:

| Measurement | Proposed method | Baseline |
|---|---|---|
| Pose | Node $\lfloor s/\Delta s + 0.5 \rfloor$ | Same |
| Position | Nearest node; a reading exactly between two nodes goes to the lower one | Node `std::round(s / ds)`: a reading exactly between two nodes goes to the upper one; a reading outside the grid is dropped |
| Strain | At the exact arclength, through $\Phi_\xi(s)\,q + \xi^*$ [Ticozzi2026, Eq. (11)] | Node `std::round(s / ds)`, as a prior on that node's strain |

`crest` prints a warning for every position or pose (both methods), and every strain reading (baseline only), that lies farther than $10^{-9}$ m from the node it is attached to, naming the arclength, the node, and the offset.
Scenarios should therefore place positions and poses on nodes; every shipped scenario does, except for the two strain readings of S2 described below.

**Strain readings of scenario S2 in the baseline.** S2 measures the strain at $L/4$, $L/2$, and $3L/4$.
With 11 nodes and $L = 0.4$ m, the readings at $s = 0.10$ m and $0.30$ m lie exactly between two nodes.
In the baseline the strain is a state variable defined only at the nodes, so each reading must be attached to one; the rounding attaches them to nodes 3 and 8 ($s = 0.12$ m and $0.32$ m), half a node spacing away from where they were taken.
The proposed method is not affected: its strain is the continuous field $\Phi_\xi(s)\,q + \xi^*$, which the strain factor evaluates at the exact arclength of the reading [Ticozzi2026, Eq. (11)].
The published S2 results of the baseline were obtained this way, and `crest` keeps the behavior so that they are reproduced; the S2 scenario file and the warning of `crest run` state it.

## Error metrics

The metrics are those of the tables of [Ticozzi2026]:

| Metric | Definition |
|---|---|
| Position error | $\lVert \hat p(s) - p(s) \rVert$ at every ground-truth sample (simulated) or at the disks (experimental) |
| Orientation error | $\lVert \mathrm{Log}(\hat R^\top R) \rVert$ at every ground-truth sample (simulated only) |
| Per-run values | Average and maximum over the samples of a run; tip position error, absolute and relative to $L$ |
| Tip-direction error | $\mathrm{atan2}(\lVert \hat t \times d \rVert, \hat t \cdot d)$ with $\hat t = \hat R(L)\,e_3$ and $d$ the measured tip direction, for experimental runs with a measured direction |
| Aggregates | Mean and population standard deviation of the per-run averages; maximum of the per-run maxima |
| Timing | Solve time (model construction and estimator for the proposed method, estimator for the baseline) plus query time (sampler construction and the queries), mean over the runs; LM iterations of both passes |

$L$ is the arclength of the run's last ground-truth sample (simulated) or of the last disk (experimental).
