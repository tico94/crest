# Methods

`crest` implements two estimators of the backbone pose and strain from discrete, noisy measurements: the proposed method of the reference publication [[Ticozzi2026]](citing.md#ticozzi2026), a factor graph with Magnus-expansion priors on the coefficients of a Geometric Variable Strain (GVS) parameterization [[Renda2020]](citing.md#renda2020), [[Mathew2025]](citing.md#mathew2025), and the baseline, Gaussian-process (GP) regression on SE(3) [[Lilge2022]](citing.md#lilge2022).
Both are implemented as GTSAM factor graphs [[GTSAM]](citing.md#gtsam), [[Dellaert2017]](citing.md#dellaert2017) and solved by Levenberg-Marquardt (LM).
Notation and conventions: [Concepts and conventions](concepts.md).

## Proposed method

### Model

The strain field is projected onto a finite set of bases [Ticozzi2026, Eq. (4)],

$$
\xi(s; q) = \Phi_\xi(s)\,q + \xi^*, \qquad q \in \mathbb{R}^S,
$$

and the pose follows from the Magnus expansion $\Omega(s)$ of the strain field, $g(s) = \exp(\Omega(s))$ [Ticozzi2026, Eqs. (2), (3)], [[Magnus1954]](citing.md#magnus1954).
Between consecutive nodes,

$$
g_{i+1} = g_i \exp\!\big(\Omega_i^{i+1}(q)\big)
$$

[Ticozzi2026, Eq. (7)], with the fourth-order approximation of [Mathew2025] on the two Gauss-Legendre points of $[s_i, s_{i+1}]$ [Ticozzi2026, Eq. (8)]:

$$
\Omega_i^{i+1}(q) \approx \frac{h}{2}(\xi_a + \xi_b) + \frac{\sqrt{3}\,h^2}{12}\,\mathrm{ad}_{\xi_a}\xi_b,
\qquad \xi_{a,b} = \xi\Big(s_i + \big(\tfrac12 \mp \tfrac{\sqrt 3}{6}\big)h;\, q\Big).
$$

`SoftRobotModel::computeSegmentMagnus` evaluates this expression and its Jacobian $\partial\Omega/\partial q$ [[Mathew2026]](citing.md#mathew2026).

### Factor graph

Variables: the node poses $g_0, \dots, g_N$ (`X(i)`, `gtsam::Pose3`) and the strain coefficients $q$ (`Q(0)`, a vector of dimension $S$).
The MAP estimate [Ticozzi2026, Eqs. (5), (6)] factors into [Ticozzi2026, Eq. (17)]

$$
p(g_0, \dots, g_N, q \mid z) \propto \phi^p(g_0)\, \phi^p(q) \prod_{i=0}^{N-1} \phi^M_i(g_i, g_{i+1}, q) \prod_{j \in S_\xi} \phi^\xi_j(q) \prod_{j \in S_g} \phi^g_j(g_j) \prod_{j \in S_r} \phi^r_j(g_j),
$$

and becomes the nonlinear least-squares problem of [Ticozzi2026, Eq. (18)].

| Factor | Residual | Covariance in `crest` | Class |
|---|---|---|---|
| Magnus factor | $e^M_i = \log\big(\exp(-\Omega_i^{i+1}(q))\, g_i^{-1} g_{i+1}\big)$ [Ticozzi2026, Eqs. (9), (10)] | $\Sigma_M = 10^{-12} I_6$ (`magnus_sigma` $10^{-6}$) | `MagnusFactor` |
| Strain measurement | $e^\xi_i = \Phi_\xi(s_i)\,q + \xi^* - \tilde\xi_i$ [Ticozzi2026, Eqs. (11), (12)], at the exact arclength | $\mathrm{diag}(10\sigma_k^2 I_3, 10\sigma_p^2 I_3)$ | `MagnusStrainFactor` |
| Pose measurement | Local-coordinates error of the measured pose, on its node | $\mathrm{diag}(10\sigma_\omega^2 I_3, 10\sigma_r^2 I_3)$ | `gtsam::PriorFactor<Pose3>` |
| Position measurement | $t(g_i) - \tilde p$, on the nearest node; Jacobian $[0 \mid R]$ | $10\sigma_r^2 I_3$ | `PoseTranslationFactor` |
| Root prior | $e^p(g_0) = \log(g_0)$ [Ticozzi2026, Eqs. (13), (15)] | Hard constraint (`noiseModel::Constrained`) | `gtsam::PriorFactor<Pose3>` |
| Strain prior | $e^p(q) = q$ [Ticozzi2026, Eqs. (14), (16)] | Diagonal $\Sigma_q$; every coefficient takes the `strain_prior_sigma` of its strain component: $3000^2$ angular, $30^2$ linear | `gtsam::PriorFactor<Vector>` |

The measurement covariances are the sampling variances inflated by 10, as in [Lilge2022, Sec. 3.2.3] and [Ticozzi2026, Sec. IV-B]; the noise statistics are in [Measurements](measurements.md).
The Jacobians are analytic: Lie-group perturbation results for the poses [[Sola2018]](citing.md#sola2018) and $\partial\Omega/\partial q$ for the coefficients [Mathew2026].

### Solver

The initial guess is the straight rod, $q = 0$ and $g_{i+1} = g_i \exp(\hat\xi^* h_i)$.
LM runs in two passes [Ticozzi2026, Sec. IV-B]:

1. coarse pass: Magnus sigmas multiplied by $10^4$ (covariance inflated by $10^8$), relative error tolerance $10^{-4}$;
2. fine pass: nominal Magnus sigmas, relative error tolerance $10^{-9}$, warm-started from the coarse pass.

All other LM parameters are GTSAM's defaults (initial damping $10^{-5}$, damping factor 10, upper bound $10^5$, at most 100 iterations, absolute error tolerance $10^{-5}$); the reported iteration count is the sum of both passes.
The linear solver is `MULTIFRONTAL_QR` in both passes in the default setup and GTSAM's default Cholesky factorization in the published setup ([Reproducing the paper](reproducing.md)).
The schedule and the tolerances are fixed and recorded in `run.resolved.json`; they are not configuration options.

The estimate is a continuous backbone: `MagnusTrajectorySampler` composes the pose of the node below $s$ with the Magnus approximation over $[s_i, s]$, and evaluates the strain field directly.
`states.json` stores $q$ with the basis description, the compact strain coordinates that the paper identifies as amenable to model-based control [Ticozzi2026, Sec. I-B].

## Baseline

The baseline is the method of [Lilge2022], reimplemented in GTSAM with the variables and factors of the paper [Ticozzi2026, Sec. IV-C].

### Prior

The state at the nodes is the pose $T_k$ and the strain $\varepsilon_k$.
The prior replaces the physics of the Cosserat rod by white noise on the strain rate, defined on local pose variables between nodes [Lilge2022, Eqs. (16) to (19)], with the covariance accumulated over an interval $\Delta s$ [Lilge2022, Eq. (22)],

$$
Q(\Delta s) = \begin{bmatrix} \tfrac13 \Delta s^3 Q_c & \tfrac12 \Delta s^2 Q_c \\ \tfrac12 \Delta s^2 Q_c & \Delta s\, Q_c \end{bmatrix},
$$

and the prior error between consecutive nodes [Lilge2022, Eqs. (23), (24), (28)].
`LilgePriorFactor` implements that error in GTSAM's right-perturbation convention, with $\xi = \mathrm{Log}(T_i^{-1} T_j)$:

$$
e_\text{pose} = \xi - h\,\varepsilon_i, \qquad e_\text{strain} = J_R^{-1}(\xi)\,\varepsilon_j - \varepsilon_i,
$$

where $J_R$ is the right Jacobian of SE(3) [[Barfoot2024]](citing.md#barfoot2024).
Its Jacobians are exact for the strains and use the first-order approximation of [Lilge2022, Eq. (49)] for the poses.

### Factor graph and solver

Variables: `X(i)` (`Pose3`) and `E(i)` (`Vector6`) at the uniform nodes $s_i = i\,L/(n-1)$.
Factors: the root pose constrained to the identity; pose measurements on their node; strain measurements as priors on $E(\mathrm{round}(s/\Delta s))$; positions as `PoseTranslationFactor` on $X(\mathrm{round}(s/\Delta s))$; `LilgePriorFactor` between consecutive nodes with covariance $Q(\Delta s)$.
There is no prior on the tip strain, as in the simulations and experiments of [Lilge2022, Sec. 3.2.3].
Initial values: the straight rod and $\varepsilon_i = \xi^*$.
One LM pass with relative error tolerance $10^{-9}$ and GTSAM's default linear solver (Cholesky) in both setups.
Dense queries use the GP interpolation of the white-noise-on-strain-rate prior between the two neighboring nodes [Lilge2022, Sec. 2.2.8], [[Barfoot2014]](citing.md#barfoot2014), [[Anderson2015]](citing.md#anderson2015).

$Q_c = \mathrm{diag}(1000, 1000, 1000, 1, 1, 1)$ in the angular-first ordering, the value of the code that produced the published results.
[Lilge2022, Sec. 3.2.3] reports $Q_c = \mathrm{diag}(1, 1, 1, 100, 100, 100)$ in its [translational; rotational] ordering, that is 100 instead of 1000 for the angular entries.

## Method presets

| Preset | Label | Method | Basis, DOFs per component $[k_x, k_y, k_z, p_x, p_y, p_z]$ | $S$ |
|---|---|---|---|---|
| `M2_fem_linear` | M2 (linear FEM) | proposed, the default | `fem_linear`, (6, 6, 6, 6, 6, 6) | 36 |
| `M1_monomial` | M1 (monomial) | proposed | `monomial`, (5, 5, 4, 1, 2, 2) | 19 |
| `M3_bspline` | M3 (B-spline) | proposed | `bspline`, (8, 10, 5, 0, 0, 0) | 23 |
| `R_legendre` | Legendre | proposed | `legendre`, (5, 5, 4, 1, 2, 2) | 19 |
| `R_fem_quadratic` | Quadratic FEM | proposed | `fem_quadratic`, (9, 9, 3, 0, 3, 3) | 27 |
| `R_fem_cubic` | Cubic FEM | proposed | `fem_cubic`, (10, 10, 4, 0, 4, 4) | 32 |
| `B_baseline` | B (baseline) | baseline | node strains, 11 nodes (66 strain variables) | |

M1, M2, M3, and B are the four methods of [Ticozzi2026, Table I].
The `R_` presets use the other bases at comparable sizes; they are not methods of the paper and serve as further references.
All proposed presets use 11 nodes, one division, strain-prior sigmas (3000, 3000, 3000, 30, 30, 30), and Magnus sigma $10^{-6}$.
The method files are in `configs/methods/`; their keys are listed in [Configuration reference](configuration.md#method-files).

Method sets name several presets at once:

| Set | Methods |
|---|---|
| `proposed` | `M2_fem_linear` |
| `baseline` | `B_baseline` |
| `proposed-vs-baseline` | `M2_fem_linear`, `B_baseline` |
| `paper` | `M1_monomial`, `M2_fem_linear`, `M3_bspline`, `B_baseline` |
| `all-bases` | the six proposed presets |
| `all` | the six proposed presets and `B_baseline` |

<!-- docs-test: run -->
```bash
crest methods list
crest methods info M2_fem_linear
```

All methods of a run estimate the same measurement set, so the differences between their results come from the methods alone.

## Estimation core

`MathUtils`, `SoftRobotModel`, the four factor classes, and both estimators with their samplers (`cpp/include/crest/core/`, `cpp/include/crest/estimators/`, and the corresponding sources) are the code that produced the results of [Ticozzi2026], algorithmically unchanged.
The one difference is the linear solver of the proposed method, QR instead of Cholesky in both LM passes, which the published-setup build reverts ([Reproducing the paper](reproducing.md#where-the-differences-come-from)).
Adding a strain basis or a measurement type extends this core ([Extending](extending.md)).
