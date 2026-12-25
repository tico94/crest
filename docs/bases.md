# Strain bases

The proposed method represents the strain field as $\xi(s) = \Phi_\xi(s)\,q + \xi^*$ [[Ticozzi2026]](citing.md#ticozzi2026), Eq. (4), where $\Phi_\xi(s)$ collects one scalar basis per strain component.
Six bases are implemented (`SoftRobotModel`); the linear finite-element (FEM) bases are the default, as method M2 of the paper.

## Available bases

The backbone may be split into `divisions` equal divisions, each with its own coefficients and uniform nodes; the last node of a division is the first node of the next.
Within a division, $\bar s = s_\text{local}/L_\text{div} \in [0, 1]$ is the normalized arclength.

| `basis` | Basis functions | Coefficients per component | Component fixed to $\xi^*$ when |
|---|---|---|---|
| `monomial` | $\bar s^k$, $k = 0, \dots, d$ | $d + 1$ | DOFs = 0 |
| `legendre` | $P_k(2\bar s - 1)$, $k = 0, \dots, d$ (three-term recurrence) | $d + 1$ | DOFs = 0 |
| `bspline` | Cubic B-splines on a clamped uniform knot vector over the division | number of control points $n \ge 4$ | DOFs = 0 |
| `fem_linear` | 2-node Lagrange elements; the coefficients are nodal strain values (offsets from $\xi^*$) | $n_e + 1$ for $n_e$ elements | DOFs = 0 |
| `fem_quadratic` | 3-node Lagrange elements on $\{0, \tfrac12, 1\}$ | $2 n_e + 1$ | DOFs = 0 |
| `fem_cubic` | 4-node Lagrange elements on $\{0, \tfrac13, \tfrac23, 1\}$ | $3 n_e + 1$ | DOFs = 0 |

Coefficient layout: divisions in order; within a division, one contiguous block per component in the order $[k_x, k_y, k_z, p_x, p_y, p_z]$.
The FEM elements and the B-spline knots are uniform within a division.

## Degrees of freedom in method files

Method files give the number of coefficients per component (`dofs_per_component`, six integers); 0 fixes the component to its reference value.
`crest` converts them to the integers that `SoftRobotModel` uses (a polynomial degree, a number of control points, or a number of elements) and rejects other values with the list of valid ones:

| Basis | Integer from DOFs $d$ | Valid $d$ |
|---|---|---|
| `monomial`, `legendre` | degree $d - 1$ | any $d \ge 0$ |
| `bspline` | control points $d$ | 0 or at least 4 |
| `fem_linear` | elements $d - 1$ | 0 or at least 2 |
| `fem_quadratic` | elements $(d - 1)/2$ | 0, or odd and at least 3 |
| `fem_cubic` | elements $(d - 1)/3$ | 0, or 4, 7, 10, ... |

`basis_parameters` (the six integers themselves) may be given instead; the two keys are mutually exclusive.
With several divisions, every division uses the same integers, and $n - 1$ must be divisible by `divisions`.

## Choosing a basis

[Ticozzi2026, Sec. IV-D] discusses the choice on the simulated robot; in summary:

- **Effective dimension.** The Magnus factors act as kinematic constraints, so the number of unknowns is $S$, whatever the number of nodes. With fewer independent measurement components than $S$, the strain prior selects the unobserved directions; with more, the estimate is a least-squares compromise in which the least-weighted factors, the strain readings, absorb the approximation error.
- **Meaning of the prior.** $\Sigma_q$ is diagonal in the coefficient space, so its effect depends on the basis. For linear FEM bases the coefficients are nodal strain values, the prior approximates a discretized $L^2$ norm of the strain, and the unobserved part of the backbone is completed by the smallest strain consistent with the measurements; this explains the accuracy of M2 with poses or positions only.
- **Locality.** Global bases (monomials) spread the effect of a local reading over the whole backbone; locally supported bases (B-splines, FEM) confine it.
- **Capacity.** The basis must represent the spatial content of the expected strain; for the helical tendon of robot C1, cubic B-splines with 8 to 10 control points suffice.
- **Which components to estimate.** A component should be estimated only when its magnitude exceeds the noise of the measurements that inform it; M3 fixes the linear strains and is the most accurate method with the strain readings of S2. Pose measurements, however, may require an extension DOF to absorb length mismatches [Ticozzi2026, Sec. IV-E].

The timing of the proposed method is driven by the number of LM iterations, which depends on the basis and the scenario ([Reproducing the paper](reproducing.md)).

## Adding a basis

A new basis extends the estimation core; the steps and the tests it needs are in [Extending](extending.md#a-new-strain-basis).
