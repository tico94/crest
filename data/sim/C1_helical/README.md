# C1_helical: simulated ground truth of the RA-L simulations

Single-segment tendon-driven continuum robot (TDCR) with one helical and two straight tendons, 60 static equilibria under random tendon tensions and tip forces.
This is the simulated dataset of the reference publication [1] (scenarios S1, S2, S3 and the noise sweep).

## Files

| File | Format | Content |
|---|---|---|
| `gt.bin` | (a) simulated GT batch | 60 runs (ids 1 to 60), 361 samples each: arclength, position, rotation, strain |
| `loads.csv` | (h) load cases | Tendon tensions `F1_N`, `F2_N`, `F3_N` and tip force `Ftex_*_N` (base frame) per run |
| `certificate.csv` | (g) GT certificate | Certification of each equilibrium |
| `robot.yaml` | `crest/robot/v1` | Robot parameters |
| `routing.png` | image | Undeformed routing (radial positions scaled by 2, visual only; `crest.robot.plot_routing`) |
| `manifest.yaml` | `crest/dataset/v1` | Sizes, SHA-256, content, provenance |

Byte layouts: `docs/data_formats.md`.
Units are SI (m, rad, N); strains are stored as $[u; v]$ (angular, then linear), which is the $[k; p]$ ordering of the estimators; rotations are column-major.
The base frame is the world frame, $g(0) = I_4$, and the backbone tangent is the local $+z$ axis.

## Robot

Length $L = 0.4$ m; 15 disks at $s_k = kL/15$, $k = 1, \dots, 15$ (the description in [1, Sec. IV] counts 14 disks); tendon routing radius 10 mm; tendon 1 helical with $\theta_1 = 2\pi k/15$ (one revolution), tendons 2 and 3 straight at $2\pi/3$ and $4\pi/3$; solid circular backbone of radius 1.0 mm, $E = 54$ GPa, $\nu = 0.3$, $G = E/(2(1+\nu))$, $K_{bt} = \mathrm{diag}(EI, EI, 2GI)$, $K_{se} = \mathrm{diag}(GA, GA, EA)$.
Gravity and distributed loads are not modeled by the solver.

![Routing](routing.png)

The helical tendon passes through the hole positions of the straight tendons at disk 5 (tendon 2, $\theta = 2\pi/3$) and disk 10 (tendon 3, $\theta = 4\pi/3$): a helix of whole turns on the routing radius of the straight tendons meets each of their angles, here exactly at disks.
The solver treats the tendons as independent force lines, so the shared holes do not affect the ground truth; a physical robot would need both tendons in one hole (compare C3).

## Generation

- Solver: subsegment Cosserat-rod model, a helical-routing extension of the VC reference model of Rao et al. [2] (`tdcr-modeling`, MIT License; `matlab/gt/crest_tdcr_solve_1seg.m`), with `fsolve` (function tolerance 1e-4, at most 3500 evaluations) on the disk equilibria and `ode45` (absolute tolerance 1e-6, relative tolerance 1e-3) on 25 points per subsegment.
- Load cases: sampled once (tendon tensions uniform in $[0, 20]$ N per tendon, tip force components uniform in $[-1.5, 1.5]$ N, no tip moment) without a fixed seed; the sampled values are preserved in `loads.csv` (observed ranges: tensions 0.068 to 19.94 N, tip force components -1.496 to 1.465 N).
- Dataset: every load case is solved with the certified solver (`matlab/gt/crest_solve_certified.m`, `prefer = 'direct'`), and `gt.bin` is written only if every run is certified; `crest gt generate` with `configs/robots/C1_helical.yaml` reproduces runs 1 to 25 bit for bit (MATLAB R2024b).
- Certificate: all 60 runs certified, maximum absolute residual 9.68e-7; the direct solve did not converge for runs 14, 49, 57, for which the continuation equilibrium is returned; runs 39 and 60 are flagged bistable.

## Arclength grid

Each run has 361 samples on $[0, L]$, 15 subsegments of 24 intervals, so every disk arclength $kL/15$ is a sample (indices $24k$).
The stored arclengths come from the `ode45` grids of the subsegments and differ from $kL/360$ by at most 1.2e-16 m, and between runs by at most 5.6e-17 m; the last sample is $s = 0.39999999999999997$ m, which the estimators use as the run's length (`gt.total_length`).

## References

[1] L. Ticozzi, S. Dash, Y. Liu, P. A. Vela, and P. Tsiotras, "Factor graph-based continuum robot state estimation with Magnus expansion priors," arXiv:2604.15619, 2026.

[2] P. Rao, Q. Peyron, S. Lilge, and J. Burgner-Kahrs, "How to model tendon-driven continuum robots and benchmark modelling performance," *Front. Robot. AI*, vol. 7, 2021, doi: 10.3389/frobt.2020.630245.
