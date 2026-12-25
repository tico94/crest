# C3_two_helices: simulated ground truth

Single-segment TDCR with the C1 backbone and disks, one helical tendon of one turn, one of two turns, and one straight tendon.
Generated with the MATLAB generator of crest (`matlab/gt/`).

## Files

| File | Format | Content |
|---|---|---|
| `gt.bin` | (a) simulated GT batch | 25 runs, 361 samples each: arclength, position, rotation, strain |
| `loads.csv` | (h) load cases | Tendon tensions, tip force (base frame), and `source` of each case |
| `certificate.csv` | (g) GT certificate | Certification of each equilibrium (`crest_solve_certified.m`) |
| `robot.yaml` | `crest/robot/v1` | Robot file used for the generation |
| `generation.json` | `crest/gt-generation/v1` | MATLAB version, options, timing, replacements |
| `routing.png` | image | Undeformed routing (radial positions scaled by 2, visual only) |
| `manifest.yaml` | `crest/dataset/v1` | Sizes, SHA-256, content, provenance |

Byte layouts: `docs/data_formats.md`. Units are SI; strains are stored as $[u; v]$; rotations are column-major; the base frame is the world frame and the backbone tangent is the local $+z$ axis.

## Robot

Length $L = 0.4$ m; 15 disks at $s_k = kL/15$, $k = 1, \dots, 15$; backbone circular, outer radius 1 mm, inner radius 0 mm; $E = 54$ GPa, $\nu = 0.3$, $G = E/(2(1+\nu))$, $K_{bt} = \mathrm{diag}(EI, EI, 2GI)$, $K_{se} = \mathrm{diag}(GA, GA, EA)$.
Hole angle at disk $k$: $\theta_0 + \text{turns} \cdot (k/15) \cdot 2\pi$; base holes at $\theta_0$.

| Tendon | Radius (mm) | $\theta_0$ | Turns |
|---|---|---|---|
| 1 | 10 | `0` | 1 |
| 2 | 10 | `2*pi/3` | 2 |
| 3 | 10 | `4*pi/3` | 0 |

![Routing](routing.png)

Coincidences of the routing (the solver treats tendons as independent force lines; a physical robot would need the tendons concerned in one hole): tendons 1, 2, 3 share a hole at disk 10 (s = 0.2667 m); tendons 2, 3 cross between disks 2 and 3 (s = 0.06667 m).

## Generation

- Solver: `crest_tdcr_solve_1seg.m` (subsegment Cosserat-rod model, VCref of Rao et al. [2] extended to per-disk hole positions), `fsolve` (function tolerance 1e-4, at most 3500 evaluations) on the disk equilibria, `ode45` (absolute tolerance 1e-6, relative tolerance 1e-3) on 25 points per subsegment; MATLAB 24.2.0.2773142 (R2024b) Update 2.
- Load cases: the first 25 of the 60 load cases of `data/sim/C1_helical/loads.csv` (source label `C1_case`); tendon tensions uniform in [0, 20] N per tendon, tip force components uniform in [-1.5, 1.5] N, no tip moment.
- Certification: `crest_solve_certified.m` with `prefer = 'direct'`; 1 load case(s) failed certification and were replaced by fresh draws from the ranges above (MATLAB `rng(3, 'twister')`, at most 5 draws per case): run 21 after 1 draw(s) (original failure: direct solve finds a different equilibrium). `loads.csv` marks them with `source = replacement`.
- Certificate: 25 of 25 runs certified, maximum absolute residual 3.63e-07; 21 direct-solve and 4 continuation equilibria; bistable runs: none.
- Sources of the cases: C1_case 24, replacement 1.

## Arclength grid

Each run has 361 samples on $[0, L]$; the stored arclengths differ from the uniform grid by at most 1.1e-16 m and between runs by at most 6.9e-18 m; the last sample is $s = 0.39999999999999997$ m.

## References

[1] L. Ticozzi, S. Dash, Y. Liu, P. A. Vela, and P. Tsiotras, "Factor graph-based continuum robot state estimation with Magnus expansion priors," arXiv:2604.15619, 2026.

[2] P. Rao, Q. Peyron, S. Lilge, and J. Burgner-Kahrs, "How to model tendon-driven continuum robots and benchmark modelling performance," *Front. Robot. AI*, vol. 7, 2021, doi: 10.3389/frobt.2020.630245.
