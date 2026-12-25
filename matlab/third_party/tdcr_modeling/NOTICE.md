# tdcr-modeling: vendored files and derived code

Upstream: https://github.com/SvenLilge/tdcr-modeling, commit `379d34a68c47d95629eb59e8d8ad9965f66947c0` (2023-01-30), MIT License (`LICENSE` in this folder, "Copyright (c) 2023 Continuum Robotics Lab").
The code accompanies P. Rao, Q. Peyron, S. Lilge, and J. Burgner-Kahrs, "How to model tendon-driven continuum robots and benchmark modelling performance," *Front. Robot. AI*, vol. 7, 2021, doi: 10.3389/frobt.2020.630245; its source headers read "Copyright (C) 2021 Continuum Robotics Laboratory, University of Toronto Mississauga".

## Vendored without modification

| File | Upstream path | Git blob at `379d34a` |
|---|---|---|
| `LICENSE` | `LICENSE` | `209a2bb606463d450a1c31d0fa41d8b161239aeb` |
| `Models/VC/VCref_solver.m` | `matlab/Models/VC/VCref_solver.m` | `6e4cc19fbc0762cfb3f52df6debdd735d7b38103` |

`VCref_solver.m` is the two-segment subsegment Cosserat-rod model (VCref) from which the crest solver derives; it is kept here for provenance and is not called by crest.

## Derived code in `matlab/gt/`

The ground-truth generator of crest derives from the VCref model:

- `crest_tdcr_solve_1seg.m`: VCref for one segment, extended by L. Ticozzi to per-disk tendon hole positions (helical routing) and to any number of tendons; it returns residuals, exit flag, Jacobian, and unknowns for certification. The header carries the upstream attribution and MIT notice.
- `crest_solve_certified.m` (L. Ticozzi): load continuation with residual polishing, path continuity, determinant-sign and singular-value monitoring, and a direct-solve cross-check.
- `crest_generate_gt.m`, `crest_write_gt_batch.m`: batch generation of a dataset (robot from JSON, load cases from a file or drawn with a seed, replacement of cases that fail certification), written only if every run is certified.
- `crest_robot_from_json.m`: robot parameters for the solver, for any single-segment robot with straight or helical tendons.
