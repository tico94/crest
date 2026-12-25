# Changelog

## 0.1.0 (2026-12-25)

First public release, accompanying [Ticozzi2026] (accepted for publication in IEEE Robotics and Automation Letters; arXiv:2604.15619).

- Factor-graph state estimation of continuum robots with Magnus-expansion priors on Geometric Variable Strain coefficients (GTSAM), with monomial, Legendre, B-spline, and linear, quadratic, and cubic FEM strain bases.
- Gaussian-process regression on SE(3) [Lilge2022] as baseline.
- Position, pose, and strain measurements; simulated measurements with documented, platform-independent noise, and experimental data.
- Datasets: simulated ground truth of three tendon-driven robots from a certified Cosserat-rod solver, and the experimental measurements of [Ticozzi2026] recorded on the robot of [Dash2026].
- Command-line interface (`crest`): runs, comparisons, figures and tables, Blender renders, and `crest paper reproduce`.
- Default setup (conda-forge GTSAM 4.3.0) on macOS (Apple Silicon) and Linux (x86_64); published setup (GTSAM 4.3a0) on macOS (Apple Silicon) for an exact reproduction of the published results.
