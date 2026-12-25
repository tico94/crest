# crest

`crest` estimates the state of a continuum robot, that is, the pose of its backbone and the strain along it, from a few noisy measurements of positions, poses, or strains.
It is the reference implementation of the factor-graph method with Magnus-expansion priors of [[Ticozzi2026]](citing.md#ticozzi2026). It also provides simulated datasets of tendon-driven robots, an experimental dataset recorded on the robot of [[Dash2026]](citing.md#dash2026), and, for comparison, an implementation of Gaussian-process regression on SE(3) [[Lilge2022]](citing.md#lilge2022).

![Estimated backbones of 60 simulated robot configurations, colored by position error](assets/showcase_sim_batch_M2.png)

*60 simulated configurations of a tendon-driven robot, each estimated from five noisy position measurements along the backbone and colored by the position error.*

## What it does

- **Estimation.** The strain along the backbone is written in a small set of basis functions [[Mathew2025]](citing.md#mathew2025), linked to the backbone poses by the Magnus expansion, and estimated in a factor graph with GTSAM [[GTSAM]](citing.md#gtsam) ([Methods](methods.md), [Strain bases](bases.md)).
- **Data.** Simulated ground truth of three tendon-driven robots from a certified Cosserat-rod solver, and experimental measurements of a reconfigurable robot ([Measurements](measurements.md), [Robot configurations](robots.md)).
- **Evaluation.** Position, orientation, and tip-direction errors, timings, tables, figures, and Blender renders ([Figures and tables](plotting.md), [Blender renders](rendering.md)).
- **Reproduction.** The results of [Ticozzi2026] from the shipped measurement sets ([Reproducing the paper](reproducing.md)).
- **Extension.** New robots, strain bases, measurement types, and experimental data ([Extending](extending.md)).

![State estimate of one experimental configuration](assets/showcase_exp_single_M2.png)

*One experimental configuration estimated from three measured disks in the distal half of the backbone, colored by the position error at the disks.*

## Where to start

1. [Installation](installation.md): one script, conda, macOS (Apple Silicon) or Linux (x86_64).
2. [Quickstart: simulated data](quickstart-simulation.md) and [Quickstart: experimental data](quickstart-experimental.md).
3. [Concepts and conventions](concepts.md), then the user guide.

## Citing

Please cite [Ticozzi2026]; [Citing and references](citing.md) gives the BibTeX entry and the other references.

## License

`crest` is released under the MIT License (`LICENSE`). The vendored MATLAB code of tdcr-modeling [[Rao2021]](citing.md#rao2021) is MIT licensed; third-party notices are in `THIRD_PARTY_NOTICES.md`.

## Acknowledgements

The experimental dataset was recorded at the University of Illinois Urbana-Champaign by the co-authors of [Ticozzi2026] from that institution, on the reconfigurable tendon-driven continuum manipulator of [[Dash2026]](citing.md#dash2026), and is included with their permission.
The ground-truth solver derives from tdcr-modeling of the Continuum Robotics Laboratory [Rao2021].
