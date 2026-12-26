# crest

`crest` estimates the state of a continuum robot, that is, the pose of its backbone and the strain along it, from a few noisy measurements of positions, poses, or strains.
It is the reference implementation of the method in [1]. It also provides simulated datasets of tendon-driven robots, an experimental dataset recorded on the robot of [3], and, for comparison, an implementation of the method of [2].

![Estimated backbones of 60 simulated robot configurations, colored by position error](docs/assets/showcase_sim_batch_M2.png)

*60 simulated configurations of a tendon-driven robot, each estimated from five noisy position measurements along the backbone and colored by the position error.*

![State estimate of one experimental configuration](docs/assets/showcase_exp_single_M2.png)

*One experimental configuration estimated from three measured disks in the distal half of the backbone, colored by the position error at the disks.*

## How it works

The strain field along the backbone is written as a combination of a small number of basis functions (Geometric Variable Strain [5]), so that the state of the robot is described by a compact vector of coefficients.
A factor graph links these coefficients to backbone poses at discrete points through the Magnus expansion of the strain field, and the measurements enter as additional factors on the poses or on the strain.
The graph is built and solved with GTSAM [4] (Levenberg-Marquardt).
For comparison, the library also implements Gaussian-process regression on SE(3) [2] in the same framework.

Everything runs from YAML files through a command-line interface (or its Python API), which also computes error metrics and writes tables, figures, and optional Blender renders.

## Installation

Requires conda (for example [Miniforge](https://conda-forge.org/download/)) on macOS with Apple Silicon or Linux x86_64. All dependencies, GTSAM included, come from conda-forge.

<!-- docs-test: ci -->
```bash
git clone https://github.com/tico94/crest.git
cd crest
bash scripts/install.sh
conda activate crest
```

The script builds the library, installs the command-line tool `crest`, and runs the tests. Details and options: [Installation](docs/installation.md).

## Quickstart

<!-- docs-test: run -->
```bash
crest run configs/runs/S3.yaml    # simulated robot
crest run configs/runs/E2.yaml    # experimental robot
```

Each command estimates the state of every configuration of the dataset, with the method of [1] and, for comparison, that of [2], and writes error tables and figures to `results/`.
What the runs contain, how to choose measurements and methods, and how to define new robots: [Quickstart](docs/quickstart-simulation.md) and the [documentation](docs/index.md).

## Reproducing the paper

`crest paper reproduce` reruns the evaluation of [1].
The default installation uses a newer GTSAM release and a different linear solver than the one used for the paper, so most published numbers are reproduced, while a few simulated cases and the run times differ.
An exact rebuild of the published setup is possible on macOS with Apple Silicon.
Details: [Reproducing the paper](docs/reproducing.md).

## Citing

If you use `crest`, please cite [1] (accepted for publication in IEEE Robotics and Automation Letters; until it appears on IEEE Xplore, please cite the arXiv version):

```bibtex
@misc{ticozzi2026factorgraphbasedcontinuumrobot,
      title={Factor Graph-Based Continuum Robot State Estimation with Magnus Expansion Priors}, 
      author={Lorenzo Ticozzi and Sabyasachi Dash and Yangkun Liu and Patricio A. Vela and Panagiotis Tsiotras},
      year={2026},
      eprint={2604.15619},
      archivePrefix={arXiv},
      primaryClass={cs.RO},
      url={https://arxiv.org/abs/2604.15619}, 
}
```

## References

[1] L. Ticozzi, S. Dash, Y. Liu, P. A. Vela, and P. Tsiotras, "Factor graph-based continuum robot state estimation with Magnus expansion priors," arXiv:2604.15619, 2026.

[2] S. Lilge, T. D. Barfoot, and J. Burgner-Kahrs, "Continuum robot state estimation using Gaussian process regression on SE(3)," *Int. J. Robot. Res.*, vol. 41, no. 13-14, pp. 1099–1120, 2022, doi: 10.1177/02783649221128843.

[3] S. Dash, J. Golden, and G. Krishnan, "Actuation space reduction to facilitate insightful shape matching in a novel reconfigurable tendon driven continuum manipulator," in *Proc. IEEE 9th Int. Conf. Soft Robotics (RoboSoft)*, 2026, pp. 1011–1017, doi: 10.1109/RoboSoft67810.2026.11522832.

[4] F. Dellaert and GTSAM Contributors, "GTSAM 4.3.0," Zenodo, 2026, doi: 10.5281/zenodo.22866773.

[5] A. T. Mathew, D. Feliu-Talegon, A. Y. Alkayas, F. Boyer, and F. Renda, "Reduced order modeling of hybrid soft-rigid robots using global, local, and state-dependent strain parameterization," *Int. J. Robot. Res.*, vol. 44, no. 1, pp. 129–154, 2025, doi: 10.1177/02783649241262333.

Further references (ground-truth solver, numerical methods): [Citing and references](docs/citing.md).

## License and acknowledgements

`crest` is released under the MIT License (`LICENSE`). Third-party code and its licenses: `THIRD_PARTY_NOTICES.md`.

The experimental dataset was recorded at the University of Illinois Urbana-Champaign by the co-authors of [1] from that institution, on the reconfigurable tendon-driven continuum manipulator of [3], and is included with their permission.
