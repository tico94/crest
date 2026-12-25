# uiuc_tdcr: experimental TDCR measurements

Triangulated disk positions and measured tip directions of a reconfigurable tendon-driven continuum manipulator inspired by Dash et al. [2], used in the experiments of [1] (scenarios E1 and E2).

## Files

| File | Format | Content |
|---|---|---|
| `runs.bin` | (d) experimental positions with tip direction | 20 runs (ids 1 to 20), 11 disks each, with the tip-direction flag and direction |
| `groups.yaml` | `crest/exp-groups/v1` | Groups of runs, tendon displacements, tip-direction availability |
| `hardware.yaml` | `crest/exp-hardware/v1` | Robot dimensions of [2], used for renders only |
| `manifest.yaml` | `crest/dataset/v1` | Sizes, SHA-256, content, provenance |

Byte layouts: `docs/data_formats.md`.
Positions are in meters in the base frame.
The rotations and strains stored in the file are placeholders (identity and $[0,0,0,0,0,1]$); the readers check them and expose positions only.
The tip direction is the unit tip-axis direction in the base frame, proximal to distal; it is evaluation ground truth only and never a measurement.

## Measurements

The backbone centerline was reconstructed by triangulating the centers of 11 disks, manually annotated in the images of two RGB cameras [1, Sec. V-A].
The tip direction was obtained by annotating two points along the distal segment in each view and intersecting the two back-projection planes, averaged over six annotations; rotation about the tip axis was not measured.
The disk arclengths are $0, 0.027, \dots, 0.27$ m (stored values listed in `manifest.yaml`).

## Runs and groups

| Runs | Tag | Disk group of [1, Table III] | Tendon displacement (mm) | Tip direction |
|---|---|---|---|---|
| 1-5 | `123` | P (disks 0-2) | 10, 15, 20, 25, 30 | all except run 2 |
| 6-10 | `567` | M (disks 4-6) | 10, 15, 20, 25, 30 | all except run 7 |
| 11-15 | `91011` | D (disks 8-10) | 10, 15, 20, 25, 30 | all except run 12 |
| 16-20 | `parallel` | parallel (straight) tendon routing, not reported in [1] | 10, 15, 20, 25, 30 | none |

The tip direction was not measured in the 15 mm configurations, where the back-projection planes of the two views were nearly parallel [1, Sec. V-A].
`crest paper reproduce` also runs the `parallel` group, as entries beyond the publication (`exp-E1-parallel-*`, `exp-E2-parallel-*`).

## Citation

Experimental hardware and data: [2]. Results on this dataset: [1].

[1] L. Ticozzi, S. Dash, Y. Liu, P. A. Vela, and P. Tsiotras, "Factor graph-based continuum robot state estimation with Magnus expansion priors," arXiv:2604.15619, 2026.

[2] S. Dash, J. Golden, and G. Krishnan, "Actuation space reduction to facilitate insightful shape matching in a novel reconfigurable tendon driven continuum manipulator," in *Proc. IEEE 9th Int. Conf. Soft Robotics (RoboSoft)*, Kanazawa, Japan, 2026, pp. 1011–1017, doi: 10.1109/RoboSoft67810.2026.11522832.

## Acknowledgments

The data were recorded at the University of Illinois Urbana-Champaign by the co-authors of [1] from that institution, on the reconfigurable tendon-driven continuum manipulator of [2], and are included with their permission.
