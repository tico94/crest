# Citing and references

## Citing `crest`

Please cite the reference publication [Ticozzi2026] (`CITATION.cff` in the repository root), and, as applicable, the baseline [Lilge2022], the Geometric Variable Strain framework [Mathew2025], GTSAM [GTSAM], and the robot models of the ground-truth solver [Rao2021].
Work with the experimental data should cite [Dash2026].

Equation, section, table, and figure numbers of [Ticozzi2026] in this documentation and in the source code follow the arXiv version.

## References

Source comments cite these entries by key, with equation numbers where they apply, for example `[Ticozzi2026, Eq. (9)]` or `[Lilge2022, Eq. (28)]`.

<a id="ticozzi2026"></a>**[Ticozzi2026]** L. Ticozzi, S. Dash, Y. Liu, P. A. Vela, and P. Tsiotras, "Factor graph-based continuum robot state estimation with Magnus expansion priors," arXiv:2604.15619, 2026. Accepted for publication in *IEEE Robot. Autom. Lett.* [Online]. Available: <https://arxiv.org/abs/2604.15619>.
The reference publication: the proposed method, the scenarios, and Tables I to III.

<a id="lilge2022"></a>**[Lilge2022]** S. Lilge, T. D. Barfoot, and J. Burgner-Kahrs, "Continuum robot state estimation using Gaussian process regression on SE(3)," *Int. J. Robot. Res.*, vol. 41, no. 13-14, pp. 1099–1120, 2022, doi: 10.1177/02783649221128843.
The baseline.

<a id="lilge2025"></a>**[Lilge2025]** S. Lilge, T. Barfoot, and J. Burgner-Kahrs, "State estimation for continuum multirobot systems on SE(3)," *IEEE Trans. Robot.*, vol. 41, pp. 905–925, 2025, doi: 10.1109/TRO.2024.3521859.
Related work by the authors of the baseline.

<a id="anderson2015"></a>**[Anderson2015]** S. Anderson and T. D. Barfoot, "Full STEAM ahead: Exactly sparse Gaussian process regression for batch continuous-time trajectory estimation on SE(3)," in *Proc. IEEE/RSJ Int. Conf. Intell. Robots Syst. (IROS)*, 2015, pp. 157–164, doi: 10.1109/IROS.2015.7353368.
Origin of the SE(3) Gaussian-process prior of the baseline.

<a id="barfoot2014"></a>**[Barfoot2014]** T. D. Barfoot, C. H. Tong, and S. Särkkä, "Batch continuous-time trajectory estimation as exactly sparse Gaussian process regression," in *Proc. Robotics: Science and Systems*, 2014.
Gaussian-process interpolation of the baseline.

<a id="barfoot2024"></a>**[Barfoot2024]** T. D. Barfoot, *State Estimation for Robotics*, 2nd ed. Cambridge University Press, 2024, doi: 10.1017/9781009299909.
SE(3) Jacobians.

<a id="mathew2025"></a>**[Mathew2025]** A. T. Mathew, D. Feliu-Talegon, A. Y. Alkayas, F. Boyer, and F. Renda, "Reduced order modeling of hybrid soft-rigid robots using global, local, and state-dependent strain parameterization," *Int. J. Robot. Res.*, vol. 44, no. 1, pp. 129–154, 2025, doi: 10.1177/02783649241262333.
Geometric Variable Strain, local (FEM-like) bases, and the fourth-order Magnus quadrature.

<a id="mathew2026"></a>**[Mathew2026]** A. T. Mathew, F. Boyer, V. Lebastard, and F. Renda, "Analytical derivatives of strain-based dynamic model for hybrid soft-rigid robots," *Int. J. Robot. Res.*, vol. 45, no. 1, pp. 128–158, 2026, doi: 10.1177/02783649251346209.
The derivative $\partial\Omega/\partial q$ of the Magnus expansion.

<a id="mathew2023"></a>**[Mathew2023]** A. T. Mathew, I. Ben Hmida, C. Armanini, F. Boyer, and F. Renda, "SoRoSim: A MATLAB toolbox for hybrid rigid-soft robots based on the geometric variable-strain approach," *IEEE Robot. Autom. Mag.*, vol. 30, no. 3, pp. 106–122, 2023, doi: 10.1109/MRA.2022.3202488.
Software of the Geometric Variable Strain approach.

<a id="renda2020"></a>**[Renda2020]** F. Renda, C. Armanini, V. Lebastard, F. Candelier, and F. Boyer, "A geometric variable-strain approach for static modeling of soft manipulators with tendon and fluidic actuation," *IEEE Robot. Autom. Lett.*, vol. 5, no. 3, pp. 4006–4013, 2020, doi: 10.1109/LRA.2020.2985620.
The original Geometric Variable Strain formulation.

<a id="rao2021"></a>**[Rao2021]** P. Rao, Q. Peyron, S. Lilge, and J. Burgner-Kahrs, "How to model tendon-driven continuum robots and benchmark modelling performance," *Front. Robot. AI*, vol. 7, 2021, doi: 10.3389/frobt.2020.630245. Code: <https://github.com/SvenLilge/tdcr-modeling> (MIT License).
The Cosserat-rod model from which the ground-truth solver derives (`matlab/third_party/tdcr_modeling/NOTICE.md`).

<a id="magnus1954"></a>**[Magnus1954]** W. Magnus, "On the exponential solution of differential equations for a linear operator," *Commun. Pure Appl. Math.*, vol. 7, no. 4, pp. 649–673, 1954, doi: 10.1002/cpa.3160070404.
The Magnus expansion.

<a id="dellaert2017"></a>**[Dellaert2017]** F. Dellaert and M. Kaess, "Factor graphs for robot perception," *Found. Trends Robot.*, vol. 6, pp. 1–139, 2017, doi: 10.1561/2300000043.
Factor graphs.

<a id="gtsam"></a>**[GTSAM]** F. Dellaert and GTSAM Contributors, "GTSAM 4.3.0," Zenodo, 2026, doi: 10.5281/zenodo.22866773. Code: <https://github.com/borglab/gtsam>.
The factor-graph library of both estimators.

<a id="sola2018"></a>**[Sola2018]** J. Solà, J. Deray, and D. Atchuthan, "A micro Lie theory for state estimation in robotics," arXiv:1812.01537, 2018.
Lie-group perturbations and Jacobians.

<a id="dash2026"></a>**[Dash2026]** S. Dash, J. Golden, and G. Krishnan, "Actuation space reduction to facilitate insightful shape matching in a novel reconfigurable tendon driven continuum manipulator," in *Proc. IEEE 9th Int. Conf. Soft Robotics (RoboSoft)*, Kanazawa, Japan, 2026, pp. 1011–1017, doi: 10.1109/RoboSoft67810.2026.11522832; preprint arXiv:2604.12792.
The robot of the experimental data.

## Where the references are cited

| Place | References |
|---|---|
| README | Ticozzi2026, Lilge2022, Dash2026, GTSAM, Mathew2025 |
| `CITATION.cff` | Ticozzi2026 (preferred citation), Lilge2022, Mathew2025, Rao2021, GTSAM |
| `SoftRobotModel.h`, `MagnusFactor.h`, `MagnusStrainFactor.h` | Ticozzi2026, Mathew2025, Mathew2026, Magnus1954, Sola2018 |
| `LilgePriorFactor.h`, `LilgeBatchEstimator.h`, `MathUtils.h` | Lilge2022, Anderson2015, Barfoot2014, Barfoot2024, Sola2018 |
| `MagnusBatchEstimator.h` | Ticozzi2026, Dellaert2017, GTSAM |
| MATLAB solver (`matlab/gt/crest_tdcr_solve_1seg.m`) and `NOTICE.md` of the vendored code | Rao2021, with the MIT notice |
| Experimental dataset (`data/exp/uiuc_tdcr/README.md`) | Dash2026 |
| [Methods](methods.md), [Strain bases](bases.md), [Robot configurations](robots.md), [Reproducing the paper](reproducing.md) | Ticozzi2026, Lilge2022, Anderson2015, Barfoot2024, Mathew2025, Mathew2026, Renda2020, Rao2021 |
| [Quickstart: experimental data](quickstart-experimental.md), [Measurements](measurements.md) | Ticozzi2026, Dash2026 |
