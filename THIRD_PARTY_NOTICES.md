# Third-party notices

| Component | Location | Version and source | License |
|---|---|---|---|
| CppUnitLite | `cpp/third_party/CppUnitLite/` (tests only) | GTSAM tag `4.3.0`, commit `71a25ca36c084cbad1f872e812d6d97fbadfdb05`, directory `CppUnitLite/`, unmodified | GTSAM license, `cpp/third_party/CppUnitLite/LICENSE` and `LICENSE.BSD` (BSD); the files carry the GTSAM copyright header |
| nlohmann/json | `cpp/third_party/nlohmann/json.hpp` | release `v3.12.0`, commit `55f93686c01528224f448c19128836e7df245f72`, `single_include/nlohmann/json.hpp`, unmodified | MIT, `cpp/third_party/nlohmann/LICENSE.MIT` |
| tdcr-modeling | `matlab/third_party/tdcr_modeling/` (`LICENSE`, `Models/VC/VCref_solver.m`, unmodified); derived code in `matlab/gt/` | `github.com/SvenLilge/tdcr-modeling`, commit `379d34a68c47d95629eb59e8d8ad9965f66947c0`; the derived code extends it (helical routing, any number of tendons, certification) | MIT, `matlab/third_party/tdcr_modeling/LICENSE`; derived files listed in `matlab/third_party/tdcr_modeling/NOTICE.md` |

Not redistributed: GTSAM itself (conda-forge package, or the source build of the published setup), Eigen, Boost, TBB.
