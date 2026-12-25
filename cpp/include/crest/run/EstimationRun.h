#pragma once
/**
 * @file EstimationRun.h
 * @brief The estimation runner behind `crest_estimate`.
 *
 * Input: an estimation request (schema `crest/estimate/v1`, docs/estimation.md) naming a dataset
 * (format (a) if simulated, (d) if experimental), a measurement set (`crest/measurements/v1`), a
 * resolved method block, the query block, and an output directory.
 *
 * The per-run pipeline replicates the programs that produced the results of [Ticozzi2026] exactly:
 * - runs are processed in the order of the measurement set; the GT or experimental run is looked
 *   up by its id, and the set's L must equal the run's last arclength bit for bit;
 * - measurements are passed to the estimators in set order within each type: poses on node
 *   floor(s / ds + 0.5) with ds = L / (n - 1), strains and positions with their
 *   arclength (associated by the estimators); every noise model is
 *   gtsam::noiseModel::Diagonal::Sigmas(sigma), as in the mains;
 * - proposed method: the SoftRobotModel is built per run with `divisions` equal divisions of
 *   length L / divisions and (n - 1) / divisions + 1 nodes each, inside the solve timer; solve time
 *   = model setup + runMagnusEstimator; baseline: solve time = runLilgeEstimator;
 * - simulated data: query time = sampler construction plus queries at every GT arclength; errors
 *   at every GT sample; tip position error at the last sample;
 * - experimental data: dense output on the dense grid (dense_points_between_nodes interior
 *   points per node interval, plus the last node), from one sampler; errors at every disk with a
 *   fresh sampler (timed); tip-direction error for runs that have a measured direction;
 * - statistics through crest::batch::BatchStatsAccumulator, as in the mains.
 * The estimate-file headers carry the set's active indices.
 *
 * Outputs: estimates.bin (format (e)), performance.bin (format (f), the
 * performance file: one entry, plus the per-run block for experimental data), metrics.json,
 * per_run.csv, states.json, measurements.json (byte copy of the set), run.resolved.json, log.txt.
 */

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace crest::run {

/// Resolved method block (the integer basis parameters; Python resolves dofs_per_component).
struct MethodSpec {
  std::string name;                       ///< for example "M2_fem_linear"
  bool proposed{true};                    ///< proposed (runMagnusEstimator) or baseline
  int32_t estimation_nodes{11};
  // proposed
  std::string basis{"fem_linear"};        ///< monomial | legendre | bspline | fem_linear | fem_quadratic | fem_cubic
  std::vector<int> basis_parameters;      ///< DivisionParams::poly_degrees, size 6
  int32_t divisions{1};
  std::array<double, 6> strain_prior_sigma{3000.0, 3000.0, 3000.0, 30.0, 30.0, 30.0};
  std::array<double, 6> magnus_sigma{1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 1e-6};
  // baseline
  std::array<double, 6> Qc_diag{1000.0, 1000.0, 1000.0, 1.0, 1.0, 1.0};
  double relative_error_tol{1e-9};
};

/// An estimation request (`crest/estimate/v1`). Relative paths are taken relative to the
/// directory of the request file (or the working directory for parseEstimationRequest).
struct EstimationRequest {
  std::string name;
  bool experimental{false};
  std::string dataset_name;
  std::string dataset_path;
  std::optional<std::string> dataset_sha256;   ///< checked against the file when given
  std::string measurements_path;
  MethodSpec method;
  int32_t dense_points_between_nodes{5};       ///< experimental dense output
  std::string output_directory;
  bool overwrite{false};
  std::string request_json;                    ///< the request as given (for run.resolved.json)
};

/// Parse and validate a request; relative paths are resolved against `base_dir` (may be empty).
EstimationRequest parseEstimationRequest(const std::string& json_text, const std::string& base_dir = "");
EstimationRequest readEstimationRequest(const std::string& path);

/// Summary of a completed run (also written to metrics.json).
struct EstimationSummary {
  int32_t n_runs{0};
  size_t n_warnings{0};
  std::string output_directory;
};

/// Run the request: validate the measurement set against the method's node grid (warnings are
/// printed and written to log.txt), estimate every run, write the outputs. Progress
/// and the summary in the format of the published programs go to stdout. Throws std::runtime_error on invalid input or an
/// existing output directory without `overwrite`.
EstimationSummary runEstimation(const EstimationRequest& request);

/// JSON object describing the build and the machine (`crest_info`): version, setup,
/// linear solver of each estimator, GTSAM version string and config.h macros, Eigen and TBB
/// versions, compiler and flags, OS, architecture, CPU model, GLIBC_TUNABLES.
std::string infoJson(int indent = 1);

/// SHA-256 of a file, lowercase hexadecimal.
std::string sha256File(const std::string& path);

}  // namespace crest::run
