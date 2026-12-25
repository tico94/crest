#pragma once
/**
 * @file Synthesis.h
 * @brief Measurement synthesis: from a dataset and a synthesis
 *        request (schema `crest/synthesis/v1`, docs/measurements.md) to a measurement set
 *        (`crest/measurements/v1`).
 *
 * Simulated data. For every run, in file order, and every sensor in request order, every
 * arclength in order: the GT sample nearest to s (crest::batch::getSampleAt, tolerance 1e-4 m, as
 * the published programs) is perturbed with the sampling standard deviations:
 * - paper mode reproduces the synthesis of the published results: one std::mt19937(seed) for the whole
 *   request, one std::normal_distribution per perturbation (crest::batch::perturbPose and
 *   perturbVector, unchanged), and position draws as three sequenced statements in a configured
 *   order instead of the unspecified argument order of perturbPoint3;
 * - portable mode draws from one PortableNormalStream in the same consumption order (x, y, z for
 *   positions; [angular; linear] for poses and strains), pose noise again by Pose3::expmap.
 * The values depend on the standard library (paper mode) and the math library (portable), and pose
 * values on GTSAM's Pose3::expmap; the set records the build that produced it.
 *
 * Experimental data. The measurements are the triangulated disk positions at the active disk
 * indices, in disk order, without noise; the tip direction is never a measurement.
 *
 * In both modes, arclengths given as fractions f of L become f * L with L the arclength of the
 * run's last sample; arclengths outside [0, L] are rejected; the noise-model standard deviations
 * are sigma * sqrt(variance_inflation); the active indices are, for each measurement,
 * floor((n - 1) * s / L + 1e-9) for n estimation nodes, sorted and without repetitions.
 */

#include <cstdint>
#include <optional>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include <gtsam/geometry/Point3.h>

#include "crest/io/MeasurementSetIO.h"

namespace crest::synth {

/// One sensor group of a simulated request: a measurement type at a list of arclengths.
struct SensorSpec {
  io::MeasurementType type{io::MeasurementType::Position};
  std::vector<double> s;          ///< arclengths, as fractions of L or in m
  bool s_is_fraction{true};
};

/// A synthesis request (`crest/synthesis/v1`).
struct SynthesisRequest {
  std::string scenario;
  bool experimental{false};
  std::string dataset_name;
  std::string dataset_path;        ///< format (a) if simulated, (d) if experimental
  std::optional<std::string> dataset_sha256;  ///< recorded in the set (the caller verifies it, crest.datasets)
  std::optional<std::vector<int32_t>> run_ids;  ///< subset; absent = all runs
  int32_t nodes{11};               ///< estimation nodes for the active indices and the validator
  std::vector<SensorSpec> sensors; ///< simulated
  std::vector<int32_t> active_disks;  ///< experimental, 0-based
  double sigma_position{1e-3};     ///< m
  double sigma_rotation{1e-2};     ///< rad
  std::vector<double> sigma_strain{0.05, 0.05, 0.05, 0.05, 0.05, 0.05};
  double variance_inflation{10.0};
  std::string rng_mode{"portable"};  ///< paper | portable | none (experimental only)
  std::optional<uint32_t> rng_seed{42u};
  std::string position_draw_order{"xyz"};  ///< paper mode: a permutation of "xyz"
};

/// Parse and validate a request from JSON text; throws std::runtime_error.
SynthesisRequest parseSynthesisRequest(const std::string& json_text);
SynthesisRequest readSynthesisRequest(const std::string& path);

/// Run the synthesis; throws std::runtime_error (missing GT sample within 1e-4 m, arclength
/// outside [0, L], unknown run id, active disk out of range).
io::MeasurementSet synthesize(const SynthesisRequest& request);

/// Sequenced form of crest::batch::perturbPoint3: three draws from one
/// std::normal_distribution constructed here, assigned to the axes in `order` (for example "zyx":
/// the first draw perturbs z). Each coordinate is computed as p_i + n_i * sigma, as in the
/// published programs.
gtsam::Point3 perturbPoint3Sequenced(const gtsam::Point3& p, double sigma, std::mt19937& gen,
                                     const std::string& order);

/// The permutation of "xyz" in which perturbPoint3, as compiled in this binary, assigns
/// its three draws, determined by comparison with perturbPoint3Sequenced over 1000 calls; "" if
/// no permutation matches.
std::string detectPaperPositionDrawOrder();

/// Description of the build that runs the synthesis (setup, GTSAM version, compiler, C++ standard
/// library), recorded in measurement sets.
std::vector<std::pair<std::string, std::string>> buildDescription();

}  // namespace crest::synth
