#pragma once
/**
 * @file MeasurementSetIO.h
 * @brief Measurement-set files, schema `crest/measurements/v1`.
 *
 * A measurement set is the explicit, versioned input of the estimators: per run, the backbone
 * length, the active-node metadata of the estimate-file header, and an ordered list of
 * measurements. Doubles are written as JSON numbers with round-trip precision (nlohmann::json,
 * Grisu2) and read back with correct rounding, so a write-read cycle is bit-identical; the test
 * `io.test_io` checks this on random bit patterns. Non-finite values are rejected.
 *
 * Measurement values and sigmas:
 * - position: value [x, y, z] (m), sigma [3] (m);
 * - pose: value {R: 3x3 row-major nested list, t: [3]}, stored here as 12 doubles (R row-major,
 *   then t), sigma [6] in the gtsam::Pose3 tangent order [rotation (rad); translation (m)];
 * - strain: value [kx, ky, kz, px, py, pz] (1/m and dimensionless), sigma [6].
 * Sigmas are the noise-model standard deviations after variance inflation.
 */

#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace crest::io {

/// Measurement types of a measurement set (docs/data_formats.md).
enum class MeasurementType { Position, Pose, Strain };

/// JSON name of a measurement type ("position", "pose", "strain").
const char* toString(MeasurementType type);

/// Number of doubles in `value` (3, 12, 6) and in `sigma` (3, 6, 6) for a type.
size_t valueSize(MeasurementType type);
size_t sigmaSize(MeasurementType type);

/// One measurement, in the order in which the synthesis produced it.
struct MeasurementRecord {
  MeasurementType type{MeasurementType::Position};
  double s{0.0};               ///< arclength (m) as requested by the scenario, unchanged
  std::vector<double> value;   ///< see valueSize(); pose: R row-major (9), then t (3)
  std::vector<double> sigma;   ///< see sigmaSize()
};

/// Measurements of one run.
struct RunMeasurements {
  int32_t run_id{0};
  double L{0.0};                          ///< backbone length of the run (m)
  std::vector<int32_t> active_indices;    ///< estimate-file header metadata
  std::vector<MeasurementRecord> measurements;
};

/// A measurement-set file.
struct MeasurementSet {
  std::string scenario;                   ///< scenario name, for example "S3_position"
  std::string rng_mode{"none"};           ///< "paper", "portable", or "none" (no injected noise)
  std::optional<uint32_t> rng_seed;       ///< std::mt19937 seed; absent when rng_mode is "none"
  std::optional<int32_t> validator_nodes; ///< node count the set was validated against, if any
  std::optional<std::string> dataset;     ///< dataset name, if known
  std::optional<std::string> dataset_sha256;
  /// Provenance of the values (program, build setup, GTSAM version, compiler, standard library,
  /// noise algorithm); free-form string pairs in insertion order, empty if unknown.
  std::vector<std::pair<std::string, std::string>> generator;
  std::vector<RunMeasurements> runs;
};

/// Schema identifier written to and required in every file.
inline constexpr const char* kMeasurementSetSchema = "crest/measurements/v1";

/// Parse and validate a measurement set from JSON text; throws std::runtime_error with the JSON
/// path of the first problem.
MeasurementSet parseMeasurementSet(const std::string& json_text);

/// Validate and serialize a measurement set (two-space indentation, trailing newline).
std::string serializeMeasurementSet(const MeasurementSet& set);

/// File wrappers.
MeasurementSet readMeasurementSet(const std::string& path);
void writeMeasurementSet(const std::string& path, const MeasurementSet& set);

/// Structural checks shared by the parser and the serializer: sizes, finite values, positive
/// sigmas, 0 <= s <= L, L > 0, rng fields consistent, run ids unique.
void validateMeasurementSet(const MeasurementSet& set);

}  // namespace crest::io
