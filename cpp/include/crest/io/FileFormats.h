#pragma once
/**
 * @file FileFormats.h
 * @brief Exact readers and writers of the binary data formats.
 *
 * Unlike BatchIO (the readers used by the estimation programs), these functions keep every
 * stored value as the raw double that was read, without converting rotations to gtsam::Rot3, and
 * they check the file size exactly: a file is accepted only if the declared counts consume every
 * byte. Writing a value read from a file reproduces the file byte for byte. They serve crest_dump,
 * the cross-check tests against the Python readers, and the dataset checks.
 *
 * All files are little-endian, with int32 (4 bytes) and IEEE 754 double (8 bytes) fields and no
 * padding. The functions throw std::runtime_error on a malformed or truncated file and on a
 * big-endian host.
 */

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace crest::io {

/// One 152-byte record of formats (a) to (e): s, p[3], R[9] (column-major), strain[6].
/// For ground truth (a, b) the strain is stored as [u; v] (angular, then linear), which is the
/// [k; p] ordering of the C++ code; for estimates (e) it is [k; p] as well.
struct Record152 {
  double s{0.0};
  std::array<double, 3> p{};
  std::array<double, 9> R{};
  std::array<double, 6> strain{};
};

/// One run of a batch file of format (a) or (c).
struct GtRun {
  int32_t run_id{0};
  std::vector<Record152> records;
};

/// Format (a) simulated GT batch, also the layout of (c) experimental positions.
struct GtBatch {
  std::vector<GtRun> runs;
};

/// One run of format (d): the block of (a) followed by int32 has_tip_direction and double d[3].
/// The stored values are kept as read (d is zero when the flag is 0).
struct ExpRun {
  int32_t run_id{0};
  std::vector<Record152> records;
  int32_t has_tip_direction{0};
  std::array<double, 3> tip_direction{};
};

/// Format (d) experimental positions with tip direction.
struct ExpBatch {
  std::vector<ExpRun> runs;
};

/// One run of format (e): run_id, n_nodes, n_active, active[n_active], then n_nodes records.
struct EstimateRun {
  int32_t run_id{0};
  std::vector<int32_t> active_indices;
  std::vector<Record152> records;
};

/// Format (e) estimate file.
struct EstimateBatch {
  std::vector<EstimateRun> runs;
};

/// Names of the 14 doubles of a performance entry, in file order (docs/data_formats.md, format (f)).
const std::array<const char*, 14>& performanceFieldNames();

/// One entry of format (f). N_measurements is absent in the 116-byte layout.
struct PerformanceEntryRaw {
  int32_t N_nodes{0};
  std::optional<int32_t> N_measurements;
  std::array<double, 14> values{};
};

/// Per-run block appended by the experimental programs: avg_pos_err_pct, iterations,
/// tip_rot_err_deg (NaN when the run has no measured tip direction).
struct PerRunExperimental {
  double avg_pos_err_pct{0.0};
  double iterations{0.0};
  double tip_rot_err_deg{0.0};
};

/// Format (f) performance file.
struct PerformanceFile {
  int entry_bytes{120};  ///< 120 (current layout) or 116 (layout without N_measurements)
  std::vector<PerformanceEntryRaw> entries;
  std::optional<std::vector<PerRunExperimental>> per_run;  ///< present in experimental files only
};

/// Read a whole file into memory, or throw.
std::string readFileBytes(const std::string& path);

/// Write bytes to a file (truncating), or throw.
void writeFileBytes(const std::string& path, const std::string& bytes);

/// Format (a) (and (c)): int32 n_runs; per run int32 run_id, int32 n_nodes, n_nodes records.
GtBatch parseGtBatch(const std::string& bytes);
std::string serializeGtBatch(const GtBatch& batch);

/// Format (b) single-run GT: int32 n_nodes followed by n_nodes records.
std::vector<Record152> parseGtSingle(const std::string& bytes);
std::string serializeGtSingle(const std::vector<Record152>& records);

/// Format (d).
ExpBatch parseExpBatch(const std::string& bytes);
std::string serializeExpBatch(const ExpBatch& batch);

/// Format (e).
EstimateBatch parseEstimateBatch(const std::string& bytes);
std::string serializeEstimateBatch(const EstimateBatch& batch);

/// Format (f). Layout selection, in this order: file size a multiple of 120 bytes gives 120-byte
/// entries without a per-run block; otherwise the smallest k >= 1 such that k 120-byte entries
/// followed by int32 n_runs and n_runs * 24 bytes fill the file exactly gives an experimental
/// file; otherwise a size that is a multiple of 116 gives the 116-byte layout. Anything else throws.
PerformanceFile parsePerformanceFile(const std::string& bytes);
std::string serializePerformanceFile(const PerformanceFile& file);

/// Placeholder check of experimental files: every rotation is the identity and every strain
/// is [0,0,0,0,0,1]. Returns an empty string if all records match, otherwise a description of the
/// first mismatch.
std::string checkExperimentalPlaceholders(const std::vector<Record152>& records);

}  // namespace crest::io
