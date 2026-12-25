#pragma once
/**
 * @file BatchIO.h
 * @brief Readers and writers of the binary data formats: simulated GT batches (a), experimental runs with tip
 *        direction (d), estimate files (e), and performance files (f). All functions throw
 *        std::runtime_error on I/O errors or truncated input.
 */

#include "crest/io/BatchTypes.h"

#include <cstdint>
#include <fstream>
#include <map>
#include <string>

namespace crest::batch {

/// Open a binary file for reading, or throw.
std::ifstream openInputBinaryOrThrow(const std::string& path);

/// Open a binary file for writing (truncating or appending), or throw.
std::ofstream openOutputBinaryOrThrow(const std::string& path, bool truncate = true);

/// Read the leading int32 n_runs of a batch file (formats a, d, e).
int32_t readBatchRunCount(std::istream& in);

/// Write the leading int32 n_runs of an estimate file (format e).
void writeBatchRunCount(std::ostream& out, int32_t n_runs);

/// Read one run of format (a): run_id, n_nodes, then 152-byte records s, p[3], R[9] (column-major),
/// u[3] (angular), v[3] (linear); the strain is stored as [u; v]. total_length is the last s.
GroundTruth readGroundTruthRun(std::istream& in);

// Reads one run of an experimental position + tip-direction file
// (UIUC_posdir_measurements_*.bin): the node block of readGroundTruthRun()
// followed by an int32 has_tip_direction flag and a double[3] tip direction.
ExperimentalRun readExperimentalRun(std::istream& in);

/// Write the header of one run of format (e): run_id, n_nodes, n_active, active[n_active].
void writeEstimatedRunHeader(std::ostream& out, int32_t run_id, int32_t num_nodes, const std::vector<int32_t>& active_indices);

/// Write one 152-byte record of format (e): s, p[3], R[9] (column-major), strain[6] ([k; p]).
void writeEstimatedNode(std::ostream& out,
                        double s,
                        const gtsam::Pose3& pose,
                        const gtsam::Vector6& strain);

/// Read the entries of a performance file (format f; also the 116-byte layout without
/// N_measurements), keyed by N_nodes or, if requested, by N_measurements. A missing file yields
/// an empty map; the layout is chosen by file size and a plausibility score of the parsed values.
std::map<int, PerformanceEntry> readPerformanceFile(const std::string& path,
                                                    bool key_by_measurements = false);

/// Write all entries of a performance file (format f), truncating the file.
void writePerformanceFile(const std::string& path, const std::map<int, PerformanceEntry>& entries);

/// Replace or add the entry with the same N_nodes in an existing performance file.
void upsertPerformanceEntry(const std::string& path, const PerformanceEntry& entry);

// Variant that keys entries by N_measurements instead of N_nodes.
// Use this for experiment files where N_nodes is fixed and N_measurements varies.
void upsertPerformanceEntryByMeasurements(const std::string& path, const PerformanceEntry& entry);

} // namespace crest::batch
