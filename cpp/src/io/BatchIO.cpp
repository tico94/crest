#include "crest/io/BatchIO.h"

#include <array>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <gtsam/base/Matrix.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Rot3.h>

namespace crest::batch {
namespace {

template <typename T>
void readOrThrow(std::istream& in, T& value, const char* what) {
  in.read(reinterpret_cast<char*>(&value), sizeof(T));
  if (!in) {
    throw std::runtime_error(std::string("Failed to read ") + what + ".");
  }
}

template <typename T>
void writeOrThrow(std::ostream& out, const T& value, const char* what) {
  out.write(reinterpret_cast<const char*>(&value), sizeof(T));
  if (!out) {
    throw std::runtime_error(std::string("Failed to write ") + what + ".");
  }
}

constexpr int kPerformanceDoubles = 14;

struct ParsedPerformance {
  std::map<int, PerformanceEntry> entries;
  int plausibility_score{0};
  bool parsed_cleanly{false};
};

bool isFiniteNonNegative(const double v) {
  return std::isfinite(v) && v >= 0.0;
}

int plausibilityScore(const std::map<int, PerformanceEntry>& entries) {
  int score = 0;
  for (const auto& [_, e] : entries) {
    if (e.N_nodes <= 0 || e.N_nodes > 10000) {
      continue;
    }

    if (!isFiniteNonNegative(e.avg_pos_err) || e.avg_pos_err > 10.0) {
      continue;
    }
    if (!isFiniteNonNegative(e.std_pos_err) || e.std_pos_err > 10.0) {
      continue;
    }
    if (!isFiniteNonNegative(e.max_pos_err) || e.max_pos_err > 10.0) {
      continue;
    }

    if (!isFiniteNonNegative(e.avg_rot_err) || e.avg_rot_err > 20.0) {
      continue;
    }
    if (!isFiniteNonNegative(e.std_rot_err) || e.std_rot_err > 20.0) {
      continue;
    }
    if (!isFiniteNonNegative(e.max_rot_err) || e.max_rot_err > 20.0) {
      continue;
    }

    if (!isFiniteNonNegative(e.avg_total_time) || e.avg_total_time > 1e6) {
      continue;
    }

    score++;
  }
  return score;
}

std::optional<ParsedPerformance> parsePerformanceFile(const std::string& path, const bool has_padding,
                                                      const bool key_by_measurements = false) {
  std::ifstream in(path, std::ios::binary);
  if (!in.is_open()) {
    return std::nullopt;
  }

  std::map<int, PerformanceEntry> out;

  while (true) {
    int32_t n_nodes = 0;
    in.read(reinterpret_cast<char*>(&n_nodes), sizeof(n_nodes));
    if (!in) {
      if (in.eof() && in.gcount() == 0) {
        break; // clean EOF
      }
      return std::nullopt;
    }

    int32_t n_measurements = 0;
    if (has_padding) {
      in.read(reinterpret_cast<char*>(&n_measurements), sizeof(n_measurements));
      if (!in) {
        return std::nullopt;
      }
    }

    std::array<double, kPerformanceDoubles> vals{};
    in.read(reinterpret_cast<char*>(vals.data()), sizeof(double) * vals.size());
    if (!in) {
      return std::nullopt;
    }

    PerformanceEntry entry;
    entry.N_nodes = n_nodes;
    entry.N_measurements = n_measurements;
    entry.avg_pos_err = vals[0];
    entry.std_pos_err = vals[1];
    entry.max_pos_err = vals[2];
    entry.avg_rot_err = vals[3];
    entry.std_rot_err = vals[4];
    entry.max_rot_err = vals[5];
    entry.avg_est_time = vals[6];
    entry.std_est_time = vals[7];
    entry.avg_qry_time = vals[8];
    entry.std_qry_time = vals[9];
    entry.avg_total_time = vals[10];
    entry.std_total_time = vals[11];
    entry.avg_iters = vals[12];
    entry.std_iters = vals[13];

    const int key = key_by_measurements
        ? static_cast<int>(entry.N_measurements)
        : static_cast<int>(entry.N_nodes);
    out[key] = entry;
  }

  ParsedPerformance parsed;
  parsed.entries = std::move(out);
  parsed.plausibility_score = plausibilityScore(parsed.entries);
  parsed.parsed_cleanly = true;
  return parsed;
}

} // namespace

std::ifstream openInputBinaryOrThrow(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in.is_open()) {
    throw std::runtime_error("Failed to open: " + path);
  }
  return in;
}

std::ofstream openOutputBinaryOrThrow(const std::string& path, const bool truncate) {
  std::ios::openmode mode = std::ios::binary;
  mode |= truncate ? std::ios::trunc : std::ios::app;

  std::ofstream out(path, mode);
  if (!out.is_open()) {
    throw std::runtime_error("Failed to create: " + path);
  }
  return out;
}

int32_t readBatchRunCount(std::istream& in) {
  int32_t n_runs = 0;
  readOrThrow(in, n_runs, "batch run count");
  return n_runs;
}

void writeBatchRunCount(std::ostream& out, const int32_t n_runs) {
  writeOrThrow(out, n_runs, "batch run count");
}

GroundTruth readGroundTruthRun(std::istream& in) {
  GroundTruth gt;
  int32_t run_id = 0;
  int32_t num_nodes = 0;
  readOrThrow(in, run_id, "run id");
  readOrThrow(in, num_nodes, "node count");

  gt.id = run_id;
  gt.nodes.reserve(static_cast<size_t>(num_nodes));

  for (int i = 0; i < num_nodes; ++i) {
    GroundTruthNode node;
    readOrThrow(in, node.s, "node.s");

    double p[3];
    in.read(reinterpret_cast<char*>(p), sizeof(p));
    if (!in) {
      throw std::runtime_error("Failed to read node position.");
    }

    double R_raw[9];
    in.read(reinterpret_cast<char*>(R_raw), sizeof(R_raw));
    if (!in) {
      throw std::runtime_error("Failed to read node rotation.");
    }

    double u[3];
    in.read(reinterpret_cast<char*>(u), sizeof(u));
    if (!in) {
      throw std::runtime_error("Failed to read node strain u.");
    }

    double v[3];
    in.read(reinterpret_cast<char*>(v), sizeof(v));
    if (!in) {
      throw std::runtime_error("Failed to read node strain v.");
    }

    const Eigen::Map<const Eigen::Matrix3d> R_mat(R_raw);
    node.pose = gtsam::Pose3(gtsam::Rot3(R_mat), gtsam::Point3(p[0], p[1], p[2]));
    node.strain << u[0], u[1], u[2], v[0], v[1], v[2];

    gt.nodes.push_back(node);
  }

  if (gt.nodes.empty()) {
    throw std::runtime_error("Invalid run: zero nodes.");
  }
  gt.total_length = gt.nodes.back().s;

  return gt;
}

ExperimentalRun readExperimentalRun(std::istream& in) {
  ExperimentalRun run;
  run.gt = readGroundTruthRun(in);

  int32_t has_tip_direction = 0;
  readOrThrow(in, has_tip_direction, "tip-direction flag");
  if (has_tip_direction != 0 && has_tip_direction != 1) {
    throw std::runtime_error("Invalid tip-direction flag " + std::to_string(has_tip_direction) +
                             " in run " + std::to_string(run.gt.id) +
                             " (is this a position-only file?).");
  }

  double d[3];
  in.read(reinterpret_cast<char*>(d), sizeof(d));
  if (!in) {
    throw std::runtime_error("Failed to read tip direction.");
  }

  if (has_tip_direction == 1) {
    const gtsam::Vector3 dir(d[0], d[1], d[2]);
    const double n = dir.norm();
    if (!dir.allFinite() || n < 1e-12) {
      throw std::runtime_error("Invalid tip direction in run " + std::to_string(run.gt.id) + ".");
    }
    run.has_tip_direction = true;
    run.tip_direction = dir / n;
  }

  return run;
}

void writeEstimatedRunHeader(std::ostream& out, 
                            const int32_t run_id, 
                            const int32_t num_nodes, 
                            const std::vector<int32_t>& active_indices) {
  writeOrThrow(out, run_id, "run id");
  writeOrThrow(out, num_nodes, "output node count");
  
  // Write the active measurement indices
  const int32_t n_active = static_cast<int32_t>(active_indices.size());
  writeOrThrow(out, n_active, "active indices count");
  for (const int32_t idx : active_indices) {
    writeOrThrow(out, idx, "active index");
  }
}

void writeEstimatedNode(std::ostream& out,
                        const double s,
                        const gtsam::Pose3& pose,
                        const gtsam::Vector6& strain) {
  writeOrThrow(out, s, "node.s");

  const gtsam::Point3 p = pose.translation();
  const double p_data[3] = {p.x(), p.y(), p.z()};
  out.write(reinterpret_cast<const char*>(p_data), sizeof(p_data));
  if (!out) {
    throw std::runtime_error("Failed to write node position.");
  }

  const gtsam::Matrix3 R = pose.rotation().matrix();
  out.write(reinterpret_cast<const char*>(R.data()), sizeof(double) * 9);
  if (!out) {
    throw std::runtime_error("Failed to write node rotation.");
  }

  out.write(reinterpret_cast<const char*>(strain.data()), sizeof(double) * 6);
  if (!out) {
    throw std::runtime_error("Failed to write node strain.");
  }
}

std::map<int, PerformanceEntry> readPerformanceFile(const std::string& path,
                                                    const bool key_by_measurements) {
  const std::ifstream exists(path, std::ios::binary);
  if (!exists.is_open()) {
    return {};
  }

  std::streamoff file_size = 0;
  {
    auto size_in = openInputBinaryOrThrow(path);
    size_in.seekg(0, std::ios::end);
    file_size = static_cast<std::streamoff>(size_in.tellg());
  }

  constexpr std::streamoff kPackedEntrySize =
      sizeof(int32_t) + static_cast<std::streamoff>(kPerformanceDoubles) * sizeof(double);
  constexpr std::streamoff kPaddedEntrySize =
      sizeof(int32_t) + sizeof(int32_t) + static_cast<std::streamoff>(kPerformanceDoubles) * sizeof(double);

  const bool looks_padded = (file_size > 0) && (file_size % kPaddedEntrySize == 0);
  const bool looks_packed = (file_size > 0) && (file_size % kPackedEntrySize == 0);

  std::optional<ParsedPerformance> padded;
  std::optional<ParsedPerformance> packed;

  if (looks_padded || (!looks_padded && !looks_packed)) {
    padded = parsePerformanceFile(path, /*has_padding=*/true, key_by_measurements);
  }
  if (looks_packed || (!looks_padded && !looks_packed)) {
    packed = parsePerformanceFile(path, /*has_padding=*/false, key_by_measurements);
  }

  if (padded && packed) {
    if (packed->plausibility_score > padded->plausibility_score) {
      return packed->entries;
    }
    if (padded->plausibility_score > packed->plausibility_score) {
      return padded->entries;
    }

    if (packed->entries.size() > padded->entries.size()) {
      return packed->entries;
    }
    if (padded->entries.size() > packed->entries.size()) {
      return padded->entries;
    }

    if (looks_packed && !looks_padded) {
      return packed->entries;
    }
    return padded->entries;
  }

  if (packed) {
    return packed->entries;
  }
  if (padded) {
    return padded->entries;
  }

  return {};
}

void writePerformanceFile(const std::string& path, const std::map<int, PerformanceEntry>& entries) {
  auto out = openOutputBinaryOrThrow(path, /*truncate=*/true);

  for (const auto& [_, entry] : entries) {
    writeOrThrow(out, entry.N_nodes, "PerformanceEntry.N_nodes");
    writeOrThrow(out, entry.N_measurements, "PerformanceEntry.N_measurements");

    const std::array<double, kPerformanceDoubles> vals = {
        entry.avg_pos_err,   entry.std_pos_err,   entry.max_pos_err,   entry.avg_rot_err,
        entry.std_rot_err,   entry.max_rot_err,   entry.avg_est_time,   entry.std_est_time,
        entry.avg_qry_time,  entry.std_qry_time,  entry.avg_total_time, entry.std_total_time,
        entry.avg_iters,     entry.std_iters,
    };

    out.write(reinterpret_cast<const char*>(vals.data()), sizeof(double) * vals.size());
    if (!out) {
      throw std::runtime_error("Failed to write PerformanceEntry values.");
    }
  }
}

void upsertPerformanceEntry(const std::string& path, const PerformanceEntry& entry) {
  auto entries = readPerformanceFile(path);
  entries[static_cast<int>(entry.N_nodes)] = entry;
  writePerformanceFile(path, entries);
}

void upsertPerformanceEntryByMeasurements(const std::string& path, const PerformanceEntry& entry) {
  // Read existing entries keyed by N_measurements so that runs with different
  // active_meas_indices (but the same fixed N_nodes) are stored as separate entries.
  auto entries = readPerformanceFile(path, /*key_by_measurements=*/true);
  entries[static_cast<int>(entry.N_measurements)] = entry;
  writePerformanceFile(path, entries);
}

} // namespace crest::batch
