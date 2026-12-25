#pragma once
/**
 * @file BatchTypes.h
 * @brief Data types of the batch programs: ground truth, experimental runs, measurement sets, and
 *        performance entries.
 */

#include <cstdint>
#include <vector>

#include <gtsam/base/Vector.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/NoiseModel.h>

namespace crest::batch {

struct GroundTruthNode {
  double s{0.0};
  gtsam::Pose3 pose{};
  gtsam::Vector6 strain{gtsam::Vector6::Zero()};
};

struct GroundTruth {
  int32_t id{0};
  std::vector<GroundTruthNode> nodes{};
  double total_length{0.0};
};

// Experimental run: measured node positions (stored in gt.nodes, with dummy
// rotations/strains) plus an optional tip-direction ground truth.
struct ExperimentalRun {
  GroundTruth gt{};
  bool has_tip_direction{false};
  // Unit tip-axis direction (proximal -> distal) in the base frame, i.e. the
  // same frame as the node positions. Zero when has_tip_direction is false.
  gtsam::Vector3 tip_direction{gtsam::Vector3::Zero()};
};

// --- Measurements ---

struct PoseMeasurement {
  int node_index{0};
  gtsam::Pose3 pose{};
  gtsam::SharedNoiseModel noise{};
};

struct StrainMeasurement {
    double s{0.0};
    gtsam::Vector6 strain{gtsam::Vector6::Zero()};
    gtsam::SharedNoiseModel noise{};
};

struct PositionMeasurement {
    double s{0.0};
    gtsam::Point3 position{};
    gtsam::SharedNoiseModel noise{};
};

// Unified container for all measurement types
/// Measurements of one run. Poses carry a node index; strains and positions carry their arclength
/// and are associated with the node grid by each estimator.
struct MeasurementSet {
    std::vector<PoseMeasurement> poses;
    std::vector<StrainMeasurement> strains;
    std::vector<PositionMeasurement> positions;
};

// --- Performance ---

struct PerformanceEntry {
  int32_t N_nodes{0};
  int32_t N_measurements{0};

  // Position Error (m)
  double avg_pos_err{0.0};
  double std_pos_err{0.0};
  double max_pos_err{0.0};

  // Rotation Error (rad)
  double avg_rot_err{0.0};
  double std_rot_err{0.0};
  double max_rot_err{0.0};

  // Timing (ms)
  double avg_est_time{0.0};
  double std_est_time{0.0};
  double avg_qry_time{0.0};
  double std_qry_time{0.0};
  double avg_total_time{0.0};
  double std_total_time{0.0};

  // Iterations
  double avg_iters{0.0};
  double std_iters{0.0};
};

} // namespace crest::batch