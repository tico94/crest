#pragma once
/**
 * @file Association.h
 * @brief How each estimator attaches measurements to its node grid, and the validator of
 *        measurement requests.
 *
 * The rules restate those of the estimators and must stay identical to them:
 * - proposed method (runMagnusEstimator): node arclengths as accumulated by SoftRobotModel (the
 *   last node of a division is set to its end); positions at the nearest node, ties to the lower
 *   index; strains at their exact arclength (MagnusStrainFactor, no node);
 * - baseline (runLilgeEstimator): nodes s_i = i * ds, ds = L / (n - 1); positions and strains at
 *   node std::round(s / ds) (ties away from zero), dropped if outside the grid;
 * - poses, both methods: node floor(s / ds + 0.5) with ds = L / (n - 1), computed by the caller
 *   (crest_estimate, node indices of the published results for S1 and S2).
 * The validator reports every position or pose (both methods) and every strain reading (baseline
 * only) farther than 1e-9 m from the node it is attached to, naming the node of each method.
 */

#include <cstdint>
#include <string>
#include <vector>

#include "crest/io/MeasurementSetIO.h"

namespace crest::synth {

enum class Method { Proposed, Baseline };

const char* toString(Method m);

/// Node arclengths of the proposed method for a run of length L, n nodes, and `divisions` equal
/// divisions (SoftRobotModel); throws if (n - 1) is not divisible by `divisions`.
std::vector<double> proposedNodes(double L, int32_t n, int32_t divisions = 1);

/// Node arclengths of the baseline, i * (L / (n - 1)).
std::vector<double> baselineNodes(double L, int32_t n);

/// Node index of a pose measurement, floor(s / ds + 0.5) with ds = L / (n - 1).
int32_t poseNodeIndex(double s, double L, int32_t n);

/// Node index used by `method` for a measurement of type `type` at s; -1 for a strain reading of
/// the proposed method (no node) and for a measurement the baseline drops (outside the grid).
int32_t associatedNode(Method method, io::MeasurementType type, double s, double L, int32_t n,
                       int32_t divisions = 1);

/// One validator warning.
struct AssociationWarning {
  int32_t run_id{0};
  size_t measurement{0};       ///< index in the run's measurement list
  io::MeasurementType type{io::MeasurementType::Position};
  double s{0.0};
  int32_t node_proposed{-1};   ///< -1: not attached to a node (proposed strain)
  int32_t node_baseline{-1};   ///< -1: dropped
  double offset{0.0};          ///< |s - s_node| for the validated method (m)
  std::string message;
};

/// Validate a measurement set for `method` with n nodes; returns the warnings (empty if every
/// measurement lies on its node within 1e-9 m).
std::vector<AssociationWarning> validateAssociation(const io::MeasurementSet& set, Method method, int32_t n,
                                                    int32_t divisions = 1);

}  // namespace crest::synth
