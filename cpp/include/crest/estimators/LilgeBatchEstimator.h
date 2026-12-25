#pragma once
/**
 * @file LilgeBatchEstimator.h
 * @brief Baseline estimator: continuum-robot state estimation by GP regression on SE(3)
 *        [Lilge2022], implemented as a GTSAM factor graph (estimation core).
 * References: [Lilge2022], [Anderson2015], [Barfoot2014], [Barfoot2024], [Sola2018] (entries: docs/citing.md).
 */

#include "crest/io/BatchTypes.h"

#include <vector>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/base/Matrix.h>
#include <gtsam/geometry/Point3.h> 

#include "crest/core/MathUtils.h" 

namespace crest::batch {

/// Estimate (keys X(i) Pose3 and E(i) Vector6 for i = 0..n-1), time in ms, LM iterations, node
/// arclengths, and Qc (for LilgeTrajectorySampler).
struct LilgeEstimatorResult {
  gtsam::Values values;
  double duration_ms{0.0};
  double iterations{0.0};
  std::vector<double> s_est;
  gtsam::Matrix6 Qc;
};

/**
 * @brief Batch MAP estimate of node poses and strains on the uniform grid s_i = i L/(n-1).
 *
 * Graph: X(0) constrained to the identity; pose measurements on their node index; strain
 * measurements as PriorFactor<Vector6> on E(round(s/ds)) and positions as PoseTranslationFactor on
 * X(round(s/ds)) (measurements whose index falls outside the grid are dropped);
 * LilgePriorFactor between consecutive nodes with covariance Q(h) [Lilge2022, Eqs. (22), (24)];
 * no prior on the tip strain. Initial values: straight rod, E(i) = xi*. One LM pass with the given
 * relative error tolerance (all published programs pass 1e-9) and GTSAM defaults otherwise.
 * @param num_nodes number n of estimation nodes.
 * @param total_length backbone length L (m).
 * @param measurements pose, strain, and position measurements with their noise models.
 * @param Qc_diag diagonal of the power-spectral density, [angular; linear] ordering
 *        (value of the published results: (1000, 1000, 1000, 1, 1, 1)).
 * @param relative_error_tol relative error tolerance of the LM pass.
 * @return the estimate, the solve time, the iterations, the node arclengths, and Qc.
 */
LilgeEstimatorResult runLilgeEstimator(const int num_nodes,
                                       const double total_length,
                                       const MeasurementSet& measurements,
                                       const gtsam::Vector6& Qc_diag,
                                       const double relative_error_tol = 1e-5);

/**
 * @brief Dense queries of the baseline estimate by GP interpolation (GPSegmentInterpolator).
 *        Call ensureSegment(s) before interpolate(s); queries must be non-decreasing in s.
 */
class LilgeTrajectorySampler {
public:
  struct Sample {
    gtsam::Pose3 pose;
    gtsam::Vector6 strain;
  };

  LilgeTrajectorySampler(const gtsam::Values& result,
                         std::vector<double> s_est,
                         gtsam::Matrix6 Qc);

  void ensureSegment(double s_query);
  Sample interpolate(double s_query) const;

private:
  const gtsam::Values& result_;
  std::vector<double> s_est_;
  gtsam::Matrix6 Qc_;
  
  mutable int segment_index_{0};
  mutable bool initialized_{false};
  mutable crest::GPSegmentInterpolator gp_segment_;
};

} // namespace crest::batch