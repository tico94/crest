#pragma once
/**
 * @file MagnusBatchEstimator.h
 * @brief Proposed estimator: factor graph with Magnus factors on GVS strain coefficients, solved by
 *        two Levenberg-Marquardt passes [Ticozzi2026, Secs. III-A, III-B] (estimation core).
 *        Implemented with GTSAM [GTSAM] (factor graphs: [Dellaert2017]).
 * References: [Ticozzi2026], [Dellaert2017], [GTSAM] (entries: docs/citing.md).
 */

#include "crest/io/BatchTypes.h"

#include <array>
#include <memory>
#include <vector>

#include <gtsam/nonlinear/Values.h>
#include <gtsam/geometry/Point3.h> 

#include "crest/core/SoftRobotModel.h"

namespace crest::batch {

/// Estimate (keys X(0..N) of type Pose3 and Q(0) of type Vector), wall-clock time of the whole
/// function body in ms (the caller adds the time to build the SoftRobotModel), and the sum of the
/// LM iterations of both passes.
struct SolverResult {
  gtsam::Values values;
  double duration_ms{0.0};
  double iterations{0.0};
};

/**
 * @brief Batch MAP estimate of the node poses g_0..g_N and the strain coefficients q
 *        [Ticozzi2026, Eqs. (6), (17), (18)].
 *
 * Graph: X(0) constrained to the identity [Ticozzi2026, Eqs. (13), (15)]; prior q ~ N(0, Sigma_q)
 * with sigma of coefficient j equal to mode_sigmas of the component that owns it
 * [Ticozzi2026, Eqs. (14), (16)]; Magnus factors between consecutive nodes with diagonal sigmas
 * magnus_sigmas [Ticozzi2026, Eqs. (9), (10)]; pose measurements as PriorFactor<Pose3> on their node
 * index; strain measurements as MagnusStrainFactor at their exact arclength [Ticozzi2026, Eq. (11)];
 * position measurements as PoseTranslationFactor on the nearest node (ties to the lower index).
 * Initial values: q = 0 and the straight rod. Pass 1 (coarse): Magnus sigmas multiplied by 1e4,
 * relative error tolerance 1e-4; pass 2 (fine): nominal sigmas, tolerance 1e-9, warm start from
 * pass 1. Other LM parameters are GTSAM defaults; the linear solver is MULTIFRONTAL_QR in both
 * passes, or GTSAM's default Cholesky when built with CREST_PUBLISHED_SETUP.
 * @param robot_model strain model (bases, divisions, nodes) of the run; not null.
 * @param measurements pose, strain, and position measurements with their noise models.
 * @param divisions must be the divisions used to build robot_model (DOF layout of the q prior).
 * @param mode_sigmas prior standard deviation of the coefficients of each strain component,
 *        [k_x, k_y, k_z, p_x, p_y, p_z] [Ticozzi2026, Eqs. (14), (16)].
 * @param magnus_sigmas standard deviations of the six components of each Magnus factor
 *        [Ticozzi2026, Eqs. (9), (10)].
 * @return the estimate, the solve time, and the summed iterations of both passes.
 * @throws std::runtime_error for a null model or a DOF layout that does not match the model.
 */
SolverResult runMagnusEstimator(const std::shared_ptr<SoftRobotModel>& robot_model,
                               const MeasurementSet& measurements,
                               const std::vector<DivisionParams>& divisions,
                               const std::array<double, 6>& mode_sigmas,
                               const std::array<double, 6>& magnus_sigmas);

/**
 * @brief Dense pose and strain queries along the estimate: pose g_i Exp(Omega) with the two-point
 *        Gauss-Legendre Magnus approximation over [s_i, s] [Ticozzi2026, Eqs. (7), (8)], strain from
 *        the model. Stateful: queries must be non-decreasing in s (use a new sampler for a second
 *        pass). Keeps references to result and to the model's node vector.
 */
class MagnusTrajectorySampler {
public:
  struct Sample {
    gtsam::Pose3 pose;
    gtsam::Vector6 strain;
  };

  MagnusTrajectorySampler(const gtsam::Values& result, std::shared_ptr<SoftRobotModel> robot_model);
  Sample sample(double s_query);

private:
  const gtsam::Values& result_;
  std::shared_ptr<SoftRobotModel> robot_model_;
  gtsam::Vector q_opt_;
  const std::vector<double>& s_est_;
  int num_nodes_{0};
  int segment_index_{0};
};

} // namespace crest::batch