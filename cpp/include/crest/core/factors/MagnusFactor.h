#pragma once

#include <memory>

#include <gtsam/nonlinear/NonlinearFactor.h>
#if __has_include(<gtsam/nonlinear/NoiseModelFactorN.h>)
#include <gtsam/nonlinear/NoiseModelFactorN.h>  // GTSAM 4.3.0 moved NoiseModelFactorN here
#endif
#include <gtsam/geometry/Pose3.h>
#include <gtsam/base/Matrix.h>
#include <gtsam/base/Vector.h>

#include "crest/core/SoftRobotModel.h"

namespace crest {

/**
 * @brief Magnus factor between consecutive node poses g_a, g_{a+1} and the strain coefficients q:
 *        e = Log(Exp(Omega_a(q))^{-1} g_a^{-1} g_{a+1}) [Ticozzi2026, Eqs. (9), (10)], with Omega
 *        from SoftRobotModel::computeSegmentMagnus [Ticozzi2026, Eq. (8)].
 *
 * Analytic Jacobians with the right perturbations of GTSAM (eta = e, delta = Exp(-Omega) R,
 * R = g_a^{-1} g_{a+1}): de/dg_a = -J_R^{-1}(eta) Ad_{R^{-1}}, de/dg_{a+1} = J_R^{-1}(eta),
 * de/dq = -J_R^{-1}(eta) Ad_{delta^{-1}} J_R(Omega) dOmega/dq ([Ticozzi2026, Sec. III-B];
 * Lie-group perturbations as in [Sola2018]; dOmega/dq as in [Mathew2026]).
 * The key order is (g_a, g_{a+1}, q); segment_idx is the index a of the segment in the model.
 * References: [Ticozzi2026], [Mathew2025], [Mathew2026], [Magnus1954], [Sola2018] (entries: docs/citing.md).
 */
class MagnusFactor : public gtsam::NoiseModelFactor3<gtsam::Pose3, gtsam::Pose3, gtsam::Vector> {
public:
  using Base = gtsam::NoiseModelFactor3<gtsam::Pose3, gtsam::Pose3, gtsam::Vector>;
  using shared_ptr = std::shared_ptr<MagnusFactor>;

  // REMOVED: static constexpr int kQDim = ESTBACKEND_Q_DIM;
  /// @throws std::runtime_error at evaluation if model is null or q.size() != model->getDOF().

  MagnusFactor(gtsam::Key key_pose_a,
               gtsam::Key key_pose_ap1,
               gtsam::Key key_q,
               std::shared_ptr<SoftRobotModel> model,
               int segment_idx,
               const gtsam::SharedNoiseModel& noiseModel);

  gtsam::Vector evaluateError(const gtsam::Pose3& g_a,
                              const gtsam::Pose3& g_ap1,
                              const gtsam::Vector& q,
                              gtsam::Matrix* Hga = nullptr,
                              gtsam::Matrix* Hgap1 = nullptr,
                              gtsam::Matrix* Hq = nullptr) const override;

  void print(const std::string& s = "",
             const gtsam::KeyFormatter& keyFormatter = gtsam::DefaultKeyFormatter) const override;

  bool equals(const gtsam::NonlinearFactor& other, double tol = 1e-9) const override;

private:
  std::shared_ptr<SoftRobotModel> model_;
  int segment_idx_;

  gtsam::Vector6 errorOnly(const gtsam::Pose3& g_a,
                           const gtsam::Pose3& g_ap1,
                           const gtsam::Vector& q) const;
};

} // namespace crest