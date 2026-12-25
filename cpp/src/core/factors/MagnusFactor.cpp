#include "crest/core/factors/MagnusFactor.h"
#include "crest/core/MathUtils.h"

#include <iostream>
#include <stdexcept>

namespace crest {

MagnusFactor::MagnusFactor(gtsam::Key key_pose_a,
                           gtsam::Key key_pose_ap1,
                           gtsam::Key key_q,
                           std::shared_ptr<SoftRobotModel> model,
                           int segment_idx,
                           const gtsam::SharedNoiseModel& noiseModel)
  : Base(noiseModel, key_pose_a, key_pose_ap1, key_q),
    model_(std::move(model)),
    segment_idx_(segment_idx) {}

gtsam::Vector6 MagnusFactor::errorOnly(const gtsam::Pose3& g_a,
                                      const gtsam::Pose3& g_ap1,
                                      const gtsam::Vector& q) const {
  if (!model_) throw std::runtime_error("MagnusFactor: model_ is null.");
  
  // DYNAMIC CHECK: Ensure q matches the model's current DOF
  if (q.size() != model_->getDOF()) {
    throw std::runtime_error("MagnusFactor: q.size() mismatch with SoftRobotModel DOF.");
  }

  // 1) Omega(q)
  gtsam::Vector6 Omega = model_->computeSegmentMagnus(segment_idx_, q, nullptr);

  // 2) Z = Exp(Omega)
  const gtsam::Pose3 Z = gtsam::Pose3::Expmap(Omega);

  // 3) R = inv(g_a) * g_{a+1}  (between)
  const gtsam::Pose3 R = g_a.between(g_ap1);

  // 4) delta = inv(Z) * R = Z^{-1} R
  const gtsam::Pose3 delta = Z.between(R);

  // 5) r = log(delta)^\vee
  return gtsam::Pose3::Logmap(delta);
}

gtsam::Vector MagnusFactor::evaluateError(const gtsam::Pose3& g_a,
                                          const gtsam::Pose3& g_ap1,
                                          const gtsam::Vector& q,
                                          gtsam::Matrix* Hga,
                                          gtsam::Matrix* Hgap1,
                                          gtsam::Matrix* Hq) const {

  if (!model_) throw std::runtime_error("MagnusFactor: model_ is null.");
  
  // DYNAMIC CHECK
  if (q.size() != model_->getDOF()) {
    throw std::runtime_error("MagnusFactor: q.size() mismatch with SoftRobotModel DOF.");
  }

  // 1) Omega and dOmega/dq
  gtsam::Matrix dOmegadq;
  gtsam::Vector6 Omega = model_->computeSegmentMagnus(segment_idx_, q, (Hq ? &dOmegadq : nullptr));

  // 2) Z = Exp(Omega)
  const gtsam::Pose3 Z = gtsam::Pose3::Expmap(Omega);

  // 3) R = inv(g_a) * g_{a+1}
  const gtsam::Pose3 R = g_a.between(g_ap1);

  // 4) delta = inv(Z) * R
  const gtsam::Pose3 delta = Z.between(R);

  // 5) eta = log(delta)
  const gtsam::Vector6 eta = gtsam::Pose3::Logmap(delta);

  // Jr_inv(eta)
  const gtsam::Matrix6 Jr_inv = rightJacobianInvSE3(eta);

  // Residual
  const gtsam::Vector6 r = eta;

  if (Hga || Hgap1 || Hq) {
    // ---------- Pose Jacobians ----------
    if (Hga) {
      const gtsam::Matrix6 Ad_Rinv = R.inverse().AdjointMap();
      *Hga = - Jr_inv * Ad_Rinv;
    }
    if (Hgap1) {
      *Hgap1 = Jr_inv;
    }

    // ---------- Strain Jacobian ----------
    if (Hq) {
      const gtsam::Matrix6 Ad_deltainv = delta.inverse().AdjointMap();
      const gtsam::Matrix6 J_R_Omega = rightJacobianSE3(Omega);

      // VERIFY: The Jacobian returned by the model must match 6 x CurrentDOF
      if (dOmegadq.rows() != 6 || dOmegadq.cols() != model_->getDOF()) {
        throw std::runtime_error("MagnusFactor: dOmegadq size mismatch with model DOF.");
      }

      *Hq = - Jr_inv * (Ad_deltainv * (J_R_Omega * dOmegadq));
    }
  }

  return r;
}

void MagnusFactor::print(const std::string& s, const gtsam::KeyFormatter& keyFormatter) const {
  std::cout << s << "MagnusFactor("
            << "ga=" << keyFormatter(this->key1()) << ", "
            << "gap1=" << keyFormatter(this->key2()) << ", "
            << "q=" << keyFormatter(this->key3()) << ", "
            << "segment_idx=" << segment_idx_ << ", "
            << "model_dof=" << (model_ ? model_->getDOF() : 0) << ")\n";
  if (this->noiseModel_) this->noiseModel_->print("  noise model: ");
}

bool MagnusFactor::equals(const gtsam::NonlinearFactor& other, double tol) const {
  const auto* e = dynamic_cast<const MagnusFactor*>(&other);
  if (!e) return false;
  return Base::equals(other, tol) && (segment_idx_ == e->segment_idx_);
}

} // namespace crest