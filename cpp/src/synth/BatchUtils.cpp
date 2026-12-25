#include "crest/synth/BatchUtils.h"

#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>
#include <string>

namespace crest::batch {

GroundTruthNode getSampleAt(const GroundTruth& gt, const double s_target, const double tolerance) {
  if (gt.nodes.empty()) {
    throw std::runtime_error("GT lookup failed: empty GroundTruth.");
  }

  const auto it = std::min_element(
      gt.nodes.begin(), gt.nodes.end(), [s_target](const auto& a, const auto& b) {
        return std::abs(a.s - s_target) < std::abs(b.s - s_target);
      });

  const double diff = std::abs(it->s - s_target);
  if (diff > tolerance) {
    if (std::abs(s_target - gt.total_length) <= 10.0 * tolerance) {
      return gt.nodes.back();
    }
    throw std::runtime_error("GT lookup failed: s=" + std::to_string(s_target));
  }

  return *it;
}

double tipDirectionError(const gtsam::Rot3& R_est, const gtsam::Vector3& d_gt) {
  const gtsam::Vector3 t_est = R_est.matrix().col(2);
  // atan2 form stays accurate for both small and near-pi angles.
  return std::atan2(t_est.cross(d_gt).norm(), t_est.dot(d_gt));
}

/**
 * @brief Perturb a 6D pose with additive Gaussian noise on the tangent space.
 * @param pose Mean pose
 * @param sigmas Standard deviation for each dimension
 * @param gen Shared random number generator
 */
gtsam::Pose3 perturbPose(const gtsam::Pose3& pose, const gtsam::Vector6& sigmas, std::mt19937& gen) {
  std::normal_distribution<double> dist(0.0, 1.0);
  
  gtsam::Vector6 noise;
  for (int i = 0; i < 6; ++i) {
    noise(i) = dist(gen) * sigmas(i);
  }
  return pose.expmap(noise);
}

} // namespace crest::batch
