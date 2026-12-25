#pragma once
/**
 * @file BatchUtils.h
 * @brief Ground-truth lookup, measurement noise of the published results, and the tip-direction error.
 *        The noise helpers reproduce the synthesis of the published results exactly; their output depends on the
 *        standard library and, for perturbPoint3, on the compiler's argument evaluation order.
 */

#include <random>  // std::mt19937, std::normal_distribution

#include "crest/io/BatchTypes.h"

namespace crest::batch {

/// Nearest GT sample to s_target; throws if farther than tolerance, except within 10 tolerance of
/// the total length, where the last sample is returned.
GroundTruthNode getSampleAt(const GroundTruth& gt, double s_target, double tolerance = 1e-4);

/**
 * @brief Orientation error [rad] of an estimated frame against a direction-only
 *        ground truth: the angle between the estimated backbone tangent R_est*e3
 *        and d_gt.
 *
 * This is the direction-only counterpart of the geodesic error used in the
 * batch examples, angle(R_est^T R_gt): it equals the smallest geodesic error
 * over all R_gt whose tangent R_gt*e3 is d_gt, so the unmeasured roll about the
 * tip axis is not penalised.
 */
double tipDirectionError(const gtsam::Rot3& R_est, const gtsam::Vector3& d_gt);

/// Right perturbation pose.expmap(n), n_i = N(0,1) draw times sigmas(i), six draws in order
/// [angular; linear] from one std::normal_distribution constructed per call.
gtsam::Pose3 perturbPose(const gtsam::Pose3& pose, const gtsam::Vector6& sigmas, std::mt19937& gen);

/**
 * @brief Perturb a 6D vector with additive Gaussian noise.
 * @param vec Mean vector
 * @param sigmas Standard deviation for each dimension
 * @param gen Shared random number generator
 */
inline gtsam::Vector6 perturbVector(const gtsam::Vector6& vec, const gtsam::Vector6& sigmas, std::mt19937& gen) {
    std::normal_distribution<double> d(0.0, 1.0);
    
    gtsam::Vector6 noise;
    for (int i = 0; i < 6; ++i) {
        noise(i) = d(gen) * sigmas(i);
    }
    return vec + noise;
}

/**
 * @brief Perturb a 3D point with additive Gaussian noise. The three draws are arguments of one
 *        constructor call, so their assignment to x, y, z is unspecified by the C++ standard.
 * @param p Mean point
 * @param sigma Standard deviation for the noise
 * @param gen Shared random number generator
 */
inline gtsam::Point3 perturbPoint3(const gtsam::Point3& p, double sigma, std::mt19937& gen) {
    std::normal_distribution<double> d(0.0, 1.0);
    return gtsam::Point3(p.x() + d(gen) * sigma, 
                         p.y() + d(gen) * sigma, 
                         p.z() + d(gen) * sigma);
}

} // namespace crest::batch
