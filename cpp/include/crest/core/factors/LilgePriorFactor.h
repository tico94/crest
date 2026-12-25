#pragma once

#include <gtsam/nonlinear/NonlinearFactor.h>
#if __has_include(<gtsam/nonlinear/NoiseModelFactorN.h>)
#include <gtsam/nonlinear/NoiseModelFactorN.h>  // GTSAM 4.3.0 moved NoiseModelFactorN here
#endif
#include <gtsam/geometry/Pose3.h>
#include <gtsam/base/Matrix.h>
#include <gtsam/base/Vector.h>

namespace crest {

/**
 * @brief Factor implementing the GP Prior (White Noise on Strain Rate) from Lilge et al. (2022).
 * Enforces the kinematic relationship between two consecutive nodes.
 *
 * Implemented error (12D, see evaluateError), the prior error of [Lilge2022, Eq. (28)] adapted to
 * GTSAM's right perturbation, with xi = Log(T_i^{-1} T_j) instead of ln(T_k T_{k-1}^{-1}):
 *   e_pose   = xi - h eps_i,
 *   e_strain = J_R^{-1}(xi) eps_j - eps_i.
 * The list under "Errors (12D)" below omits J_R^{-1} in e_strain. Covariance
 * Q_k = Q(h) of [Lilge2022, Eq. (22)], set by runLilgeEstimator. Jacobians: exact for eps_i and
 * eps_j; for the poses, the first-order approximation d(J_R^{-1}(xi) eps)/dxi ~ -ad_eps/2 adapted
 * from [Lilge2022, Eq. (49)].
 * * Convention (GTSAM/Body-Fixed):
 * The strain epsilon_i represents a constant twist applied in the body frame of i 
 * over the segment length h to reach pose j.
 * Kinematics: T_j = T_i * Exp(h * eps_i)
 * * Variables:
 * Key 1: Pose i (T_i)
 * Key 2: Strain i (eps_i)
 * Key 3: Pose j (T_j)
 * Key 4: Strain j (eps_j)
 * * Errors (12D):
 * e_pose   = Log(T_i^{-1} * T_j) - h * eps_i  (Deviation from kinematics)
 * e_strain = eps_j - eps_i                    (Deviation from constant strain)
 * References: [Lilge2022], [Anderson2015], [Barfoot2014], [Barfoot2024], [Sola2018] (entries: docs/citing.md).
 */
class LilgePriorFactor : public gtsam::NoiseModelFactor4<gtsam::Pose3, gtsam::Vector6, gtsam::Pose3, gtsam::Vector6> {

private:
    double h_; // Step size (Delta s)

public:
    using Base = gtsam::NoiseModelFactor4<gtsam::Pose3, gtsam::Vector6, gtsam::Pose3, gtsam::Vector6>;
    using shared_ptr = std::shared_ptr<LilgePriorFactor>;

    LilgePriorFactor(gtsam::Key key_pose_i, gtsam::Key key_strain_i, 
                     gtsam::Key key_pose_j, gtsam::Key key_strain_j,
                     double h, 
                     const gtsam::SharedNoiseModel& noiseModel);

    // FIXED: Uses gtsam::Matrix* for optional Jacobians to match your GTSAM version
    gtsam::Vector evaluateError(const gtsam::Pose3& pose_i, 
                                const gtsam::Vector6& strain_i,
                                const gtsam::Pose3& pose_j, 
                                const gtsam::Vector6& strain_j,
                                gtsam::Matrix* H1 = nullptr, // dE/dT_i
                                gtsam::Matrix* H2 = nullptr, // dE/deps_i
                                gtsam::Matrix* H3 = nullptr, // dE/dT_j
                                gtsam::Matrix* H4 = nullptr  // dE/deps_j
                                ) const override;
};

} // namespace crest