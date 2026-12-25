#pragma once
/**
 * @file MathUtils.h
 * @brief SE(3) utilities in the [angular; linear] ordering of crest and GTSAM, and the Gaussian
 *        process interpolation of the baseline (estimation core).
 *
 * Citation keys: docs/citing.md.
 * References: [Lilge2022], [Anderson2015], [Barfoot2014], [Barfoot2024], [Sola2018] (entries: docs/citing.md).
 */

#include <cmath>
#include <utility>
#include <gtsam/base/Matrix.h>
#include <gtsam/base/Vector.h>
#include <gtsam/geometry/Pose3.h>

namespace crest {

/// @brief Skew-symmetric matrix v^ with v^ w = v x w.
gtsam::Matrix3 skew(const gtsam::Vector3& v);

/// @brief Adjoint action of se(3) on itself, ad_xi = [k^ 0; p^ k^] for xi = [k; p], so that
///        ad_xi eta = [xi, eta] [Ticozzi2026, Eq. (8)] (angular block first, as GTSAM's
///        Pose3::adjointMap).
gtsam::Matrix6 adjointMap(const gtsam::Vector6& xi);

/// @brief Inverse right Jacobian of SE(3), J_R^{-1}(xi), as the LU inverse of the closed-form left
///        Jacobian evaluated at -xi (J_R(xi) = J_L(-xi); closed form of the SE(3) Jacobian as in
///        [Barfoot2024], referenced by [Lilge2022, Eq. (27)]). For |k| < 1e-6 a series
///        I + ad/2 + ad^2/12 - ad^4/720 is used. Near the threshold both branches lose accuracy
///        (compared with gtsam::Pose3::ExpmapDerivative: about 2.5e-4 just above 1e-6 rad by
///        cancellation, 2e-10 at 1e-3 rad); this concerns segments that rotate by about 1e-6 to
///        1e-3 rad, and its effect on the results of [Ticozzi2026] is below their printed precision.
gtsam::Matrix6 rightJacobianInvSE3(const gtsam::Vector6& xi);

/// @brief Right Jacobian of SE(3), J_R(xi) = J_L(-xi), closed form; for |k| < 1e-6 the series
///        I - ad/2 + ad^2/12 + ad^4/720 is used (the coefficients are those of the inverse Jacobian
///        with alternated signs, not those of J_R, so the branch is accurate to about 1e-7 at the
///        threshold); see rightJacobianInvSE3 for the accuracy near the threshold.
gtsam::Matrix6 rightJacobianSE3(const gtsam::Vector6& xi);

/// @brief Single query of the GP interpolation; equivalent to constructing a
///        GPSegmentInterpolator and calling interpolate(tau) once.
std::pair<gtsam::Pose3, gtsam::Vector6> interpolateGP(
    double t1, double t2, double tau, 
    const gtsam::Pose3& T1, const gtsam::Vector6& eps1,
    const gtsam::Pose3& T2, const gtsam::Vector6& eps2,
    const gtsam::Matrix6& Qc);

// --- NEW OPTIMIZED CLASS ---
/**
 * @brief Gaussian-process interpolation of the baseline's state between two estimated nodes.
 *
 * Prior: white noise on the second derivative of the local pose variable, with transition
 * Phi(dt) = [I, dt I; 0, I] and covariance Q(dt) = [dt^3 Qc/3, dt^2 Qc/2; dt^2 Qc/2, dt Qc]
 * [Lilge2022, Eqs. (18), (21), (22)]; query by the standard GP interpolation of a Markovian state
 * [Lilge2022, Sec. 2.2.8], [Barfoot2014], [Anderson2015]:
 * x(tau) = Phi(tau - t1) x1 + Q(tau - t1) Phi(t2 - tau)^T Q(t2 - t1)^{-1} (x2 - Phi(t2 - t1) x1).
 * Local variable relative to T1, adapted to GTSAM's right perturbation: xi = Log(T1^{-1} T(s)),
 * x = [xi; J_R^{-1}(xi) eps], so x1 = [0; eps1]; the query returns T1 Exp(xi(tau)) and
 * eps(tau) = J_R(xi(tau)) psi(tau). [Lilge2022, Eqs. (17), (26), (27)] use the left convention
 * xi = ln(T(s) T(s_k)^{-1}) and the left Jacobian.
 * The constructor factors Q(t2 - t1) once (LDLT); each query costs a few 12x12 products.
 */
class GPSegmentInterpolator {
public:
    GPSegmentInterpolator() = default;

    /**
     * @brief Precompute the segment terms from the node states (T1, eps1) at t1 and (T2, eps2) at
     *        t2 and the power-spectral density Qc ([angular; linear] ordering). A segment shorter
     *        than 1e-9 is treated as 1e-9 long.
     */
    GPSegmentInterpolator(double t1, double t2, 
                          const gtsam::Pose3& T1, const gtsam::Vector6& eps1,
                          const gtsam::Pose3& T2, const gtsam::Vector6& eps2,
                          const gtsam::Matrix6& Qc);

    /// @brief Pose and strain at arclength tau in [t1, t2] (endpoints reproduce the node states).
    std::pair<gtsam::Pose3, gtsam::Vector6> interpolate(double tau) const;

private:
    double t1_;
    double dt_;
    gtsam::Pose3 T1_;
    gtsam::Matrix6 Qc_;
    
    // Precomputed state at t1 (xi1 is always 0 in local frame, so this holds just eps1)
    Eigen::Matrix<double, 12, 1> x1_;
    
    // Precomputed "Mixing Vector" alpha = Q(dt)^-1 * (x2 - Phi(dt)*x1)
    Eigen::Matrix<double, 12, 1> alpha_;
};

} // namespace crest