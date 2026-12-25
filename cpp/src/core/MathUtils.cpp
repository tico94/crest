#include "crest/core/MathUtils.h"

namespace crest {
// Define 12D types locally
using Vector12 = Eigen::Matrix<double, 12, 1>;
using Matrix12 = Eigen::Matrix<double, 12, 12>;
}

namespace crest {

gtsam::Matrix3 skew(const gtsam::Vector3& v) {
  gtsam::Matrix3 S;
  S <<  0.0,   -v(2),  v(1),
        v(2),   0.0,  -v(0),
       -v(1),   v(0),  0.0;
  return S;
}

gtsam::Matrix6 adjointMap(const gtsam::Vector6& xi) {
  const gtsam::Vector3 k = xi.head<3>();
  const gtsam::Vector3 p = xi.tail<3>();
  const gtsam::Matrix3 k_skew = skew(k);
  const gtsam::Matrix3 p_skew = skew(p);
  gtsam::Matrix6 ad = gtsam::Matrix6::Zero();
  ad.block<3,3>(0,0) = k_skew;   
  ad.block<3,3>(3,0) = p_skew;   
  ad.block<3,3>(3,3) = k_skew;   
  return ad;
}

gtsam::Matrix6 rightJacobianInvSE3(const gtsam::Vector6& xi) {
  const gtsam::Vector3 k = xi.head<3>();
  const double theta = k.norm();
  const gtsam::Matrix6 I6 = gtsam::Matrix6::Identity();
  
  if (theta < 1e-6) {
    const gtsam::Matrix6 ad = adjointMap(xi);
    const gtsam::Matrix6 ad2 = ad * ad;
    const gtsam::Matrix6 ad4 = ad2 * ad2;
    return I6 + 0.5 * ad + (1.0/12.0) * ad2 - (1.0/720.0) * ad4;
  }

  const gtsam::Vector6 xi_minus = -xi;
  const gtsam::Matrix6 ad_minus = adjointMap(xi_minus); 
  const gtsam::Matrix6 ad2 = ad_minus * ad_minus;
  const gtsam::Matrix6 ad3 = ad2 * ad_minus;
  const gtsam::Matrix6 ad4 = ad3 * ad_minus;

  const double theta2 = theta * theta;
  const double theta3 = theta2 * theta;
  const double theta4 = theta3 * theta;
  const double theta5 = theta4 * theta;
  const double s = std::sin(theta);
  const double c = std::cos(theta);

  const double a1 = (4.0 - theta * s - 4.0 * c) / (2.0 * theta2);
  const double a2 = (4.0 * theta - 5.0 * s + theta * c) / (2.0 * theta3);
  const double a3 = (2.0 - theta * s - 2.0 * c) / (2.0 * theta4);
  const double a4 = (2.0 * theta - 3.0 * s + theta * c) / (2.0 * theta5);

  const gtsam::Matrix6 JL_minus = I6 + a1 * ad_minus + a2 * ad2 + a3 * ad3 + a4 * ad4;
  return JL_minus.fullPivLu().solve(I6);
}

gtsam::Matrix6 rightJacobianSE3(const gtsam::Vector6& xi) {
  const gtsam::Vector3 k = xi.head<3>();
  const double theta = k.norm();
  const gtsam::Matrix6 I6 = gtsam::Matrix6::Identity();

  if (theta < 1e-6) {
    const gtsam::Matrix6 ad = adjointMap(xi);
    const gtsam::Matrix6 ad2 = ad * ad;
    const gtsam::Matrix6 ad4 = ad2 * ad2;
    return I6 - 0.5 * ad + (1.0/12.0) * ad2 + (1.0/720.0) * ad4;
  }
  
  const gtsam::Vector6 xi_minus = -xi;
  const gtsam::Matrix6 ad_minus = adjointMap(xi_minus);
  const gtsam::Matrix6 ad2 = ad_minus * ad_minus;
  const gtsam::Matrix6 ad3 = ad2 * ad_minus;
  const gtsam::Matrix6 ad4 = ad3 * ad_minus;
  
  const double theta2 = theta * theta;
  const double theta3 = theta2 * theta;
  const double theta4 = theta3 * theta;
  const double theta5 = theta4 * theta;
  const double s = std::sin(theta);
  const double c = std::cos(theta);
  
  const double a1 = (4.0 - theta * s - 4.0 * c) / (2.0 * theta2);
  const double a2 = (4.0 * theta - 5.0 * s + theta * c) / (2.0 * theta3);
  const double a3 = (2.0 - theta * s - 2.0 * c) / (2.0 * theta4);
  const double a4 = (2.0 * theta - 3.0 * s + theta * c) / (2.0 * theta5);
  
  return I6 + a1 * ad_minus + a2 * ad2 + a3 * ad3 + a4 * ad4;
}

// -----------------------------------------------------------------------------
// OPTIMIZED GP INTERPOLATOR
// -----------------------------------------------------------------------------

// Local Helpers (Internal use only)
static Matrix12 getPhi(double t) {
    Matrix12 Phi = Matrix12::Identity();
    Phi.block<6,6>(0,6) = gtsam::Matrix6::Identity() * t;
    return Phi;
}

static Matrix12 getQ(double t, const gtsam::Matrix6& Qc) {
    Matrix12 Q = Matrix12::Zero();
    double t2 = t*t;
    double t3 = t2*t;
    Q.block<6,6>(0,0) = (1.0/3.0) * t3 * Qc;
    Q.block<6,6>(0,6) = (0.5) * t2 * Qc;
    Q.block<6,6>(6,0) = (0.5) * t2 * Qc;
    Q.block<6,6>(6,6) = t * Qc;
    return Q;
}

GPSegmentInterpolator::GPSegmentInterpolator(double t1, double t2, 
                      const gtsam::Pose3& T1, const gtsam::Vector6& eps1,
                      const gtsam::Pose3& T2, const gtsam::Vector6& eps2,
                      const gtsam::Matrix6& Qc) 
    : t1_(t1), T1_(T1), Qc_(Qc) 
{
    using namespace gtsam;

    dt_ = t2 - t1;
    if (dt_ < 1e-9) dt_ = 1e-9; // Safety

    // 1. Setup State Vectors relative to T1
    // x1 = [0; eps1]
    x1_ << Vector6::Zero(), eps1;

    // x2 = [log(T1^-1 * T2); JrInv(xi2)*eps2]
    // psi = J_R^{-1}(xi) * eps is the correct derivative of the right-invariant
    // local variable xi = Log(T1^{-1} T(s)), consistent with the prior factor.
    Vector6 xi2 = T1.logmap(T2);
    Vector6 psi2 = rightJacobianInvSE3(xi2) * eps2;
    Vector12 x2; 
    x2 << xi2, psi2;

    // 2. Precompute "Bridge" Coefficients
    // alpha = Q(dt)^-1 * (x2 - Phi(dt)*x1)
    
    Matrix12 Phi_dt = getPhi(dt_);
    Matrix12 Q_dt   = getQ(dt_, Qc);
    
    Vector12 dx = x2 - Phi_dt * x1_;
    
    // Solve linear system ONCE per segment
    // Using LDLT or LLT is faster than FullPivLU for SPD Q
    alpha_ = Q_dt.ldlt().solve(dx);
}

std::pair<gtsam::Pose3, gtsam::Vector6> 
GPSegmentInterpolator::interpolate(double tau) const {
    using namespace gtsam;

    double dtau = tau - t1_;

    // 1. Compute time-varying matrices
    Matrix12 Phi_dtau = getPhi(dtau);
    Matrix12 Q_dtau = getQ(dtau, Qc_);
    
    // Phi(rem) transposed -> Phi(dt - dtau)^T
    double rem = dt_ - dtau;
    Matrix12 Phi_rem_T = Matrix12::Identity();
    Phi_rem_T.block<6,6>(6,0) = gtsam::Matrix6::Identity() * rem;

    // 2. Reconstruct state using precomputed alpha
    // x(tau) = Phi(dtau)*x1 + Q(dtau)*Phi(rem)^T * alpha
    // W = Q(dtau)*Phi(rem)^T
    Matrix12 W = Q_dtau * Phi_rem_T;
    Vector12 x_tau = Phi_dtau * x1_ + W * alpha_;

    // 3. Unpack and map back to manifold
    Vector6 xi_tau  = x_tau.head<6>();
    Vector6 psi_tau = x_tau.tail<6>();

    Pose3 T_tau = T1_.expmap(xi_tau);
    Vector6 eps_tau = rightJacobianSE3(xi_tau) * psi_tau;  // J_R(xi) * psi, inverse of J_R^{-1}

    return {T_tau, eps_tau};
}

// Wrapper for backward compatibility (stateless)
std::pair<gtsam::Pose3, gtsam::Vector6> interpolateGP(
    double t1, double t2, double tau, 
    const gtsam::Pose3& T1, const gtsam::Vector6& eps1,
    const gtsam::Pose3& T2, const gtsam::Vector6& eps2,
    const gtsam::Matrix6& Qc) {
    
    GPSegmentInterpolator interp(t1, t2, T1, eps1, T2, eps2, Qc);
    return interp.interpolate(tau);
}

} // namespace crest