#include "crest/core/factors/LilgePriorFactor.h"
#include "crest/core/MathUtils.h" 

namespace crest {

LilgePriorFactor::LilgePriorFactor(gtsam::Key key_pose_i, gtsam::Key key_strain_i, 
                                   gtsam::Key key_pose_j, gtsam::Key key_strain_j,
                                   double h, 
                                   const gtsam::SharedNoiseModel& noiseModel)
    : Base(noiseModel, key_pose_i, key_strain_i, key_pose_j, key_strain_j), h_(h) {}

gtsam::Vector LilgePriorFactor::evaluateError(const gtsam::Pose3& pose_i, 
                                              const gtsam::Vector6& strain_i,
                                              const gtsam::Pose3& pose_j, 
                                              const gtsam::Vector6& strain_j,
                                              gtsam::Matrix* H1, 
                                              gtsam::Matrix* H2,
                                              gtsam::Matrix* H3, 
                                              gtsam::Matrix* H4) const {

    // 1. Calculate Relative Pose R = T_i^{-1} * T_j
    gtsam::Pose3 R = pose_i.between(pose_j);
    
    // 2. Logmap to get tangent vector xi = Log(R)
    gtsam::Vector6 xi = gtsam::Pose3::Logmap(R);
    
    // Compute J_inv = Jr^{-1}(xi)
    gtsam::Matrix6 J_inv = rightJacobianInvSE3(xi);

    // 3. Pose Error: xi - h * eps_i
    gtsam::Vector6 e_pose = xi - h_ * strain_i;

    // 4. Exact Strain Error: Jr^{-1}(xi) * eps_j - eps_i
    gtsam::Vector6 e_strain = J_inv * strain_j - strain_i;

    // Combine into 12D error vector
    gtsam::Vector12 error;
    error << e_pose, e_strain;

    // --- Jacobians ---
    if (H1 || H2 || H3 || H4) {
        
        // Compute adjoint of strain_j for the approximation term
        gtsam::Matrix6 ad_strain_j = adjointMap(strain_j);

        // H1: dError / dPose_i
        if (H1) {
            *H1 = gtsam::Matrix::Zero(12, 6);
            gtsam::Matrix6 Ad_R_inv = R.inverse().AdjointMap();
            gtsam::Matrix6 J_inv_Ad = J_inv * Ad_R_inv;
            
            H1->block<6,6>(0,0) = -J_inv_Ad;
            
            // ANALYTICAL APPROXIMATION (Paper Eq. 49 adapted to Right-Invariant):
            // The paper uses a first-order approx: d(J_inv * eps)/dxi ~ -0.5 * ad_eps
            // Combined with chain rule dxi/dTi = -J_inv * Ad_R_inv
            // Result: +0.5 * ad_strain_j * J_inv * Ad_R_inv
            H1->block<6,6>(6,0) = 0.5 * ad_strain_j * J_inv_Ad;
        }

        // H2: dError / dStrain_i
        if (H2) {
            *H2 = gtsam::Matrix::Zero(12, 6);
            H2->block<6,6>(0,0) = -h_ * gtsam::Matrix6::Identity();
            H2->block<6,6>(6,0) = -1.0 * gtsam::Matrix6::Identity();
        }

        // H3: dError / dPose_j
        if (H3) {
            *H3 = gtsam::Matrix::Zero(12, 6);
            
            H3->block<6,6>(0,0) = J_inv;
            
            // ANALYTICAL APPROXIMATION (Paper Eq. 49 adapted to Right-Invariant):
            // d(J_inv * eps)/dxi ~ -0.5 * ad_eps
            // Combined with chain rule dxi/dTj = J_inv
            // Result: -0.5 * ad_strain_j * J_inv
            H3->block<6,6>(6,0) = -0.5 * ad_strain_j * J_inv;
        }

        // H4: dError / dStrain_j
        if (H4) {
            *H4 = gtsam::Matrix::Zero(12, 6);
            // This term remains exact
            H4->block<6,6>(6,0) = J_inv;
        }
    }

    return error;
}

} // namespace crest