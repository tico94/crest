#pragma once

#include <gtsam/nonlinear/NonlinearFactor.h>
#if __has_include(<gtsam/nonlinear/NoiseModelFactorN.h>)
#include <gtsam/nonlinear/NoiseModelFactorN.h>  // GTSAM 4.3.0 moved NoiseModelFactorN here
#endif
#include <gtsam/base/Matrix.h>
#include <gtsam/base/Vector.h>
#include "crest/core/SoftRobotModel.h"
#include <memory> // For std::shared_ptr

namespace crest {

/**
 * @brief Strain measurement factor on q at the exact arclength s of the reading:
 *        e(q) = Phi_xi(s) q + xi* - xi_tilde [Ticozzi2026, Eqs. (11), (12)], Jacobian Phi_xi(s).
 *        Strain ordering [k; p], angular first.
 * References: [Ticozzi2026], [Mathew2025], [Mathew2026], [Magnus1954], [Sola2018] (entries: docs/citing.md).
 */
class MagnusStrainFactor : public gtsam::NoiseModelFactor1<gtsam::Vector> {

private:
    std::shared_ptr<SoftRobotModel> model_;
    double s_;                   // Arclength location of the sensor
    gtsam::Vector6 measured_xi_; // Measured [k; p]

public:
    typedef gtsam::NoiseModelFactor1<gtsam::Vector> Base;
    typedef std::shared_ptr<MagnusStrainFactor> shared_ptr;

    /**
     * @param key_q        Key for the global shape coefficients q
     * @param model        Pointer to SoftRobotModel
     * @param s            Arclength coordinate
     * @param measured_xi  The 6D measurement [k_x, k_y, k_z, p_x, p_y, p_z] (angular first)
     * @param noiseModel   Noise model (e.g. isotropic sigma)
     */
    MagnusStrainFactor(gtsam::Key key_q, 
                       std::shared_ptr<SoftRobotModel> model,
                       double s,
                       const gtsam::Vector6& measured_xi,
                       const gtsam::SharedNoiseModel& noiseModel)
        : Base(noiseModel, key_q), 
          model_(model), 
          s_(s), 
          measured_xi_(measured_xi) {}

    /// @brief Residual Phi_xi(s) q + xi* - xi_tilde [Ticozzi2026, Eq. (11)]; H = Phi_xi(s).
    gtsam::Vector evaluateError(const gtsam::Vector& q, 
                                gtsam::Matrix* H = nullptr) const override {
        
        // 1. Call the model function
        // Returns pair { Vector6 xi, Matrix Phi }
        std::pair<gtsam::Vector6, gtsam::Matrix> prediction = model_->computeStrainAndBasis(s_, q);

        // 2. Assign Jacobian if requested
        if (H) {
            *H = prediction.second;
        }

        // 3. Return Residual: (Predicted - Measured)
        return prediction.first - measured_xi_;
    }
};

} // namespace crest