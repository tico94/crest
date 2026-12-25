#pragma once

#include <gtsam/nonlinear/NonlinearFactor.h>
#if __has_include(<gtsam/nonlinear/NoiseModelFactorN.h>)
#include <gtsam/nonlinear/NoiseModelFactorN.h>  // GTSAM 4.3.0 moved NoiseModelFactorN here
#endif
#include <gtsam/geometry/Pose3.h>

namespace crest {

/**
 * @brief Position measurement factor on a node pose: e(g) = t(g) - p_tilde, with Jacobian [0 | R]
 *        in GTSAM's right perturbation (position factor of [Ticozzi2026, Sec. III-A.2]). The
 *        estimators attach it to the node nearest to the reading.
 */
class PoseTranslationFactor : public gtsam::NoiseModelFactor1<gtsam::Pose3> {

private:
    gtsam::Point3 measured_; // The 3D position measurement

public:
    typedef std::shared_ptr<PoseTranslationFactor> shared_ptr;

    PoseTranslationFactor(gtsam::Key key, 
                          const gtsam::Point3& measured, 
                          const gtsam::SharedNoiseModel& noiseModel)
        : gtsam::NoiseModelFactor1<gtsam::Pose3>(noiseModel, key), 
          measured_(measured) {}

    gtsam::Vector evaluateError(const gtsam::Pose3& pose, 
                                gtsam::Matrix* H = nullptr) const override {
        
        gtsam::Matrix H_trans;
        
        // The [0 | R] Jacobian is computed
        gtsam::Point3 trans = pose.translation(H ? &H_trans : nullptr);

        if (H) {
            *H = H_trans;
        }

        return trans - measured_;
    }
};

} // namespace crest