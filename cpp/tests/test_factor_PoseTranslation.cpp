/**
 * @file test_factor_PoseTranslation.cpp
 * @brief Unit tests for PoseTranslationFactor using GTSAM testing framework
 */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/Testable.h>
#include <gtsam/base/TestableAssertions.h>
#include <gtsam/base/numericalDerivative.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/factorTesting.h> // Contains EXPECT_CORRECT_FACTOR_JACOBIANS

// Include your new factor
#include "crest/core/factors/PoseTranslationFactor.h"

using namespace std;
using namespace gtsam;
using namespace crest;

// Define Keys for readability
using symbol_shorthand::X; 

/* ************************************************************************* */
TEST(PoseTranslationFactor, JacobianConsistency) {
    // -------------------------------------------------------------------------
    // 1. SETUP
    // -------------------------------------------------------------------------
    Key key_pose = X(1);
    
    // Measurement: Arbitrary 3D point
    Point3 measured_pos(1.0, 2.0, 3.0);
    
    // Noise model: Isotropic sigma 0.1
    auto noise = noiseModel::Isotropic::Sigma(3, 0.1);
    
    // Create Factor
    PoseTranslationFactor factor(key_pose, measured_pos, noise);

    // -------------------------------------------------------------------------
    // 2. LINEARIZATION POINT
    // -------------------------------------------------------------------------
    Values values;
    
    // Create a pose with significant rotation.
    // If rotation is Identity, the Jacobian is just [0 | I], which is trivial.
    // We want to verify the [0 | R] structure.
    Rot3 R = Rot3::Ypr(0.5, -0.4, 0.8); // Non-trivial rotation
    Point3 t(1.1, 1.9, 3.1);            // Close to measurement
    Pose3 pose_val(R, t);
    
    values.insert(key_pose, pose_val);

    // -------------------------------------------------------------------------
    // 3. VERIFY JACOBIANS
    // -------------------------------------------------------------------------
    // This checks the analytic Jacobian [0 | R] against the numerical perturbation.
    // Since geometric Jacobians are precise, we can use strict tolerances.
    EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-6, 1e-8);
}

/* ************************************************************************* */
TEST(PoseTranslationFactor, ErrorEvaluation) {
    // -------------------------------------------------------------------------
    // 1. SETUP
    // -------------------------------------------------------------------------
    Key key_pose = X(1);
    Point3 measured_pos(1.0, 2.0, 3.0);
    auto noise = noiseModel::Isotropic::Sigma(3, 1.0); // Std dev = 1.0 (no scaling)
    PoseTranslationFactor factor(key_pose, measured_pos, noise);

    // -------------------------------------------------------------------------
    // 2. EVALUATE
    // -------------------------------------------------------------------------
    // Case A: Perfect match (Rotation shouldn't matter)
    Pose3 p1(Rot3::Ypr(1.0, 0.0, 0.0), Point3(1.0, 2.0, 3.0));
    Vector error1 = factor.evaluateError(p1);
    EXPECT(assert_equal(Vector3(0,0,0), error1, 1e-9));

    // Case B: Offset by (0.1, 0.0, 0.0)
    // Error = Translation - Measure
    Pose3 p2(Rot3::Identity(), Point3(1.1, 2.0, 3.0));
    Vector error2 = factor.evaluateError(p2);
    EXPECT(assert_equal(Vector3(0.1, 0, 0), error2, 1e-9));
}

/* ************************************************************************* */
int main() {
    TestResult tr;
    return TestRegistry::runAllTests(tr);
}