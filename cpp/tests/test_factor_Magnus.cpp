/**
 * @file test_factor_Magnus.cpp
 * @brief Unit tests for MagnusFactor using GTSAM testing framework
 */

#include <iostream>
#include <string>
#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/Testable.h>
#include <gtsam/base/TestableAssertions.h>
#include <gtsam/base/numericalDerivative.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/factorTesting.h>

#include "crest/core/SoftRobotModel.h"
#include "crest/core/factors/MagnusFactor.h"

using namespace std;
using namespace gtsam;
using namespace crest;

// Define Keys for readability
using symbol_shorthand::X; // Poses
using symbol_shorthand::Q; // Strain coefficients

/* ************************************************************************* */
TEST(MagnusFactor, JacobianConsistency) {
    // -------------------------------------------------------------------------
    // 1. SETUP MODEL
    // -------------------------------------------------------------------------
    std::vector<double> Xs = {0.0, 1.0};
    
    // std::vector<int> degrees = {-1, 1, 0, -1, -1, -1}; 
    std::vector<int> degrees = {8, 8, 8, 4, 4, 4}; 
    BasisType basis_type = BasisType::BSpline;

    // --- FIX: Wrap in DivisionParams ---
    DivisionParams div;
    div.length = Xs.back();
    div.num_nodes = Xs.size();
    div.poly_degrees = degrees;
    
    auto model = std::make_shared<SoftRobotModel>(std::vector<DivisionParams>{div}, basis_type);
    
    // -------------------------------------------------------------------------
    // 2. SETUP FACTOR
    // -------------------------------------------------------------------------
    Key key_pose_i = X(0);
    Key key_pose_j = X(1);
    Key key_q      = Q(0);
    int segment_idx = 0;
    auto noise = noiseModel::Isotropic::Sigma(6, 0.01);
    
    MagnusFactor factor(key_pose_i, key_pose_j, key_q, model, segment_idx, noise);

    // -------------------------------------------------------------------------
    // 3. DEFINE LINEARIZATION POINT
    // -------------------------------------------------------------------------
    Values values;
    
    // A. Pose i 
    Pose3 pose_i(Rot3::Ypr(0.1, 0.2, 0.3), Point3(0.5, 0.0, 0.0));
    values.insert(key_pose_i, pose_i);

    // B. Q (Arbitrary coefficients)
    int dof = model->getDOF();
    Vector q_val = Vector::Zero(dof);
    for(int i=0; i<dof; ++i) q_val(i) = 0.1 * (i + 1);
    values.insert(key_q, q_val);

    // C. Pose j 
    Vector6 Omega = model->computeSegmentMagnus(segment_idx, q_val);
    Pose3 pose_j_exact = pose_i.compose(Pose3::Expmap(Omega));
    
    // Perturb it slightly 
    Pose3 pose_j_perturbed = pose_j_exact.compose(Pose3::Expmap((Vector(6) << 0.01, -0.01, 0.005, 0.01, 0, 0).finished()));
    values.insert(key_pose_j, pose_j_perturbed);

    // -------------------------------------------------------------------------
    // 4. VERIFY JACOBIANS
    // -------------------------------------------------------------------------
    EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-6, 1e-5);
}

/* ************************************************************************* */
// Macro-free helper: build linearisation point for a given model and return Values.
static Values makeFEMValues(const std::shared_ptr<SoftRobotModel>& model,
                            Key key_pose_i, Key key_pose_j, Key key_q) {
    Values values;
    Pose3 pose_i(Rot3::Ypr(0.1, 0.2, 0.3), Point3(0.5, 0.0, 0.0));
    values.insert(key_pose_i, pose_i);

    int dof = model->getDOF();
    Vector q_val = Vector::Zero(dof);
    for (int i = 0; i < dof; ++i) q_val(i) = 0.02 * (i + 1);
    values.insert(key_q, q_val);

    Vector6 Omega = model->computeSegmentMagnus(0, q_val);
    Pose3 pose_j_exact = pose_i.compose(Pose3::Expmap(Omega));
    Pose3 pose_j = pose_j_exact.compose(
        Pose3::Expmap((Vector(6) << 0.01, -0.01, 0.005, 0.01, 0, 0).finished()));
    values.insert(key_pose_j, pose_j);
    return values;
}

/* ************************************************************************* */
TEST(MagnusFactor, FEMLinear_JacobianConsistency) {
    DivisionParams div;
    div.length       = 1.0;
    div.num_nodes    = 2;
    div.poly_degrees = {5, 5, 3, 3, 3, 3};
    auto model = std::make_shared<SoftRobotModel>(
        std::vector<DivisionParams>{div}, BasisType::FEMLinear);

    Key key_pose_i = X(0), key_pose_j = X(1), key_q = Q(0);
    auto noise = noiseModel::Isotropic::Sigma(6, 0.01);
    MagnusFactor factor(key_pose_i, key_pose_j, key_q, model, 0, noise);

    Values values = makeFEMValues(model, key_pose_i, key_pose_j, key_q);
    EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-6, 1e-5);
}

TEST(MagnusFactor, FEMQuadratic_JacobianConsistency) {
    DivisionParams div;
    div.length       = 1.0;
    div.num_nodes    = 2;
    div.poly_degrees = {5, 5, 3, 3, 3, 3};
    auto model = std::make_shared<SoftRobotModel>(
        std::vector<DivisionParams>{div}, BasisType::FEMQuadratic);

    Key key_pose_i = X(0), key_pose_j = X(1), key_q = Q(0);
    auto noise = noiseModel::Isotropic::Sigma(6, 0.01);
    MagnusFactor factor(key_pose_i, key_pose_j, key_q, model, 0, noise);

    Values values = makeFEMValues(model, key_pose_i, key_pose_j, key_q);
    EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-6, 1e-5);
}

TEST(MagnusFactor, FEMCubic_JacobianConsistency) {
    DivisionParams div;
    div.length       = 1.0;
    div.num_nodes    = 2;
    div.poly_degrees = {5, 5, 3, 3, 3, 3};
    auto model = std::make_shared<SoftRobotModel>(
        std::vector<DivisionParams>{div}, BasisType::FEMCubic);

    Key key_pose_i = X(0), key_pose_j = X(1), key_q = Q(0);
    auto noise = noiseModel::Isotropic::Sigma(6, 0.01);
    MagnusFactor factor(key_pose_i, key_pose_j, key_q, model, 0, noise);

    Values values = makeFEMValues(model, key_pose_i, key_pose_j, key_q);
    EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-6, 1e-5);
}

/* ************************************************************************* */
int main() {
    TestResult tr;
    return TestRegistry::runAllTests(tr);
}