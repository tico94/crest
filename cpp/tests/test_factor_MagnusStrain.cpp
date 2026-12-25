/**
 * @file test_factor_MagnusStrain.cpp
 * @brief Unit tests for MagnusStrainFactor using GTSAM testing framework
 */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/Testable.h>
#include <gtsam/base/TestableAssertions.h>
#include <gtsam/base/numericalDerivative.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/factorTesting.h> 

#include "crest/core/SoftRobotModel.h"
#include "crest/core/factors/MagnusStrainFactor.h"

using namespace std;
using namespace gtsam;
using namespace crest;

using symbol_shorthand::Q; 

/* ************************************************************************* */
TEST(MagnusStrainFactor, JacobianConsistency) {
    // -------------------------------------------------------------------------
    // 1. SETUP MODEL
    // -------------------------------------------------------------------------
    std::vector<double> Xs = {0.0, 1.0};
    
    // std::vector<int> degrees = {1, -1, -1, 0, 2, -1}; 
    // BasisType basis_type = BasisType::Legendre; 

    std::vector<int> degrees = {8, 8, 8, 8, 8, 8}; 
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
    Key key_q = Q(0);
    double s_meas = 0.75; 
    
    Vector6 xi_meas;
    xi_meas << 0.1, 0.0, 0.0, 1.05, 0.2, 0.0;
    
    auto noise = noiseModel::Isotropic::Sigma(6, 0.001);
    
    MagnusStrainFactor factor(key_q, model, s_meas, xi_meas, noise);

    // -------------------------------------------------------------------------
    // 3. DEFINE LINEARIZATION POINT
    // -------------------------------------------------------------------------
    Values values;
    
    int dof = model->getDOF();
    Vector q_val = Vector::Zero(dof);
    for(int i=0; i<dof; ++i) q_val(i) = 0.1 * (i + 1);
    
    values.insert(key_q, q_val);

    // -------------------------------------------------------------------------
    // 4. VERIFY JACOBIANS
    // -------------------------------------------------------------------------
    EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-6, 1e-6);
}

/* ************************************************************************* */
int main() {
    TestResult tr;
    return TestRegistry::runAllTests(tr);
}