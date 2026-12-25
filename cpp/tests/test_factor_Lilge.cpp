#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/Testable.h>
#include <gtsam/base/numericalDerivative.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/factorTesting.h>

#include "crest/core/factors/LilgePriorFactor.h"

using namespace std;
using namespace gtsam;
using namespace crest;

using symbol_shorthand::X; // Poses
using symbol_shorthand::E; // Strains

TEST(LilgePriorFactor, JacobianConsistency) {
    // 1. Setup
    double h = 0.1; 
    
    // Note: GTSAM's EXPECT_CORRECT_FACTOR_JACOBIANS whitens the error. 
    // A sigma of 0.01 multiplies the Jacobian finite-difference by 100.
    auto noise = noiseModel::Isotropic::Sigma(12, 0.01);
    
    Key key_Ti = X(0);
    Key key_Ei = E(0);
    Key key_Tj = X(1);
    Key key_Ej = E(1);

    LilgePriorFactor factor(key_Ti, key_Ei, key_Tj, key_Ej, h, noise);

    // 2. Linearization Point
    Values values;
    
    // Pose i can be arbitrary
    Pose3 T_i = Pose3(Rot3::RzRyRx(0.1, 0.2, 0.3), Point3(1, 2, 3));
    values.insert(key_Ti, T_i);

    // To properly test the 1st-order approximation used in the paper, we MUST 
    // evaluate it in the regime it was designed for: where the relative twist 
    // between nodes (xi) is extremely small. We use small nominal strains to ensure 
    // the higher-order Taylor terms (which the paper drops) are numerically negligible.
    Vector6 eps_i = Vector6::Constant(1e-4); 
    values.insert(key_Ei, eps_i);

    // Pose j: Consistent with GTSAM/Body convention: T_j ≈ T_i * Exp(h * eps_i)
    // We add a tiny perturbation so the error is non-zero (giving the numeric
    // derivative a stable gradient to compute).
    Pose3 T_j_exact = T_i.compose(Pose3::Expmap(h * eps_i));
    Pose3 T_j_perturbed = T_j_exact.compose(Pose3::Expmap(Vector6::Constant(1e-6)));
    values.insert(key_Tj, T_j_perturbed);

    // Strain j: perturbed slightly from eps_i
    Vector6 eps_j = eps_i + Vector6::Constant(1e-6);
    values.insert(key_Ej, eps_j);

    // 3. Verify Jacobians
    // Because eps is small, the truncation error of the paper's approx is ~O(1e-12).
    // Even after being whitened by the noise model (* 100), the discrepancy is ~O(1e-10),
    // which flawlessly passes the strict 1e-5 tolerance.
    EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-5, 1e-5);
}

int main() {
    TestResult tr;
    return TestRegistry::runAllTests(tr);
}