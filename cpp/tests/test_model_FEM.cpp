/**
 * @file test_model_FEM.cpp
 * @brief Unit tests for FEM basis types in SoftRobotModel.
 *
 * Tests cover:
 *  1. DOF counting for all three FEM types and mixed fixed/active configs.
 *  2. Nodal interpolation: xi(s_k) == q_k when q has a 1 at node k.
 *  3. Partition of unity: sum of all shape functions = 1 at any s.
 *  4. Zero-strain Magnus: Omega ≈ [0 0 0 h 0 0] when q=0.
 *  5. Jacobian dimensions from computeStrainAndBasis().
 *  6. Jacobian finite-difference consistency for computeSegmentMagnus().
 */

#include <iostream>
#include <vector>
#include <cmath>
#include <cassert>
#include <string>

#include <gtsam/base/Vector.h>
#include <gtsam/base/Matrix.h>

#include "crest/core/SoftRobotModel.h"

using namespace crest;
using namespace gtsam;

// ---------------------------------------------------------------------------
// Tiny assertion helpers (print + abort on failure)
// ---------------------------------------------------------------------------
static int g_tests_run    = 0;
static int g_tests_failed = 0;

#define CHECK(cond, msg) do {                                             \
    ++g_tests_run;                                                        \
    if (!(cond)) {                                                        \
        ++g_tests_failed;                                                 \
        std::cerr << "  FAIL [" << __LINE__ << "] " << (msg) << "\n";    \
    }                                                                     \
} while(0)

#define CHECK_NEAR(a, b, tol, msg) CHECK(std::abs((a)-(b)) < (tol), \
    std::string(msg) + " | got " + std::to_string(a) + " vs " + std::to_string(b))

// ---------------------------------------------------------------------------
// Test 1: DOF counting
// ---------------------------------------------------------------------------
static void test_dof_counts() {
    std::cout << "\n[1] DOF counting\n";

    const double L = 0.5;
    const int    N = 5;   // num_nodes in this division

    // FEMLinear: n_ele for each dim → n_ele+1 DOFs; -1 → 0 DOFs
    // degrees = {3, 5, -1, 2, -1, -1}
    // expected DOFs: (3+1)+(5+1)+0+(2+1)+0+0 = 4+6+3 = 13
    {
        DivisionParams p;
        p.length      = L;
        p.num_nodes   = N;
        p.poly_degrees = {3, 5, -1, 2, -1, -1};
        SoftRobotModel m({p}, BasisType::FEMLinear);
        CHECK(m.getDOF() == 13,
              "FEMLinear DOF: expected 13, got " + std::to_string(m.getDOF()));
        std::cout << "  FEMLinear DOF = " << m.getDOF() << "  (expect 13)\n";
    }

    // FEMQuadratic: 2*n_ele+1 per active dim
    // degrees = {2, 3, -1, -1, -1, -1}
    // expected: (2*2+1)+(2*3+1) = 5+7 = 12
    {
        DivisionParams p;
        p.length      = L;
        p.num_nodes   = N;
        p.poly_degrees = {2, 3, -1, -1, -1, -1};
        SoftRobotModel m({p}, BasisType::FEMQuadratic);
        CHECK(m.getDOF() == 12,
              "FEMQuadratic DOF: expected 12, got " + std::to_string(m.getDOF()));
        std::cout << "  FEMQuadratic DOF = " << m.getDOF() << "  (expect 12)\n";
    }

    // FEMCubic: 3*n_ele+1 per active dim
    // degrees = {2, -1, -1, 1, -1, -1}
    // expected: (3*2+1)+(3*1+1) = 7+4 = 11
    {
        DivisionParams p;
        p.length      = L;
        p.num_nodes   = N;
        p.poly_degrees = {2, -1, -1, 1, -1, -1};
        SoftRobotModel m({p}, BasisType::FEMCubic);
        CHECK(m.getDOF() == 11,
              "FEMCubic DOF: expected 11, got " + std::to_string(m.getDOF()));
        std::cout << "  FEMCubic DOF = " << m.getDOF() << "  (expect 11)\n";
    }

    // All-active FEMLinear, uniform n_ele=4: 6*(4+1)=30
    {
        DivisionParams p;
        p.length      = L;
        p.num_nodes   = N;
        p.poly_degrees = {4, 4, 4, 4, 4, 4};
        SoftRobotModel m({p}, BasisType::FEMLinear);
        CHECK(m.getDOF() == 30,
              "FEMLinear uniform DOF: expected 30, got " + std::to_string(m.getDOF()));
        std::cout << "  FEMLinear uniform(4) DOF = " << m.getDOF() << "  (expect 30)\n";
    }
}

// ---------------------------------------------------------------------------
// Test 2: Nodal interpolation — xi_m(s_node_k) == q_k for active dimension m
// ---------------------------------------------------------------------------
template<BasisType BT>
static void test_nodal_interpolation(const std::string& name) {
    std::cout << "\n[2] Nodal interpolation — " << name << "\n";

    const double L   = 1.0;
    const int    N   = 10;
    const int    n_ele = 4;  // 4 elements along the division

    // Activate only component 1 (u_y bending), rest fixed
    DivisionParams p;
    p.length      = L;
    p.num_nodes   = N;
    p.poly_degrees = {-1, n_ele, -1, -1, -1, -1};
    SoftRobotModel m({p}, BT);

    int dof_per_dim;
    if (BT == BasisType::FEMLinear)     dof_per_dim = n_ele + 1;
    else if (BT == BasisType::FEMQuadratic) dof_per_dim = 2 * n_ele + 1;
    else                                dof_per_dim = 3 * n_ele + 1;  // cubic

    CHECK(m.getDOF() == dof_per_dim, name + " DOF count");

    // Build node positions for this FEM mesh
    // For linear: n_ele+1 nodes at s = k*L/n_ele
    // For quadratic: 2*n_ele+1 nodes at s = k*L/(2*n_ele)
    // For cubic: 3*n_ele+1 nodes at s = k*L/(3*n_ele)
    int order = (BT == BasisType::FEMLinear) ? 1 :
                (BT == BasisType::FEMQuadratic) ? 2 : 3;
    int num_mesh_nodes = order * n_ele + 1;
    double mesh_ds = L / (order * n_ele);

    for (int k = 0; k < dof_per_dim; ++k) {
        // q with a 1 only at node k (for dim 1)
        Vector q = Vector::Zero(dof_per_dim);
        q(k) = 1.0;

        double s_k = k * mesh_ds;

        // xi_1(s_k) should equal 1 exactly, all others 0
        Vector6 xi = m.computeStrain(s_k, q);

        // Component 1: should be 1+xi_star(1)=1+0=1 → deviation from xi_star = 1
        double xi1_at_node = xi(1) - 0.0;   // xi_star(1) = 0
        CHECK_NEAR(xi1_at_node, 1.0, 1e-9,
                   name + " xi_1(s_" + std::to_string(k) + ") == 1");

        // Check at a different node: should be 0
        for (int j = 0; j < std::min(num_mesh_nodes, 5); ++j) {
            if (j == k) continue;
            double s_j = j * mesh_ds;
            Vector6 xi_j = m.computeStrain(s_j, q);
            CHECK_NEAR(xi_j(1) - 0.0, 0.0, 1e-9,
                       name + " xi_1(s_" + std::to_string(j) + ") == 0 when q_" +
                       std::to_string(k) + "=1");
        }
    }
    std::cout << "  Passed nodal interpolation checks for " << dof_per_dim << " nodes\n";
}

// ---------------------------------------------------------------------------
// Test 3: Partition of unity
// ---------------------------------------------------------------------------
template<BasisType BT>
static void test_partition_of_unity(const std::string& name) {
    std::cout << "\n[3] Partition of unity — " << name << "\n";

    const double L   = 0.8;
    const int    n_ele = 5;

    // Activate all 6 dims with the same n_ele
    DivisionParams p;
    p.length      = L;
    p.num_nodes   = 6;
    p.poly_degrees = {n_ele, n_ele, n_ele, n_ele, n_ele, n_ele};
    SoftRobotModel m({p}, BT);

    int dof_per_dim;
    if (BT == BasisType::FEMLinear)     dof_per_dim = n_ele + 1;
    else if (BT == BasisType::FEMQuadratic) dof_per_dim = 2 * n_ele + 1;
    else                                dof_per_dim = 3 * n_ele + 1;

    // q = [1, 1, 1, ..., 1] → each xi_i = sum_k phi_k * 1 + xi_star_i
    // For partition of unity: sum phi_k = 1, so xi_i should be 1 + xi_star_i
    Vector q = Vector::Ones(m.getDOF());

    for (int i = 0; i < 20; ++i) {
        double s = i * L / 19.0;
        Vector6 xi = m.computeStrain(s, q);

        // xi_star = [0 0 0 0 0 1], so expected xi = [1 1 1 1 1 2]
        for (int d = 0; d < 6; ++d) {
            double xi_star_d = (d == 5) ? 1.0 : 0.0;
            CHECK_NEAR(xi(d), 1.0 + xi_star_d, 1e-9,
                       name + " POU at s=" + std::to_string(s) + " dim " + std::to_string(d));
        }
    }
    std::cout << "  Passed partition-of-unity checks\n";
}

// ---------------------------------------------------------------------------
// Test 4: Zero-strain Magnus check — same as test_model.cpp for polynomial types
// ---------------------------------------------------------------------------
template<BasisType BT>
static void test_zero_strain_magnus(const std::string& name) {
    std::cout << "\n[4] Zero-strain Magnus — " << name << "\n";

    const double L    = 0.3531;  // realistic TDCR length
    const int    n_nodes = 5;
    const int    n_ele   = 4;

    DivisionParams p;
    p.length      = L;
    p.num_nodes   = n_nodes;
    p.poly_degrees = {n_ele, n_ele, n_ele, n_ele, n_ele, n_ele};
    SoftRobotModel m({p}, BT);

    Vector q_zero = Vector::Zero(m.getDOF());

    // Check every segment
    bool all_ok = true;
    for (int seg = 0; seg < m.getNumNodes() - 1; ++seg) {
        double h = m.getNodes()[seg+1] - m.getNodes()[seg];
        Vector6 Om = m.computeSegmentMagnus(seg, q_zero);

        // xi_star = [0,0,0,0,0,1] (v_z=1 inextensible straight rod)
        // → Omega ≈ [0, 0, 0, 0, 0, h]  (at index 5)
        for (int d = 0; d < 6; ++d) {
            double expected = (d == 5) ? h : 0.0;
            if (std::abs(Om(d) - expected) > 1e-9) {
                std::cerr << "  " << name << " seg " << seg << " dim " << d
                          << ": got " << Om(d) << " expected " << expected << "\n";
                all_ok = false;
                ++g_tests_failed;
            }
            ++g_tests_run;
        }
    }
    if (all_ok) std::cout << "  All segments passed zero-strain Magnus check\n";
}

// ---------------------------------------------------------------------------
// Test 5: Jacobian dimensions from computeStrainAndBasis
// ---------------------------------------------------------------------------
template<BasisType BT>
static void test_jacobian_dims(const std::string& name) {
    std::cout << "\n[5] Jacobian dimensions — " << name << "\n";

    const double L   = 1.0;
    const int    n_ele = 3;

    DivisionParams p;
    p.length      = L;
    p.num_nodes   = 4;
    p.poly_degrees = {n_ele, n_ele, -1, n_ele, -1, -1};
    SoftRobotModel m({p}, BT);

    Vector q = Vector::Zero(m.getDOF());
    auto [xi, Phi] = m.computeStrainAndBasis(0.5 * L, q);

    CHECK(xi.size()  == 6,            name + " xi size");
    CHECK(Phi.rows() == 6,            name + " Phi rows");
    CHECK(Phi.cols() == m.getDOF(),   name + " Phi cols == DOF");
    std::cout << "  Phi is 6x" << Phi.cols() << "  (DOF=" << m.getDOF() << ")\n";
}

// ---------------------------------------------------------------------------
// Test 6: Finite-difference Jacobian consistency for computeSegmentMagnus
// ---------------------------------------------------------------------------
template<BasisType BT>
static void test_fd_jacobian(const std::string& name) {
    std::cout << "\n[6] FD Jacobian consistency — " << name << "\n";

    const double L   = 0.25;
    const int    n_ele = 3;

    DivisionParams p;
    p.length      = L;
    p.num_nodes   = 3;
    p.poly_degrees = {n_ele, n_ele, -1, n_ele, -1, -1};
    SoftRobotModel m({p}, BT);

    int dof = m.getDOF();
    Vector q0 = Vector::Zero(dof);
    // Give non-trivial values to each DOF
    for (int i = 0; i < dof; ++i) q0(i) = 0.05 * (i + 1);

    int seg = 0;  // only one segment (num_nodes=3 → 2 segments; use seg 0)

    // Analytic Jacobian
    Matrix H_analytic;
    Vector6 Om0 = m.computeSegmentMagnus(seg, q0, &H_analytic);

    // Finite-difference Jacobian
    const double eps = 1e-6;
    Matrix H_fd(6, dof);
    for (int j = 0; j < dof; ++j) {
        Vector q_plus  = q0;  q_plus(j)  += eps;
        Vector q_minus = q0;  q_minus(j) -= eps;
        Vector6 Om_p = m.computeSegmentMagnus(seg, q_plus);
        Vector6 Om_m = m.computeSegmentMagnus(seg, q_minus);
        H_fd.col(j) = (Om_p - Om_m) / (2.0 * eps);
    }

    double max_err = (H_analytic - H_fd).cwiseAbs().maxCoeff();
    CHECK(max_err < 1e-5,
          name + " max |H_analytic - H_fd| = " + std::to_string(max_err) + " (expect < 1e-5)");
    std::cout << "  max |H_analytic - H_fd| = " << max_err << "  (expect < 1e-5)\n";
}

// ---------------------------------------------------------------------------
// main
// ---------------------------------------------------------------------------
int main() {
    std::cout << "=== SoftRobotModel FEM Basis Tests ===" << std::endl;

    test_dof_counts();

    test_nodal_interpolation<BasisType::FEMLinear>    ("FEMLinear");
    test_nodal_interpolation<BasisType::FEMQuadratic> ("FEMQuadratic");
    test_nodal_interpolation<BasisType::FEMCubic>     ("FEMCubic");

    test_partition_of_unity<BasisType::FEMLinear>    ("FEMLinear");
    test_partition_of_unity<BasisType::FEMQuadratic> ("FEMQuadratic");
    test_partition_of_unity<BasisType::FEMCubic>     ("FEMCubic");

    test_zero_strain_magnus<BasisType::FEMLinear>    ("FEMLinear");
    test_zero_strain_magnus<BasisType::FEMQuadratic> ("FEMQuadratic");
    test_zero_strain_magnus<BasisType::FEMCubic>     ("FEMCubic");

    test_jacobian_dims<BasisType::FEMLinear>    ("FEMLinear");
    test_jacobian_dims<BasisType::FEMQuadratic> ("FEMQuadratic");
    test_jacobian_dims<BasisType::FEMCubic>     ("FEMCubic");

    test_fd_jacobian<BasisType::FEMLinear>    ("FEMLinear");
    test_fd_jacobian<BasisType::FEMQuadratic> ("FEMQuadratic");
    test_fd_jacobian<BasisType::FEMCubic>     ("FEMCubic");

    std::cout << "\n=== Results: " << (g_tests_run - g_tests_failed)
              << " / " << g_tests_run << " tests passed ===\n";

    return (g_tests_failed == 0) ? 0 : 1;
}
