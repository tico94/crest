/**
 * @file test_core.cpp
 * @brief Unit tests of the estimation core.
 *
 * Covered: DOF counts of all six strain bases and their agreement with the DOF counting of
 * runMagnusEstimator; MagnusFactor and MagnusStrainFactor Jacobians for every basis
 * (the factor tests cover B-spline and FEM only); finite-difference check of dOmega/dq of
 * computeSegmentMagnus for every basis; zero-strain Magnus twist [0,0,0,0,0,h]; partition of
 * unity and nodal interpolation; GPSegmentInterpolator endpoint consistency; both trajectory
 * samplers at node arclengths; two small model and factor-graph examples with assertions.
 */
#include <cmath>
#include <memory>
#include <vector>

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/TestableAssertions.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/factorTesting.h>

#include "crest/core/MathUtils.h"
#include "crest/core/SoftRobotModel.h"
#include "crest/core/factors/MagnusFactor.h"
#include "crest/core/factors/MagnusStrainFactor.h"
#include "crest/estimators/LilgeBatchEstimator.h"
#include "crest/estimators/MagnusBatchEstimator.h"

using namespace gtsam;
using namespace crest;
using symbol_shorthand::Q;
using symbol_shorthand::X;

namespace {

struct BasisCase {
  BasisType type;
  std::vector<int> ints;  // DivisionParams::poly_degrees
  int expected_dof;       // from the table of docs/bases.md
  const char* name;
};

// One configuration per basis with at least one fixed component, and the paper's M1, M2, M3.
const std::vector<BasisCase>& basisCases() {
  static const std::vector<BasisCase> cases = {
      {BasisType::Monomial, {4, 4, 3, 0, 1, 1}, 19, "Monomial (M1)"},
      {BasisType::Monomial, {2, -1, 0, -1, -1, 1}, 3 + 0 + 1 + 0 + 0 + 2, "Monomial, fixed components"},
      {BasisType::Legendre, {4, 4, 3, 0, 1, 1}, 19, "Legendre"},
      {BasisType::Legendre, {-1, 1, 0, -1, -1, -1}, 3, "Legendre, model example"},
      {BasisType::BSpline, {8, 10, 5, -1, -1, -1}, 23, "BSpline (M3)"},
      {BasisType::BSpline, {4, 0, 6, 0, 0, 5}, 4 + 6 + 5, "BSpline, fixed components"},
      {BasisType::FEMLinear, {5, 5, 5, 5, 5, 5}, 36, "FEMLinear (M2)"},
      {BasisType::FEMLinear, {2, 0, 3, -1, 0, 1}, 3 + 4 + 2, "FEMLinear, fixed components"},
      {BasisType::FEMQuadratic, {4, 4, 1, 0, 1, 1}, 9 + 9 + 3 + 0 + 3 + 3, "FEMQuadratic"},
      {BasisType::FEMCubic, {3, 3, 1, 0, 1, 1}, 10 + 10 + 4 + 0 + 4 + 4, "FEMCubic"},
  };
  return cases;
}

std::shared_ptr<SoftRobotModel> makeModel(BasisType type, const std::vector<int>& ints,
                                          double length = 0.4, int num_nodes = 11) {
  DivisionParams div;
  div.length = length;
  div.num_nodes = num_nodes;
  div.poly_degrees = ints;
  return std::make_shared<SoftRobotModel>(std::vector<DivisionParams>{div}, type);
}

Vector testCoefficients(int dof, double scale) {
  Vector q(dof);
  for (int i = 0; i < dof; ++i) q(i) = scale * std::sin(1.0 + 0.7 * i);
  return q;
}

}  // namespace

/* ------------------------------------------------------------------------------------------ */
TEST(SoftRobotModel, DOFCountsAllBases) {
  for (const auto& c : basisCases()) {
    const auto model = makeModel(c.type, c.ints);
    EXPECT_LONGS_EQUAL(c.expected_dof, model->getDOF());
  }
  // Two divisions: the DOFs add up, and the nodes of both divisions are counted once.
  DivisionParams a{0.25, 6, {5, 5, 5, 5, 5, 5}}, b{0.15, 5, {2, 2, 0, 0, 0, 3}};
  SoftRobotModel two({a, b}, BasisType::FEMLinear);
  EXPECT_LONGS_EQUAL(36 + 3 + 3 + 0 + 0 + 0 + 4, two.getDOF());
  EXPECT_LONGS_EQUAL(6 + 5 - 1, two.getNumNodes());
  EXPECT_DOUBLES_EQUAL(0.4, two.getTotalLength(), 1e-15);
}

/* Agreement between the SoftRobotModel DOF count and the dimDOF lambda of runMagnusEstimator:
 * the estimator throws "DOF mismatch" or "did not fill all DOFs" if they disagree. */
TEST(MagnusEstimator, DOFCountingAgreesWithModel) {
  for (const auto& c : basisCases()) {
    DivisionParams div{0.4, 5, c.ints};
    const auto model = std::make_shared<SoftRobotModel>(std::vector<DivisionParams>{div}, c.type);
    batch::MeasurementSet meas;
    meas.poses.push_back({4, Pose3(Rot3::Rx(0.1), Point3(0.01, 0.0, 0.39)),
                          noiseModel::Isotropic::Sigma(6, 0.03)});
    bool threw = false;
    try {
      batch::runMagnusEstimator(model, meas, {div}, {3000, 3000, 3000, 30, 30, 30},
                                {1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 1e-6});
    } catch (const std::exception&) {
      threw = true;
    }
    EXPECT(!threw);
  }
}

/* ------------------------------------------------------------------------------------------ */
TEST(MagnusFactor, JacobiansAllBases) {
  for (const auto& c : basisCases()) {
    const auto model = makeModel(c.type, c.ints, 1.0, 2);
    const auto noise = noiseModel::Isotropic::Sigma(6, 0.01);
    MagnusFactor factor(X(0), X(1), Q(0), model, 0, noise);
    Values values;
    const Pose3 gi(Rot3::Ypr(0.1, 0.2, 0.3), Point3(0.5, 0.0, 0.0));
    const Vector q = testCoefficients(model->getDOF(), 0.05);
    values.insert(X(0), gi);
    values.insert(Q(0), q);
    const Pose3 gj = gi.compose(Pose3::Expmap(model->computeSegmentMagnus(0, q)))
                         .compose(Pose3::Expmap((Vector6() << 0.01, -0.01, 0.005, 0.01, 0, 0).finished()));
    values.insert(X(1), gj);
    EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-6, 1e-5);  // tolerances of the factor tests
  }
}

TEST(MagnusStrainFactor, JacobiansAllBases) {
  for (const auto& c : basisCases()) {
    const auto model = makeModel(c.type, c.ints);
    const Vector q = testCoefficients(model->getDOF(), 0.5);
    for (double s : {0.0, 0.1, 0.1373, 0.3, 0.4}) {
      MagnusStrainFactor factor(Q(0), model, s, (Vector6() << 1, 2, 3, 0.1, 0.2, 1.1).finished(),
                                noiseModel::Isotropic::Sigma(6, 0.1));
      Values values;
      values.insert(Q(0), q);
      EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-6, 1e-5);
    }
  }
}

/* dOmega/dq of computeSegmentMagnus against central differences (Omega is quadratic in q). */
TEST(SoftRobotModel, MagnusJacobianFiniteDifferenceAllBases) {
  for (const auto& c : basisCases()) {
    const auto model = makeModel(c.type, c.ints);
    const Vector q = testCoefficients(model->getDOF(), 2.0);
    for (int seg = 0; seg < model->getNumNodes() - 1; ++seg) {
      Matrix H;
      model->computeSegmentMagnus(seg, q, &H);
      Matrix Hfd(6, model->getDOF());
      const double d = 1e-6;
      for (int j = 0; j < model->getDOF(); ++j) {
        Vector qp = q, qm = q;
        qp(j) += d;
        qm(j) -= d;
        Hfd.col(j) = (model->computeSegmentMagnus(seg, qp) - model->computeSegmentMagnus(seg, qm)) / (2 * d);
      }
      EXPECT(assert_equal(Hfd, H, 1e-8));
    }
  }
}

/* With q = 0 the strain is xi* = [0,0,0,0,0,1] and Omega = [0,0,0,0,0,h] (the extension component
 * is index 5). */
TEST(SoftRobotModel, ZeroStrainMagnusAllBases) {
  for (const auto& c : basisCases()) {
    const auto model = makeModel(c.type, c.ints);
    const Vector q = Vector::Zero(model->getDOF());
    const auto& s = model->getNodes();
    for (int seg = 0; seg < model->getNumNodes() - 1; ++seg) {
      const double h = s[seg + 1] - s[seg];
      EXPECT(assert_equal((Vector6() << 0, 0, 0, 0, 0, h).finished(),
                          Vector(model->computeSegmentMagnus(seg, q)), 1e-15));
    }
  }
}

/* computeStrain and computeStrainAndBasis agree, and xi = Phi q + xi* ([Ticozzi2026, Eq. (4)]). */
TEST(SoftRobotModel, StrainAndBasisConsistentAllBases) {
  for (const auto& c : basisCases()) {
    const auto model = makeModel(c.type, c.ints);
    const Vector q = testCoefficients(model->getDOF(), 1.0);
    for (double s = 0.0; s <= 0.4 + 1e-12; s += 0.4 / 37) {
      const auto [xi, Phi] = model->computeStrainAndBasis(s, q);
      const Vector6 xi_star = (Vector6() << 0, 0, 0, 0, 0, 1).finished();
      EXPECT(assert_equal(Vector(model->computeStrain(s, q)), Vector(xi), 1e-15));
      EXPECT(assert_equal(Vector(Phi * q + xi_star), Vector(xi), 1e-13));
    }
  }
}

/* Partition of unity: B-spline and FEM bases reproduce a constant strain from equal coefficients. */
TEST(SoftRobotModel, PartitionOfUnity) {
  for (const auto& c : basisCases()) {
    if (c.type == BasisType::Monomial || c.type == BasisType::Legendre) continue;
    const auto model = makeModel(c.type, c.ints);
    const Vector q = Vector::Constant(model->getDOF(), 0.75);
    for (double s = 0.0; s <= 0.4 + 1e-12; s += 0.4 / 53) {
      const Vector6 xi = model->computeStrain(s, q);
      for (int i = 0; i < 6; ++i) {
        const bool active = (c.ints[i] > 0);
        const double expected = (active ? 0.75 : 0.0) + (i == 5 ? 1.0 : 0.0);
        EXPECT_DOUBLES_EQUAL(expected, xi(i), 1e-12);
      }
    }
  }
}

/* Nodal interpolation of the FEM bases: coefficient k of a component is the strain offset at
 * local node k, at s = k h_e / (order) with order 1, 2, 3 for linear, quadratic, cubic elements. */
TEST(SoftRobotModel, FEMNodalInterpolation) {
  const std::vector<std::pair<BasisType, int>> fem = {
      {BasisType::FEMLinear, 1}, {BasisType::FEMQuadratic, 2}, {BasisType::FEMCubic, 3}};
  for (const auto& [type, order] : fem) {
    const int n_ele = 4;
    const auto model = makeModel(type, {n_ele, 0, 0, 0, 0, 0});
    const int dof = model->getDOF();
    EXPECT_LONGS_EQUAL(order * n_ele + 1, dof);
    const Vector q = testCoefficients(dof, 1.0);
    for (int k = 0; k < dof; ++k) {
      const double s = 0.4 * static_cast<double>(k) / static_cast<double>(order * n_ele);
      EXPECT_DOUBLES_EQUAL(q(k), model->computeStrain(s, q)(0), 1e-12);
    }
  }
}

/* ------------------------------------------------------------------------------------------ */
TEST(GPSegmentInterpolator, EndpointConsistency) {
  const Pose3 T1(Rot3::Ypr(0.2, -0.1, 0.3), Point3(0.1, 0.2, 0.3));
  const Pose3 T2 = T1.compose(Pose3::Expmap((Vector6() << 0.3, -0.2, 0.1, 0.01, 0.02, 0.05).finished()));
  const Vector6 e1 = (Vector6() << 1.0, -2.0, 0.5, 0.0, 0.1, 1.0).finished();
  const Vector6 e2 = (Vector6() << 1.5, -1.0, 0.2, 0.05, 0.0, 0.98).finished();
  const Matrix6 Qc = (Vector6() << 1000, 1000, 1000, 1, 1, 1).finished().asDiagonal();
  GPSegmentInterpolator gp(0.08, 0.12, T1, e1, T2, e2, Qc);
  const auto [Ta, ea] = gp.interpolate(0.08);
  const auto [Tb, eb] = gp.interpolate(0.12);
  EXPECT(assert_equal(T1, Ta, 1e-9));
  EXPECT(assert_equal(Vector(e1), Vector(ea), 1e-9));
  EXPECT(assert_equal(T2, Tb, 1e-9));
  EXPECT(assert_equal(Vector(e2), Vector(eb), 1e-9));
}

/* Both samplers return the estimated node states at node arclengths. */
TEST(TrajectorySamplers, NodeArclengths) {
  // Proposed method: poses chained by the model's Magnus twists, so node i+1 is reached both as
  // the end of segment i and as node i+1.
  const auto model = makeModel(BasisType::FEMLinear, {5, 5, 5, 5, 5, 5});
  const Vector q = testCoefficients(model->getDOF(), 1.0);
  Values v;
  v.insert(Q(0), q);
  Pose3 T;
  v.insert(X(0), T);
  for (int i = 0; i + 1 < model->getNumNodes(); ++i) {
    T = T.compose(Pose3::Expmap(model->computeSegmentMagnus(i, q)));
    v.insert(X(i + 1), T);
  }
  batch::MagnusTrajectorySampler ms(v, model);
  for (int i = 0; i < model->getNumNodes(); ++i) {
    const double s = model->getNodes()[i];
    const auto out = ms.sample(s);
    EXPECT(assert_equal(v.at<Pose3>(X(i)), out.pose, 1e-12));
    EXPECT(assert_equal(Vector(model->computeStrain(s, q)), Vector(out.strain), 1e-15));
  }
  // Baseline: GP interpolation returns the node pose and strain.
  using symbol_shorthand::E;
  const int n = 6;
  std::vector<double> s_est;
  Values vb;
  Pose3 Tb;
  for (int i = 0; i < n; ++i) {
    s_est.push_back(0.4 * i / (n - 1));
    const Vector6 eps = (Vector6() << 2.0 * i, -1.0, 0.3, 0.0, 0.01 * i, 1.0).finished();
    vb.insert(X(i), Tb);
    vb.insert(E(i), eps);
    Tb = Tb.compose(Pose3::Expmap(eps * 0.08));
  }
  const Matrix6 Qc = (Vector6() << 1000, 1000, 1000, 1, 1, 1).finished().asDiagonal();
  batch::LilgeTrajectorySampler ls(vb, s_est, Qc);
  for (int i = 0; i < n; ++i) {
    ls.ensureSegment(s_est[i]);
    const auto out = ls.interpolate(s_est[i]);
    EXPECT(assert_equal(vb.at<Pose3>(X(i)), out.pose, 1e-9));
    EXPECT(assert_equal(Vector(vb.at<Vector6>(E(i))), Vector(out.strain), 1e-9));
  }
}

/* ------------------------------------------------------------------------------------------ */
/* A one-division Legendre model with 7 uniform nodes on [0, 1]: segment 4 has h = 1/6. */
TEST(ModelExample, Assertions) {
  DivisionParams div{1.0, 7, {-1, 1, 0, -1, -1, -1}};
  SoftRobotModel robot({div}, BasisType::Legendre);
  EXPECT_LONGS_EQUAL(3, robot.getDOF());
  const double h = robot.getNodes()[5] - robot.getNodes()[4];
  EXPECT_DOUBLES_EQUAL(1.0 / 6.0, h, 1e-15);
  EXPECT(assert_equal((Vector6() << 0, 0, 0, 0, 0, h).finished(),
                      Vector(robot.computeSegmentMagnus(4, Vector::Zero(3))), 1e-15));
  Vector q(3);
  q << -2.130305975364085, -0.000000000000002, -1.013371027125262;
  Matrix H;
  const Vector6 Omega = robot.computeSegmentMagnus(4, q, &H);
  EXPECT_LONGS_EQUAL(6, H.rows());
  EXPECT_LONGS_EQUAL(3, H.cols());
  // Constant ky and kz with p = p*: Omega = h xi (the commutator term vanishes for constant strain).
  const Vector6 xi = robot.computeStrain(0.7, q);
  EXPECT(assert_equal(Vector(h * xi), Vector(Omega), 1e-12));
}

/* A two-node factor graph with the Magnus factors. */
TEST(FactorBuildExample, Assertions) {
  DivisionParams div{1.0, 2, {0, 0, 0, 0, 0, 0}};
  auto model = std::make_shared<SoftRobotModel>(std::vector<DivisionParams>{div}, BasisType::Legendre);
  EXPECT_LONGS_EQUAL(6, model->getDOF());
  auto factor = std::make_shared<MagnusFactor>(Symbol('x', 0), Symbol('x', 1), Symbol('q', 0), model, 0,
                                               noiseModel::Isotropic::Sigma(6, 1.0));
  Matrix H1, H2, H3;
  const Vector e = factor->evaluateError(Pose3(), Pose3(), Vector::Zero(6), &H1, &H2, &H3);
  // Identity poses and q = 0: the residual is Log(Exp(-Omega)) = -Omega = [0,0,0,0,0,-1].
  EXPECT(assert_equal((Vector6() << 0, 0, 0, 0, 0, -1).finished(), e, 1e-15));
  EXPECT_LONGS_EQUAL(6, H1.rows()); EXPECT_LONGS_EQUAL(6, H1.cols());
  EXPECT_LONGS_EQUAL(6, H2.rows()); EXPECT_LONGS_EQUAL(6, H2.cols());
  EXPECT_LONGS_EQUAL(6, H3.rows()); EXPECT_LONGS_EQUAL(6, H3.cols());
}

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
