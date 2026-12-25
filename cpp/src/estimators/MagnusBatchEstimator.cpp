#include "crest/estimators/MagnusBatchEstimator.h"

#include <chrono>
#include <cmath>
#include <stdexcept>
#include <iostream>

#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/slam/PriorFactor.h>

#include "crest/core/factors/MagnusFactor.h"
#include "crest/core/factors/MagnusStrainFactor.h"
#include "crest/core/factors/PoseTranslationFactor.h"
#include "crest/core/MathUtils.h"

namespace crest::batch {
namespace {

gtsam::Vector6 toVector6(const std::array<double, 6>& sigmas) {
  gtsam::Vector6 out;
  for (int i = 0; i < 6; ++i) {
    out(i) = sigmas[static_cast<size_t>(i)];
  }
  return out;
}

} // namespace

SolverResult runMagnusEstimator(const std::shared_ptr<SoftRobotModel>& robot_model,
                               const MeasurementSet& measurements,
                               const std::vector<DivisionParams>& divisions,
                               const std::array<double, 6>& mode_sigmas,
                               const std::array<double, 6>& magnus_sigmas) {
  if (!robot_model) {
    throw std::runtime_error("runMagnusEstimator: null robot_model.");
  }

  using gtsam::symbol_shorthand::Q;
  using gtsam::symbol_shorthand::X;

  // --- SOLVE TIMING ---
  // Timed region: everything from the measurement set to the estimate, i.e.,
  // initial guess, graph construction (both passes), optimizer construction
  // (includes the initial error evaluation), and optimization (both passes).
  // This matches the timed region of runLilgeEstimator. The construction of
  // the SoftRobotModel is timed by the caller and added to this duration.
  const auto start = std::chrono::steady_clock::now();

  const int num_nodes = robot_model->getNumNodes();
  gtsam::Values current_estimate;

  const int total_dof = robot_model->getDOF();
  const gtsam::Vector q_init = gtsam::Vector::Zero(total_dof);
  current_estimate.insert(Q(0), q_init);

  // Initial Guess
  gtsam::Pose3 pose = gtsam::Pose3::Identity();
  gtsam::Vector6 eps_init;
  eps_init << 0, 0, 0, 0, 0, 1;

  const auto& s_est = robot_model->getNodes();
  for (int i = 0; i < num_nodes; ++i) {
    current_estimate.insert(X(i), pose);
    if (i < num_nodes - 1) {
      pose = pose.compose(gtsam::Pose3::Expmap(eps_init * (s_est[static_cast<size_t>(i + 1)] -
                                                          s_est[static_cast<size_t>(i)])));
    }
  }

  const gtsam::Vector6 mag_sigmas_vec = toVector6(magnus_sigmas);

  // Determine the number of DOFs contributed by one strain component
  // given the basis type and the poly_degrees value for that component.
  // For all types, val <= 0 with FEM/BSpline, or val < 0 with Polynomial, means fixed (0 DOFs).
  const BasisType basis_type = robot_model->getBasisType();
  auto dimDOF = [&](int val) -> int {
    switch (basis_type) {
      case BasisType::BSpline:
        return (val > 0) ? val : 0;
      case BasisType::FEMLinear:
        return (val > 0) ? (val + 1) : 0;
      case BasisType::FEMQuadratic:
        return (val > 0) ? (2 * val + 1) : 0;
      case BasisType::FEMCubic:
        return (val > 0) ? (3 * val + 1) : 0;
      default: // Monomial / Legendre
        return (val >= 0) ? (val + 1) : 0;
    }
  };

  auto buildGraph = [&](const gtsam::Vector6& magnus_sigmas_vec_in) {
    gtsam::NonlinearFactorGraph graph;

    const auto noise_magnus = gtsam::noiseModel::Diagonal::Sigmas(magnus_sigmas_vec_in);
    graph.add(gtsam::PriorFactor<gtsam::Pose3>(
        X(0), gtsam::Pose3::Identity(), gtsam::noiseModel::Constrained::All(6)));

    // Physics-informed prior on strain coefficients Q
    gtsam::Vector sigmas_q = gtsam::Vector::Zero(total_dof);
    int current_idx = 0;

    for (const auto& div : divisions) {
      for (int dim = 0; dim < 6; ++dim) {
        const int val = div.poly_degrees[static_cast<size_t>(dim)];
        const int num_coeffs = dimDOF(val);

        const double sigma_val = mode_sigmas[static_cast<size_t>(dim)];
        for (int k = 0; k < num_coeffs; ++k) {
          if (current_idx >= total_dof) {
            throw std::runtime_error("runMagnusEstimator: DOF mismatch while building Q prior.");
          }
          sigmas_q(current_idx++) = sigma_val;
        }
      }
    }

    if (current_idx != total_dof) {
      throw std::runtime_error("runMagnusEstimator: Q prior did not fill all DOFs.");
    }
    
    graph.add(gtsam::PriorFactor<gtsam::Vector>(
        Q(0), gtsam::Vector::Zero(total_dof), gtsam::noiseModel::Diagonal::Sigmas(sigmas_q)));

    // Magnus integration factors
    for (int i = 0; i < num_nodes - 1; ++i) {
      graph.add(crest::MagnusFactor(X(i), X(i + 1), Q(0), robot_model, i, noise_magnus));
    }

    // --- MEASUREMENTS ---
    
    // 1. Pose Measurements
    for (const auto& m : measurements.poses) {
      graph.add(gtsam::PriorFactor<gtsam::Pose3>(X(m.node_index), m.pose, m.noise));
    }

    // 2. Strain Measurements
    for (const auto& m : measurements.strains) {
      graph.add(crest::MagnusStrainFactor(Q(0), robot_model, m.s, m.strain, m.noise));
    }

    // 3. Position Measurements
    for (const auto& m : measurements.positions) {
      // Find nearest node
      int best_idx = -1;
      double min_dist = 1e9;
      const auto& nodes = robot_model->getNodes();
      for (size_t i = 0; i < nodes.size(); ++i) {
          double dist = std::abs(nodes[i] - m.s);
          if (dist < min_dist) {
              min_dist = dist;
              best_idx = static_cast<int>(i);
          }
      }
      
      if (best_idx >= 0) {
          graph.add(crest::PoseTranslationFactor(X(best_idx), m.position, m.noise));
      }
    }

    return graph;
  };

  double iterations = 0.0;
  
  // 1. Coarse
  {
    gtsam::LevenbergMarquardtParams params;
    params.setRelativeErrorTol(1e-4);
#ifndef CREST_PUBLISHED_SETUP
    params.linearSolverType = gtsam::NonlinearOptimizerParams::MULTIFRONTAL_QR;  // default setup; the published setup uses the GTSAM default (Cholesky)
#endif
    gtsam::LevenbergMarquardtOptimizer optimizer(
        buildGraph(mag_sigmas_vec * 1e4), current_estimate, params);
    current_estimate = optimizer.optimize();
    iterations += static_cast<double>(optimizer.iterations());
  }
  
  // 2. Fine
  {
    gtsam::LevenbergMarquardtParams params;
    params.setRelativeErrorTol(1e-9);
#ifndef CREST_PUBLISHED_SETUP
    params.linearSolverType = gtsam::NonlinearOptimizerParams::MULTIFRONTAL_QR;  // default setup; the published setup uses the GTSAM default (Cholesky)
#endif
    gtsam::LevenbergMarquardtOptimizer optimizer(buildGraph(mag_sigmas_vec), current_estimate, params);
    current_estimate = optimizer.optimize();
    iterations += static_cast<double>(optimizer.iterations());
  }

  const auto end = std::chrono::steady_clock::now();
  const double duration_ms =
      std::chrono::duration<double, std::milli>(end - start).count();

  SolverResult res;
  res.values = std::move(current_estimate);
  res.duration_ms = duration_ms;
  res.iterations = iterations;
  return res;
}

// MagnusTrajectorySampler implementation
MagnusTrajectorySampler::MagnusTrajectorySampler(const gtsam::Values& result,
                                                 std::shared_ptr<SoftRobotModel> robot_model)
    : result_(result),
      robot_model_(std::move(robot_model)),
      q_opt_(result_.at<gtsam::Vector>(gtsam::symbol_shorthand::Q(0))),
      s_est_(robot_model_->getNodes()),
      num_nodes_(robot_model_->getNumNodes()),
      segment_index_(0) {
  if (!robot_model_) {
    throw std::runtime_error("MagnusTrajectorySampler: null robot_model.");
  }
  if (num_nodes_ < 2) {
    throw std::runtime_error("MagnusTrajectorySampler: robot_model must have at least 2 nodes.");
  }
}

MagnusTrajectorySampler::Sample MagnusTrajectorySampler::sample(const double s_query) {
  using gtsam::symbol_shorthand::X;

  constexpr double kEps = 1e-9;

  while (segment_index_ < num_nodes_ - 2 &&
         s_query > s_est_[static_cast<size_t>(segment_index_ + 1)] + kEps) {
    ++segment_index_;
  }

  const double s_start = s_est_[static_cast<size_t>(segment_index_)];
  const gtsam::Pose3 T_start = result_.at<gtsam::Pose3>(X(segment_index_));
  const double h = s_query - s_start;

  Sample out;
  if (std::abs(h) < kEps) {
    out.pose = T_start;
    out.strain = robot_model_->computeStrain(s_query, q_opt_);
    return out;
  }

  // 2-point Gauss-Legendre Magnus integration over [s_start, s_query].
  const double sqrt3 = std::sqrt(3.0);
  const double s1 = s_start + (0.5 - sqrt3 / 6.0) * h;
  const double s2 = s_start + (0.5 + sqrt3 / 6.0) * h;

  const gtsam::Vector6 xi1 = robot_model_->computeStrain(s1, q_opt_);
  const gtsam::Vector6 xi2 = robot_model_->computeStrain(s2, q_opt_);

  const gtsam::Matrix6 ad_xi1 = crest::adjointMap(xi1);
  const gtsam::Vector6 Omega =
      (0.5 * h) * (xi1 + xi2) + ((sqrt3 * h * h) / 12.0) * (ad_xi1 * xi2);

  out.pose = T_start.compose(gtsam::Pose3::Expmap(Omega));
  out.strain = robot_model_->computeStrain(s_query, q_opt_);
  return out;
}

} // namespace crest::batch