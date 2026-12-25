#include "crest/estimators/LilgeBatchEstimator.h"

#include <chrono>
#include <cmath>
#include <stdexcept>
#include <iostream>

#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/slam/PriorFactor.h>

#include "crest/core/factors/LilgePriorFactor.h"
#include "crest/core/factors/PoseTranslationFactor.h"

namespace crest::batch {
namespace {

using CovarianceMatrix12 = Eigen::Matrix<double, 12, 12>;

} // namespace

LilgeEstimatorResult runLilgeEstimator(const int num_nodes,
                                       const double total_length,
                                       const MeasurementSet& measurements,
                                       const gtsam::Vector6& Qc_diag,
                                       const double relative_error_tol) {
  if (num_nodes < 2) {
    throw std::runtime_error("runLilgeEstimator: num_nodes must be >= 2.");
  }
  if (!(total_length > 0.0)) {
    throw std::runtime_error("runLilgeEstimator: total_length must be > 0.");
  }

  using gtsam::symbol_shorthand::E; // Strain variable symbol
  using gtsam::symbol_shorthand::X; // Pose variable symbol

  // --- SOLVE TIMING ---
  // Timed region: everything from the measurement set to the estimate, i.e.,
  // estimation grid, prior covariances, graph, initial guess, optimizer
  // construction (includes the initial error evaluation), and optimization.
  // This matches the timed region of runMagnusEstimator.
  const auto t_start = std::chrono::steady_clock::now();

  // Uniform estimation grid.
  std::vector<double> s_est(static_cast<size_t>(num_nodes));
  double ds = total_length / (num_nodes - 1);
  for (int i = 0; i < num_nodes; ++i) {
    s_est[static_cast<size_t>(i)] = static_cast<double>(i) * ds;
  }

  const gtsam::Matrix6 Qc = Qc_diag.asDiagonal();

  gtsam::NonlinearFactorGraph graph;
  gtsam::Values initial;

  graph.add(gtsam::PriorFactor<gtsam::Pose3>(
      X(0), gtsam::Pose3::Identity(), gtsam::noiseModel::Constrained::All(6)));

  // --- MEASUREMENTS ---

  // 1. Pose Measurements
  for (const auto& m : measurements.poses) {
    graph.add(gtsam::PriorFactor<gtsam::Pose3>(X(m.node_index), m.pose, m.noise));
  }

  // 2. Strain Measurements (Prior on E_i)
  for (const auto& m : measurements.strains) {
      int node_idx = static_cast<int>(std::round(m.s / ds));
      if (node_idx >= 0 && node_idx < num_nodes) {
          graph.add(gtsam::PriorFactor<gtsam::Vector6>(E(node_idx), m.strain, m.noise));
      }
  }

  // 3. Position Measurements (PoseTranslationFactor on X_i)
  for (const auto& m : measurements.positions) {
      int node_idx = static_cast<int>(std::round(m.s / ds));
      if (node_idx >= 0 && node_idx < num_nodes) {
          graph.add(crest::PoseTranslationFactor(X(node_idx), m.position, m.noise));
      }
  }

  gtsam::Pose3 pose = gtsam::Pose3::Identity();
  gtsam::Vector6 eps_init = gtsam::Vector6::Zero();
  eps_init(5) = 1.0; // +Z longitudinal extension.

  for (int i = 0; i < num_nodes; ++i) {
    initial.insert(X(i), pose);
    initial.insert(E(i), eps_init);

    if (i >= num_nodes - 1) {
      continue;
    }

    const double h = s_est[static_cast<size_t>(i + 1)] - s_est[static_cast<size_t>(i)];
    const double h2 = h * h;
    const double h3 = h2 * h;

    CovarianceMatrix12 Q_k = CovarianceMatrix12::Zero();
    Q_k.block<6, 6>(0, 0) = (1.0 / 3.0) * h3 * Qc;
    Q_k.block<6, 6>(0, 6) = (0.5) * h2 * Qc;
    Q_k.block<6, 6>(6, 0) = (0.5) * h2 * Qc;
    Q_k.block<6, 6>(6, 6) = h * Qc;

    graph.add(crest::LilgePriorFactor(X(i),
                                                   E(i),
                                                   X(i + 1),
                                                   E(i + 1),
                                                   h,
                                                   gtsam::noiseModel::Gaussian::Covariance(Q_k)));

    pose = pose.compose(gtsam::Pose3::Expmap(eps_init * h));
  }

  gtsam::LevenbergMarquardtParams params;
  params.setRelativeErrorTol(relative_error_tol);
  gtsam::LevenbergMarquardtOptimizer optimizer(graph, initial, params);

  gtsam::Values result = optimizer.optimize();

  const auto t_end = std::chrono::steady_clock::now();
  const double duration_ms =
      std::chrono::duration<double, std::milli>(t_end - t_start).count();
  const double iterations = static_cast<double>(optimizer.iterations());

  LilgeEstimatorResult out;
  out.values = std::move(result);
  out.duration_ms = duration_ms;
  out.iterations = iterations;
  out.s_est = std::move(s_est);
  out.Qc = Qc;
  return out;
}

// LilgeTrajectorySampler: 
LilgeTrajectorySampler::LilgeTrajectorySampler(const gtsam::Values& result,
                                               std::vector<double> s_est,
                                               gtsam::Matrix6 Qc)
    : result_(result), s_est_(std::move(s_est)), Qc_(std::move(Qc)) {
  if (s_est_.size() < 2) {
    throw std::runtime_error("LilgeTrajectorySampler: s_est must have at least 2 nodes.");
  }
}

void LilgeTrajectorySampler::ensureSegment(const double s_query) {
  using gtsam::symbol_shorthand::E;
  using gtsam::symbol_shorthand::X;

  constexpr double kEps = 1e-9;

  if (!initialized_) {
    segment_index_ = 0;
    const auto T1 = result_.at<gtsam::Pose3>(X(segment_index_));
    const auto eps1 = result_.at<gtsam::Vector6>(E(segment_index_));
    const auto T2 = result_.at<gtsam::Pose3>(X(segment_index_ + 1));
    const auto eps2 = result_.at<gtsam::Vector6>(E(segment_index_ + 1));
    gp_segment_ = crest::GPSegmentInterpolator(
        s_est_[0], s_est_[1], T1, eps1, T2, eps2, Qc_);
    initialized_ = true;
  }

  bool segment_changed = false;
  const int max_seg = static_cast<int>(s_est_.size()) - 2;
  while (segment_index_ < max_seg &&
         s_query > s_est_[static_cast<size_t>(segment_index_ + 1)] + kEps) {
    ++segment_index_;
    segment_changed = true;
  }

  if (!segment_changed) {
    return;
  }

  const auto T1 = result_.at<gtsam::Pose3>(X(segment_index_));
  const auto eps1 = result_.at<gtsam::Vector6>(E(segment_index_));
  const auto T2 = result_.at<gtsam::Pose3>(X(segment_index_ + 1));
  const auto eps2 = result_.at<gtsam::Vector6>(E(segment_index_ + 1));

  gp_segment_ = crest::GPSegmentInterpolator(
      s_est_[static_cast<size_t>(segment_index_)],
      s_est_[static_cast<size_t>(segment_index_ + 1)],
      T1,
      eps1,
      T2,
      eps2,
      Qc_);
}

LilgeTrajectorySampler::Sample LilgeTrajectorySampler::interpolate(const double s_query) const {
  if (!initialized_) {
    throw std::runtime_error("LilgeTrajectorySampler: call ensureSegment() before interpolate().");
  }

  const auto [T_q, eps_q] = gp_segment_.interpolate(s_query);

  Sample out;
  out.pose = T_q;
  out.strain = eps_q;
  return out;
}

} // namespace crest::batch