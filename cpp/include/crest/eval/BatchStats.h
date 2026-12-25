#pragma once
/**
 * @file BatchStats.h
 * @brief Running statistics of the batch programs: means and population standard deviations of
 *        per-run averages, maxima of per-run maxima.
 */

#include "crest/io/BatchTypes.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace crest::batch {

/// Welford running mean and population variance.
struct OnlineStats {
  void add(const double x) {
    ++n;
    const double delta = x - mean;
    mean += delta / static_cast<double>(n);
    const double delta2 = x - mean;
    m2 += delta * delta2;
  }

  double stddev_population() const {
    if (n == 0) {
      return 0.0;
    }
    return std::sqrt(m2 / static_cast<double>(n));
  }

  std::size_t n{0};
  double mean{0.0};
  double m2{0.0};
};

/// Accumulates per-run errors, times, and iterations into a PerformanceEntry.
class BatchStatsAccumulator {
public:
  void addRun(const double avg_pos_err,
              const double avg_rot_err,
              const double est_time_ms,
              const double qry_time_ms,
              const double iterations,
              const double max_pos_err,
              const double max_rot_err) {
    pos_err_.add(avg_pos_err);
    rot_err_.add(avg_rot_err);
    est_time_.add(est_time_ms);
    qry_time_.add(qry_time_ms);
    total_time_.add(est_time_ms + qry_time_ms);
    iterations_.add(iterations);

    max_pos_err_ = std::max(max_pos_err_, max_pos_err);
    max_rot_err_ = std::max(max_rot_err_, max_rot_err);
  }

  std::size_t runs() const { return pos_err_.n; }

  // Tip position error ||p_hat(L) - p(L)||, absolute [m] and relative to L [-].
  struct TipErrorSummary {
    double avg{0.0}, std{0.0}, max{0.0};
    double avg_rel{0.0}, std_rel{0.0}, max_rel{0.0};
  };

  void addTipError(const double tip_pos_err, const double length) {
    const double rel = (length > 0.0) ? tip_pos_err / length : 0.0;
    tip_pos_err_.add(tip_pos_err);
    tip_pos_err_rel_.add(rel);
    max_tip_pos_err_ = std::max(max_tip_pos_err_, tip_pos_err);
    max_tip_pos_err_rel_ = std::max(max_tip_pos_err_rel_, rel);
  }

  TipErrorSummary tipErrorSummary() const {
    TipErrorSummary out;
    out.avg = tip_pos_err_.mean;
    out.std = tip_pos_err_.stddev_population();
    out.max = max_tip_pos_err_;
    out.avg_rel = tip_pos_err_rel_.mean;
    out.std_rel = tip_pos_err_rel_.stddev_population();
    out.max_rel = max_tip_pos_err_rel_;
    return out;
  }

  // Tip orientation error [rad]. Kept separate from addRun() because, for
  // experimental data, only a subset of runs has orientation ground truth:
  // call this only for those runs so missing data does not bias the stats.
  struct TipRotErrorSummary {
    std::size_t n{0};
    double avg{0.0}, std{0.0}, max{0.0};
  };

  void addTipRotError(const double tip_rot_err) {
    tip_rot_err_.add(tip_rot_err);
    max_tip_rot_err_ = std::max(max_tip_rot_err_, tip_rot_err);
  }

  TipRotErrorSummary tipRotErrorSummary() const {
    TipRotErrorSummary out;
    out.n = tip_rot_err_.n;
    out.avg = tip_rot_err_.mean;
    out.std = tip_rot_err_.stddev_population();
    out.max = max_tip_rot_err_;
    return out;
  }

  PerformanceEntry toPerformanceEntry(const int32_t n_nodes) const {
    PerformanceEntry entry;
    entry.N_nodes = n_nodes;

    entry.avg_pos_err = pos_err_.mean;
    entry.std_pos_err = pos_err_.stddev_population();
    entry.max_pos_err = max_pos_err_;

    entry.avg_rot_err = rot_err_.mean;
    entry.std_rot_err = rot_err_.stddev_population();
    entry.max_rot_err = max_rot_err_;

    entry.avg_est_time = est_time_.mean;
    entry.std_est_time = est_time_.stddev_population();
    entry.avg_qry_time = qry_time_.mean;
    entry.std_qry_time = qry_time_.stddev_population();
    entry.avg_total_time = total_time_.mean;
    entry.std_total_time = total_time_.stddev_population();

    entry.avg_iters = iterations_.mean;
    entry.std_iters = iterations_.stddev_population();

    return entry;
  }

private:
  OnlineStats pos_err_;
  OnlineStats rot_err_;
  OnlineStats est_time_;
  OnlineStats qry_time_;
  OnlineStats total_time_;
  OnlineStats iterations_;

  double max_pos_err_{0.0};
  double max_rot_err_{0.0};

  OnlineStats tip_pos_err_;
  OnlineStats tip_pos_err_rel_;
  double max_tip_pos_err_{0.0};
  double max_tip_pos_err_rel_{0.0};

  OnlineStats tip_rot_err_;
  double max_tip_rot_err_{0.0};
};

} // namespace crest::batch
