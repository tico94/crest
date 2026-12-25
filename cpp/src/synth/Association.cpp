#include "crest/synth/Association.h"

#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>

#include "crest/core/SoftRobotModel.h"

namespace crest::synth {
namespace {

constexpr double kOnNodeTolerance = 1e-9;  // m

std::string fmt(double v) {
  char buf[64];
  std::snprintf(buf, sizeof buf, "%.6g", v);
  return buf;
}

}  // namespace

const char* toString(Method m) { return m == Method::Proposed ? "proposed" : "baseline"; }

std::vector<double> proposedNodes(double L, int32_t n, int32_t divisions) {
  if (divisions < 1 || (n - 1) % divisions != 0) {
    throw std::invalid_argument("(nodes - 1) must be divisible by the number of divisions");
  }
  // The node arclengths do not depend on the basis; a model with one constant per component is
  // built only to read them (SoftRobotModel accumulates ds and sets the last node of each division
  // to its end).
  std::vector<DivisionParams> divs;
  for (int32_t i = 0; i < divisions; ++i) {
    DivisionParams d;
    d.length = L / static_cast<double>(divisions);
    d.num_nodes = (n - 1) / divisions + 1;
    d.poly_degrees = {0, 0, 0, 0, 0, 0};
    divs.push_back(d);
  }
  const SoftRobotModel model(divs, BasisType::Monomial);
  return model.getNodes();
}

std::vector<double> baselineNodes(double L, int32_t n) {
  std::vector<double> s(static_cast<size_t>(n));
  const double ds = L / (n - 1);
  for (int32_t i = 0; i < n; ++i) s[static_cast<size_t>(i)] = static_cast<double>(i) * ds;
  return s;
}

int32_t poseNodeIndex(double s, double L, int32_t n) {
  const double ds = L / (n - 1);
  return static_cast<int32_t>(std::floor(s / ds + 0.5));
}

int32_t associatedNode(Method method, io::MeasurementType type, double s, double L, int32_t n, int32_t divisions) {
  if (type == io::MeasurementType::Pose) return poseNodeIndex(s, L, n);
  if (method == Method::Proposed) {
    if (type == io::MeasurementType::Strain) return -1;
    const auto nodes = proposedNodes(L, n, divisions);
    int best = -1;
    double min_dist = 1e9;
    for (size_t i = 0; i < nodes.size(); ++i) {  // as in runMagnusEstimator
      const double dist = std::abs(nodes[i] - s);
      if (dist < min_dist) {
        min_dist = dist;
        best = static_cast<int>(i);
      }
    }
    return best;
  }
  const double ds = L / (n - 1);  // as in runLilgeEstimator
  const int idx = static_cast<int>(std::round(s / ds));
  return (idx >= 0 && idx < n) ? idx : -1;
}

std::vector<AssociationWarning> validateAssociation(const io::MeasurementSet& set, Method method, int32_t n,
                                                    int32_t divisions) {
  std::vector<AssociationWarning> out;
  for (const auto& run : set.runs) {
    const auto pn = proposedNodes(run.L, n, divisions);
    const auto bn = baselineNodes(run.L, n);
    for (size_t k = 0; k < run.measurements.size(); ++k) {
      const auto& m = run.measurements[k];
      if (m.type == io::MeasurementType::Strain && method == Method::Proposed) continue;
      AssociationWarning w;
      w.run_id = run.run_id;
      w.measurement = k;
      w.type = m.type;
      w.s = m.s;
      w.node_proposed = associatedNode(Method::Proposed, m.type, m.s, run.L, n, divisions);
      w.node_baseline = associatedNode(Method::Baseline, m.type, m.s, run.L, n, divisions);
      const int32_t node = method == Method::Proposed ? w.node_proposed : w.node_baseline;
      const auto& grid = method == Method::Proposed ? pn : bn;
      if (node < 0 || node >= n) {
        w.offset = INFINITY;
        w.message = "run " + std::to_string(run.run_id) + ", " + io::toString(m.type) + " " + std::to_string(k) +
                    " at s = " + fmt(m.s) + " m: dropped by the " + toString(method) + " (outside the node grid)";
        out.push_back(w);
        continue;
      }
      w.offset = std::abs(m.s - grid[static_cast<size_t>(node)]);
      if (w.offset <= kOnNodeTolerance) continue;
      std::string msg = "run " + std::to_string(run.run_id) + ", " + io::toString(m.type) + " " +
                        std::to_string(k) + " at s = " + fmt(m.s) + " m: ";
      if (m.type == io::MeasurementType::Strain) {
        msg += "the baseline applies it at node " + std::to_string(w.node_baseline) + " (s = " +
               fmt(bn[static_cast<size_t>(w.node_baseline)]) + " m), " + fmt(w.offset) +
               " m away, because its strain is a state at the nodes; the proposed method evaluates the "
               "strain field at the exact arclength";
      } else {
        msg += "not on a node; the proposed method uses node " + std::to_string(w.node_proposed) + " (s = " +
               fmt(pn[static_cast<size_t>(w.node_proposed)]) + " m), the baseline node " +
               (w.node_baseline >= 0 ? std::to_string(w.node_baseline) + " (s = " +
                                            fmt(bn[static_cast<size_t>(w.node_baseline)]) + " m)"
                                     : std::string("none (dropped)")) +
               "; offset for the " + toString(method) + ": " + fmt(w.offset) + " m";
      }
      w.message = msg;
      out.push_back(w);
    }
  }
  return out;
}

}  // namespace crest::synth
