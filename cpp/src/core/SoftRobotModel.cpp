#include "crest/core/SoftRobotModel.h"
#include "crest/core/MathUtils.h"

#include <stdexcept>
#include <algorithm>
#include <cmath>
#include <iostream>

namespace crest {

// =============================================================================
// B-Spline Helper Implementation
// =============================================================================
SoftRobotModel::BSplineHelper::BSplineHelper(int degree, int num_control_points, double length) 
    : p(degree), n(num_control_points) {
    
    // Create Clamped Uniform Knot Vector
    // m = n + p + 1 knots
    int num_knots = n + p + 1;
    knots.resize(num_knots);

    // Step size for internal knots
    double step = length / (double)(n - p);

    for (int i = 0; i < num_knots; ++i) {
        if (i <= p) {
            knots[i] = 0.0;
        } else if (i >= num_knots - 1 - p) {
            knots[i] = length;
        } else {
            knots[i] = (i - p) * step;
        }
    }
}

std::pair<int, std::array<double, 4>> SoftRobotModel::BSplineHelper::evaluate(double s) const {
    // 1. Handle Boundaries
    double epsilon = 1e-9;
    double max_s = knots.back();
    
    s = std::max(0.0, std::min(s, max_s));
    if (std::abs(s - max_s) < epsilon) s = max_s - epsilon;

    // 2. Find Knot Span 'i' directly (Optimization: O(1) lookup)
    // The internal knots start at index 'p' with value 0.0.
    // The spacing is uniform: step = length / (n - p).
    // Span index = p + floor(s / step).
    double step = max_s / (double)(n - p);
    
    // Calculate span directly avoiding the loop
    int internal_idx = static_cast<int>(s / step);
    int span = p + internal_idx;

    // Safety clamp for floating point issues at the very end
    if (span >= n) span = n - 1;
    // Safety clamp for very start
    if (span < p) span = p;

    // 3. Cox-de Boor Recursion (USING STACK MEMORY)
    std::array<double, 4> N;
    std::array<double, 4> left;
    std::array<double, 4> right;

    N[0] = 1.0;

    for (int j = 1; j <= p; j++) {
        left[j] = s - knots[span + 1 - j];
        right[j] = knots[span + j] - s;
        double saved = 0.0;

        for (int r = 0; r < j; r++) {
            double temp = N[r] / (right[r + 1] + left[j - r]);
            N[r] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        N[j] = saved;
    }

    return {span - p, N};
}

// =============================================================================
// FEM Basis Helpers
// =============================================================================

static bool isFEMBasis(crest::BasisType t) {
    return t == crest::BasisType::FEMLinear  ||
           t == crest::BasisType::FEMQuadratic ||
           t == crest::BasisType::FEMCubic;
}

// Returns the number of DOFs contributed by one strain component in an FEM division.
// n_ele <= 0 → fixed DOF (0 coefficients).
static int getFEMDimDOF(int n_ele, crest::BasisType fem_type) {
    if (n_ele <= 0) return 0;
    if (fem_type == crest::BasisType::FEMLinear)     return n_ele + 1;
    if (fem_type == crest::BasisType::FEMQuadratic)  return 2 * n_ele + 1;
    return 3 * n_ele + 1; // FEMCubic
}

// Holds the result of evaluating FEM shape functions at a point.
struct FEMEvalResult {
    int first_dof_offset; // Index of first active node within this dimension's DOF block
    int num_nodes;        // 2 (linear), 3 (quadratic), or 4 (cubic)
    std::array<double, 4> weights; // Shape function values; only [0..num_nodes-1] used
};

// Evaluate FEM shape functions for a given s_local within a division of given length.
// n_ele : number of elements (>= 1)
// fem_type : FEMLinear / FEMQuadratic / FEMCubic
static FEMEvalResult evaluateFEMBasis(double s_local, double length, int n_ele,
                                      crest::BasisType fem_type) {
    // Clamp s_local to [0, length]
    s_local = std::max(0.0, std::min(s_local, length));

    // Element length and index
    const double h_e = length / static_cast<double>(n_ele);
    int e = static_cast<int>(s_local / h_e);
    if (e >= n_ele) e = n_ele - 1; // handle right boundary exactly

    // Local coordinate X̄ ∈ [0, 1] within element e
    double t = (s_local - e * h_e) / h_e;
    t = std::max(0.0, std::min(1.0, t));

    FEMEvalResult res;
    res.weights.fill(0.0);

    if (fem_type == crest::BasisType::FEMLinear) {
        // Two-node linear element: nodes at e, e+1
        res.first_dof_offset = e;
        res.num_nodes = 2;
        res.weights[0] = 1.0 - t;
        res.weights[1] = t;
    } else if (fem_type == crest::BasisType::FEMQuadratic) {
        // Three-node quadratic element: nodes at 2e, 2e+1, 2e+2
        // Shape functions (Lagrange on {0, 0.5, 1}):
        //   p1 = 2(t-0.5)(t-1), p2 = -4t(t-1), p3 = 2t(t-0.5)
        res.first_dof_offset = 2 * e;
        res.num_nodes = 3;
        res.weights[0] =  2.0 * (t - 0.5) * (t - 1.0);
        res.weights[1] = -4.0 * t * (t - 1.0);
        res.weights[2] =  2.0 * t * (t - 0.5);
    } else {
        // FEMCubic: Four-node cubic element: nodes at 3e, 3e+1, 3e+2, 3e+3
        // Shape functions (Lagrange on {0, 1/3, 2/3, 1}):
        //   p1 = -9/2 (t-1/3)(t-2/3)(t-1)
        //   p2 =  27/2 t(t-2/3)(t-1)
        //   p3 = -27/2 t(t-1/3)(t-1)
        //   p4 =  9/2  t(t-1/3)(t-2/3)
        const double t_1_3  = t - 1.0/3.0;
        const double t_2_3  = t - 2.0/3.0;
        const double t_1    = t - 1.0;
        res.first_dof_offset = 3 * e;
        res.num_nodes = 4;
        res.weights[0] = -4.5  * t_1_3 * t_2_3 * t_1;
        res.weights[1] =  13.5 * t     * t_2_3  * t_1;
        res.weights[2] = -13.5 * t     * t_1_3  * t_1;
        res.weights[3] =  4.5  * t     * t_1_3  * t_2_3;
    }
    return res;
}

// =============================================================================
// SoftRobotModel Implementation
// =============================================================================

SoftRobotModel::SoftRobotModel(const std::vector<DivisionParams>& divisions,
                               BasisType basis_type)
    : basis_type_(basis_type) {

  if (divisions.empty()) {
      throw std::invalid_argument("Must provide at least one division.");
  }

  total_dof_ = 0;
  double current_s = 0.0;
  
  node_locations_.push_back(current_s);

  for (const auto& params : divisions) {
      if (params.num_nodes < 2) throw std::invalid_argument("Each division must have at least 2 nodes.");
      if (params.length <= 1e-6) throw std::invalid_argument("Division length must be positive.");
      if (params.poly_degrees.size() != 6) throw std::invalid_argument("Strain degrees must be size 6.");

      DivisionInternal div;
      div.start_s = current_s;
      div.length = params.length;
      div.end_s = current_s + params.length;
      div.poly_degrees = params.poly_degrees;
      div.start_q_idx = total_dof_;
      div.dof = 0;
      
      div.local_q_offsets.resize(6);
      div.bspline_bases.reserve(6);

      for (int i = 0; i < 6; ++i) {
          div.local_q_offsets[i] = div.dof;

          if (basis_type_ == BasisType::BSpline) {
              int n_ctrl = div.poly_degrees[i];
              if (n_ctrl > 0) {
                  int p = 3;
                  if (n_ctrl < p + 1) {
                      throw std::invalid_argument("For Cubic B-Splines, num_control_points must be >= 4.");
                  }
                  div.bspline_bases.emplace_back(p, n_ctrl, div.length);
                  div.dof += n_ctrl;
              } else {
                  div.bspline_bases.emplace_back(0, 0, div.length);
              }
          } else if (isFEMBasis(basis_type_)) {
              // poly_degrees[i] = n_ele (number of FEM elements); <= 0 means fixed DOF
              div.dof += getFEMDimDOF(div.poly_degrees[i], basis_type_);
          } else {
              // Monomial / Legendre: poly_degrees[i] = polynomial degree; -1 means fixed DOF
              if (div.poly_degrees[i] >= 0) {
                  div.dof += (div.poly_degrees[i] + 1);
              }
          }
      }

      total_dof_ += div.dof;

      double ds = params.length / (params.num_nodes - 1);
      for (int k = 1; k < params.num_nodes; ++k) {
          current_s += ds;
          node_locations_.push_back(current_s);
      }
      
      node_locations_.back() = div.end_s;
      current_s = div.end_s; 

      divisions_.push_back(div);
  }
}

const SoftRobotModel::DivisionInternal& SoftRobotModel::getDivisionForS(double s) const {
    for (const auto& div : divisions_) {
        if (s >= div.start_s && s < div.end_s) {
            return div;
        }
    }
    if (s >= divisions_.back().end_s - 1e-9) {
        return divisions_.back();
    }
    throw std::out_of_range("Arclength s is out of bounds.");
}

const SoftRobotModel::DivisionInternal& SoftRobotModel::getDivisionForSegment(int segment_idx) const {
    double s_mid = 0.5 * (node_locations_[segment_idx] + node_locations_[segment_idx+1]);
    return getDivisionForS(s_mid);
}

// --- COMPUTE STRAIN ONLY ---
gtsam::Vector6 SoftRobotModel::computeStrain(double s, const gtsam::Vector& q) const {
  if (q.size() != total_dof_) throw std::runtime_error("q size mismatch.");

  const auto& div = getDivisionForS(s);
  double s_local = s - div.start_s;

  gtsam::Vector6 xi_star = gtsam::Vector6::Zero();
  xi_star(5) = 1.0; 

  gtsam::Vector6 xi = gtsam::Vector6::Zero();

  if (basis_type_ == BasisType::BSpline) {
      // CACHING OPTIMIZATION:
      // If adjacent dimensions use the same basis (same N), reuse the evaluated weights.
      int prev_n_ctrl = -1;
      int basis_start_idx = 0;
      std::array<double, 4> weights;

      for (int i = 0; i < 6; ++i) {
          int n_ctrl = div.poly_degrees[i];
          if (n_ctrl <= 0) {
              xi(i) = xi_star(i);
              prev_n_ctrl = -1; // Reset cache
              continue;
          }

          // Check Cache
          if (n_ctrl != prev_n_ctrl) {
              const auto& basis = div.bspline_bases[i];
              // Perform expensive evaluation only when N changes
              auto result = basis.evaluate(s_local);
              basis_start_idx = result.first;
              weights = result.second; // Copy 4 doubles (cheap)
              prev_n_ctrl = n_ctrl;
          }

          int q_dim_start = div.start_q_idx + div.local_q_offsets[i];

          double val = 0.0;
          for (size_t k = 0; k < 4; ++k) {
              val += weights[k] * q(q_dim_start + basis_start_idx + k);
          }
          xi(i) = val + xi_star(i);
      }
      return xi;
  }

  // --- FEM PATH ---
  if (isFEMBasis(basis_type_)) {
      // CACHING: adjacent dimensions with same n_ele share element index and weights
      int prev_n_ele = -1;
      FEMEvalResult fem;

      for (int i = 0; i < 6; ++i) {
          const int n_ele = div.poly_degrees[i];
          if (n_ele <= 0) {
              xi(i) = xi_star(i);
              prev_n_ele = -1; // reset cache for non-contiguous active dims
              continue;
          }

          if (n_ele != prev_n_ele) {
              fem = evaluateFEMBasis(s_local, div.length, n_ele, basis_type_);
              prev_n_ele = n_ele;
          }

          const int q_dim_start = div.start_q_idx + div.local_q_offsets[i];
          double val = 0.0;
          for (int k = 0; k < fem.num_nodes; ++k) {
              val += fem.weights[k] * q(q_dim_start + fem.first_dof_offset + k);
          }
          xi(i) = val + xi_star(i);
      }
      return xi;
  }

  // --- POLYNOMIAL PATH ---
  double s_norm = s_local / div.length; 
  s_norm = std::max(0.0, std::min(1.0, s_norm));
  const double x_leg = (2.0 * s_norm - 1.0); 

  for (int i = 0; i < 6; ++i) {
    const int degree = div.poly_degrees[i];
    if (degree < 0) {
      xi(i) = xi_star(i);
      continue;
    }

    const int start_idx_global = div.start_q_idx + div.local_q_offsets[i];
    double val = 0.0;
    double P_km1 = 0.0;
    double P_km2 = 0.0;

    for (int k = 0; k <= degree; ++k) {
      double basis_val = 0.0;
      if (basis_type_ == BasisType::Monomial) {
        basis_val = std::pow(s_norm, k);
      } else {
        if (k == 0) basis_val = 1.0;
        else if (k == 1) basis_val = x_leg;
        else {
          basis_val = ((2.0 * k - 1.0) * x_leg * P_km1 - (k - 1.0) * P_km2) / (double)k;
        }
        P_km2 = P_km1;
        P_km1 = basis_val;
      }
      val += basis_val * q(start_idx_global + k);
    }
    xi(i) = val + xi_star(i);
  }
  return xi;
}

// --- COMPUTE STRAIN AND JACOBIAN ---
std::pair<gtsam::Vector6, gtsam::Matrix>
SoftRobotModel::computeStrainAndBasis(double s, const gtsam::Vector& q) const {
  if (q.size() != total_dof_) throw std::runtime_error("q size mismatch.");

  const auto& div = getDivisionForS(s);
  double s_local = s - div.start_s;

  gtsam::Vector6 xi_star = gtsam::Vector6::Zero();
  xi_star(5) = 1.0; 

  gtsam::Vector6 xi = gtsam::Vector6::Zero();
  gtsam::Matrix Phi = gtsam::Matrix::Zero(6, total_dof_);

  if (basis_type_ == BasisType::BSpline) {
      // CACHING OPTIMIZATION
      int prev_n_ctrl = -1;
      int basis_start_idx = 0;
      std::array<double, 4> weights;

      for (int i = 0; i < 6; ++i) {
          int n_ctrl = div.poly_degrees[i];
          if (n_ctrl <= 0) {
              xi(i) = xi_star(i);
              prev_n_ctrl = -1;
              continue;
          }

          // Check Cache
          if (n_ctrl != prev_n_ctrl) {
              const auto& basis = div.bspline_bases[i];
              auto result = basis.evaluate(s_local);
              basis_start_idx = result.first;
              weights = result.second;
              prev_n_ctrl = n_ctrl;
          }

          int q_dim_start = div.start_q_idx + div.local_q_offsets[i];
          double val = 0.0;

          for (size_t k = 0; k < 4; ++k) {
              int q_idx = q_dim_start + basis_start_idx + k;
              double w = weights[k];
              Phi(i, q_idx) = w;
              val += w * q(q_idx);
          }
          xi(i) = val + xi_star(i);
      }
      return {xi, Phi};
  }

  // --- FEM PATH ---
  if (isFEMBasis(basis_type_)) {
      int prev_n_ele = -1;
      FEMEvalResult fem;

      for (int i = 0; i < 6; ++i) {
          const int n_ele = div.poly_degrees[i];
          if (n_ele <= 0) {
              xi(i) = xi_star(i);
              prev_n_ele = -1;
              continue;
          }

          if (n_ele != prev_n_ele) {
              fem = evaluateFEMBasis(s_local, div.length, n_ele, basis_type_);
              prev_n_ele = n_ele;
          }

          const int q_dim_start = div.start_q_idx + div.local_q_offsets[i];
          double val = 0.0;
          for (int k = 0; k < fem.num_nodes; ++k) {
              const int q_idx = q_dim_start + fem.first_dof_offset + k;
              const double w = fem.weights[k];
              Phi(i, q_idx) = w;
              val += w * q(q_idx);
          }
          xi(i) = val + xi_star(i);
      }
      return {xi, Phi};
  }

  // --- POLYNOMIAL PATH ---
  double s_norm = s_local / div.length; 
  s_norm = std::max(0.0, std::min(1.0, s_norm));
  const double x_leg = (2.0 * s_norm - 1.0); 

  for (int i = 0; i < 6; ++i) {
    const int degree = div.poly_degrees[i];
    if (degree < 0) {
      xi(i) = xi_star(i);
      continue;
    }

    const int start_idx_global = div.start_q_idx + div.local_q_offsets[i];
    double val = 0.0;
    double P_km1 = 0.0;
    double P_km2 = 0.0;

    for (int k = 0; k <= degree; ++k) {
      double basis_val = 0.0;
      if (basis_type_ == BasisType::Monomial) {
        basis_val = std::pow(s_norm, k);
      } else {
        if (k == 0) basis_val = 1.0;
        else if (k == 1) basis_val = x_leg;
        else {
          basis_val = ((2.0 * k - 1.0) * x_leg * P_km1 - (k - 1.0) * P_km2) / (double)k;
        }
        P_km2 = P_km1;
        P_km1 = basis_val;
      }

      Phi(i, start_idx_global + k) = basis_val;
      val += basis_val * q(start_idx_global + k);
    }
    xi(i) = val + xi_star(i);
  }

  return {xi, Phi};
}

gtsam::Vector6 SoftRobotModel::computeSegmentMagnus(int segment_idx,
                                                    const gtsam::Vector& q,
                                                    gtsam::Matrix* H_Omega) const {
  if (segment_idx < 0 || segment_idx >= static_cast<int>(node_locations_.size()) - 1)
    throw std::out_of_range("Invalid segment index.");

  const double s_a = node_locations_[segment_idx];
  const double s_b = node_locations_[segment_idx + 1];
  const double h = s_b - s_a;

  if (h <= 1e-12) {
    if (H_Omega) *H_Omega = gtsam::Matrix::Zero(6, total_dof_);
    return gtsam::Vector6::Zero();
  }

  const double sqrt3 = std::sqrt(3.0);
  const double c1 = 0.5 - sqrt3 / 6.0;
  const double c2 = 0.5 + sqrt3 / 6.0;
  const double s1 = s_a + c1 * h;
  const double s2 = s_a + c2 * h;

  const auto [xi1, Phi1] = computeStrainAndBasis(s1, q);
  const auto [xi2, Phi2] = computeStrainAndBasis(s2, q);

  const gtsam::Matrix6 ad_xi1 = adjointMap(xi1);
  const gtsam::Matrix6 ad_xi2 = adjointMap(xi2);

  const double f1 = 0.5 * h;
  const double f2 = (sqrt3 * h * h) / 12.0;

  const gtsam::Vector6 bracket = ad_xi1 * xi2; 
  const gtsam::Vector6 Omega = f1 * (xi1 + xi2) + f2 * bracket;

  if (H_Omega) {
    const gtsam::Matrix term1 = Phi1 + Phi2;
    const gtsam::Matrix term2 = ad_xi1 * Phi2 - ad_xi2 * Phi1;
    *H_Omega = f1 * term1 + f2 * term2; 
  }

  return Omega;
}

} // namespace crest