#pragma once
/**
 * @file SoftRobotModel.h
 * @brief Geometric Variable Strain (GVS) model of the backbone: strain bases, node grid, and the
 *        fourth-order Magnus expansion between consecutive nodes (estimation core).
 *
 * Conventions: backbone g(s) in SE(3) with g' = g xi^ (right
 * multiplication) [Ticozzi2026, Eq. (1)]; strain xi = [k; p], angular components first; reference
 * strain xi* = [0,0,0,0,0,1] (straight, unstretched rod along local +z) [Ticozzi2026, Eq. (4)].
 * The strain field is parameterized as xi(s) = Phi_xi(s) q + xi* [Ticozzi2026, Eq. (4)]
 * (GVS: [Renda2020], [Mathew2025]). Citation keys: docs/citing.md.
 * References: [Ticozzi2026], [Mathew2025], [Mathew2026], [Magnus1954], [Sola2018] (entries: docs/citing.md).
 */

#include <vector>
#include <utility>
#include <memory>

#include <gtsam/base/Matrix.h>
#include <gtsam/base/Vector.h>

namespace crest {

/**
 * @brief Strain basis of each component of xi.
 *
 * The integer stored per component in DivisionParams::poly_degrees means: polynomial degree d
 * (Monomial, Legendre; d+1 coefficients; d < 0 fixes the component to xi*), number of control
 * points n >= 4 (cubic BSpline with a clamped uniform knot vector; n <= 0 fixes it), or number of
 * elements n_e (FEM; n_e+1, 2n_e+1, 3n_e+1 coefficients; n_e <= 0 fixes it). Monomials use the
 * normalized arclength s/L_div in [0,1]; Legendre polynomials use 2 s/L_div - 1 with the three-term
 * recurrence. FEM coefficients are nodal strain offsets from xi*.
 */
enum class BasisType {
  Monomial,      ///< s^k on the normalized division arclength
  Legendre,      ///< P_k(2s - 1) on the normalized division arclength
  BSpline,       ///< cubic B-spline, clamped uniform knots
  FEMLinear,     // Local FEM basis: linear 2-node elements  (DoF/mode = n_ele + 1)
  FEMQuadratic,  // Local FEM basis: quadratic 3-node elements (DoF/mode = 2*n_ele + 1)
  FEMCubic       // Local FEM basis: cubic 4-node elements   (DoF/mode = 3*n_ele + 1)
};

/// Configuration of one continuous division of the backbone (each division has its own basis
/// coefficients and a uniform node grid; the last node of a division is the first of the next).
struct DivisionParams {
    double length;                      // Physical length of this division [m]
    int num_nodes;                      // Number of estimation nodes in this division (min 2)
    
    // NOTE:
    // For Monomial/Legendre: values represent Polynomial Degree (e.g., 4 = s^4)
    //   degree d  → d+1 coefficients; -1 = fix DOF to reference xi_star
    // For BSpline: values represent Number of Control Points (N >= 4 for cubic)
    //   n <= 0 = fix DOF to reference xi_star
    // For FEMLinear/FEMQuadratic/FEMCubic: values represent Number of Elements (n_ele)
    //   DoF/mode = n_ele+1 / 2*n_ele+1 / 3*n_ele+1; n_ele <= 0 = fix DOF
    std::vector<int> poly_degrees;      // Size 6
};

/**
 * @brief Strain parameterization and Magnus integration over a node grid.
 *
 * The coefficient vector q stacks the divisions in order; within a division, contiguous blocks per
 * strain component in the order [k_x, k_y, k_z, p_x, p_y, p_z]. Nodes are uniform
 * within each division; the last node of every division is set to its end arclength.
 */
class SoftRobotModel {
public:
  /// @brief Build the node grid and the coefficient layout.
  /// @throws std::invalid_argument for an empty division list, fewer than 2 nodes in a division, a
  ///         non-positive length, a degree vector of size other than 6, or a B-spline with 1 to 3
  ///         control points.
  SoftRobotModel(const std::vector<DivisionParams>& divisions,
                 BasisType basis_type);

  /**
   * @brief Fourth-order Magnus approximation of the relative twist over segment [s_i, s_{i+1}].
   *
   * Omega = (h/2)(xi_a + xi_b) + (sqrt(3) h^2 / 12) ad_{xi_a} xi_b, with xi_a, xi_b evaluated at
   * the two Gauss-Legendre nodes s_i + (1/2 -+ sqrt(3)/6) h [Ticozzi2026, Eq. (8)]; it
   * approximates the series of [Ticozzi2026, Eq. (3)] ([Magnus1954]), and g_{i+1} = g_i Exp(Omega)
   * [Ticozzi2026, Eq. (7)].
   * @param segment_idx index i of the segment, 0 <= i <= getNumNodes()-2
   * @param q           strain coefficients (size getDOF())
   * @param H_Omega     if not null, receives dOmega/dq (6 x getDOF()), obtained by differentiating
   *                    the quadrature above: (h/2)(Phi_a + Phi_b) + (sqrt(3) h^2/12)(ad_{xi_a} Phi_b
   *                    - ad_{xi_b} Phi_a) ([Mathew2026] derives dOmega/dq for the GVS model)
   * @return Omega in se(3), ordering [angular; linear]; zero for a segment shorter than 1e-12
   */
  gtsam::Vector6 computeSegmentMagnus(int segment_idx,
                                      const gtsam::Vector& q,
                                      gtsam::Matrix* H_Omega = nullptr) const;

  /// @name Accessors
  /// getDOF(): size S of q; getNodes(): node arclengths s_0 = 0, ..., s_N = L.
  ///@{
  int getDOF() const { return total_dof_; }
  int getNumNodes() const { return static_cast<int>(node_locations_.size()); }
  double getTotalLength() const { return node_locations_.back(); }
  const std::vector<double>& getNodes() const { return node_locations_; }
  BasisType getBasisType() const { return basis_type_; }
  ///@}

  /// @brief Strain xi(s) = Phi_xi(s) q + xi* and the basis matrix Phi_xi(s) (6 x getDOF())
  ///        [Ticozzi2026, Eq. (4)]. The local arclength is clamped to its division; s < 0 throws
  ///        std::out_of_range, and s >= L - 1e-9 is evaluated in the last division (clamped).
  std::pair<gtsam::Vector6, gtsam::Matrix> computeStrainAndBasis(double s, const gtsam::Vector& q) const;

  /// @brief Strain xi(s) only, same arithmetic as computeStrainAndBasis without forming Phi.
  gtsam::Vector6 computeStrain(double s, const gtsam::Vector& q) const;

private:
  // --- Internal B-Spline Helper Class ---
  class BSplineHelper {
  public:
      int p; // Degree of each spline (usually 3)
      int n; // Number of control points
      std::vector<double> knots;

      BSplineHelper() = default;
      BSplineHelper(int degree, int num_control_points, double length);

      // Returns the indices of the active control points and their corresponding basis weights
      // pair: {start_index, weights_vector}
      std::pair<int, std::array<double, 4>> evaluate(double s_local) const;
  };

  // Internal helper struct to manage division data
  struct DivisionInternal {
      double start_s;       // Global start arclength
      double end_s;         // Global end arclength
      double length;        // Length of division
      int start_q_idx;      // Start index in the global coeff vector
      int dof;              // Number of coeffs in this division
      std::vector<int> poly_degrees; // Degrees (or Num Ctrl Pts for Splines)
      std::vector<int> local_q_offsets; // Offsets for each of the 6 dimensions within this division
      
      // NEW: Store pre-computed B-Spline bases for each of the 6 dimensions
      std::vector<BSplineHelper> bspline_bases; 
  };

  std::vector<double> node_locations_;
  std::vector<DivisionInternal> divisions_;
  
  int total_dof_{0};
  BasisType basis_type_; 
  
  // Helper to find which division a global 's' falls into
  const DivisionInternal& getDivisionForS(double s) const;
  
  // Helper to find which division a global segment index belongs to
  const DivisionInternal& getDivisionForSegment(int segment_idx) const;
};

} // namespace crest