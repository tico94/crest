#pragma once
/**
 * @file PortableRng.h
 * @brief Portable normal random numbers, RNG mode "portable".
 *
 * Algorithm (portable-v1):
 * 1. Raw words: std::mt19937 seeded with the 32-bit seed (std::mt19937 is fully specified by the
 *    C++ standard, unlike std::normal_distribution).
 * 2. Uniforms on (0, 1): two consecutive words a, b give
 *       u = ((a >> 6) * 2^26 + (b >> 6) + 0.5) * 2^-52,
 *    the midpoint of one of 2^52 equal cells: exact in double arithmetic (k + 0.5 with k < 2^52
 *    needs 53 bits) and never 0 or 1.
 * 3. Normals by the Box-Muller transform: two consecutive uniforms u1, u2 give
 *       z1 = sqrt(-2 log u1) cos(2 pi u2),  z2 = sqrt(-2 log u1) sin(2 pi u2),
 *    with 2 pi the double 6.283185307179586. Both values are used, z1 first; the stream is not
 *    restarted between measurements, sensors, or runs.
 * Steps 1 and 2 are exact on every platform. Step 3 depends on the rounding of log, cos, and sin
 * in the platform math library (a few ulp at most, measured by the cross-platform report).
 */

#include <cstdint>
#include <random>

namespace crest::synth {

/// Identifier of the algorithm above, recorded in measurement sets.
inline constexpr const char* kPortableAlgorithm = "portable-v1";

/// 2 pi as used by the Box-Muller step.
inline constexpr double kTwoPi = 6.283185307179586;

/// Uniform on (0, 1) from two raw words (step 2), exact.
double portableUniform(uint32_t a, uint32_t b);

/// Stream of standard normal draws (steps 1 to 3).
class PortableNormalStream {
 public:
  explicit PortableNormalStream(uint32_t seed) : gen_(seed) {}

  /// Next uniform (consumes two raw words).
  double nextUniform();

  /// Next standard normal draw.
  double next();

  /// Number of normals drawn so far.
  uint64_t count() const { return count_; }

 private:
  std::mt19937 gen_;
  bool has_spare_{false};
  double spare_{0.0};
  uint64_t count_{0};
};

}  // namespace crest::synth
