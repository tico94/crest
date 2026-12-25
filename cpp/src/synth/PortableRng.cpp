#include "crest/synth/PortableRng.h"

#include <cmath>

namespace crest::synth {

double portableUniform(uint32_t a, uint32_t b) {
  // (a >> 6) and (b >> 6) have 26 bits each: k = hi * 2^26 + lo is an integer below 2^52, k + 0.5
  // fits in 53 bits, and the scaling is by a power of two. Every operation is exact.
  const double hi = static_cast<double>(a >> 6);
  const double lo = static_cast<double>(b >> 6);
  return (hi * 67108864.0 + lo + 0.5) * (1.0 / 4503599627370496.0);
}

double PortableNormalStream::nextUniform() {
  const uint32_t a = static_cast<uint32_t>(gen_());
  const uint32_t b = static_cast<uint32_t>(gen_());
  return portableUniform(a, b);
}

double PortableNormalStream::next() {
  ++count_;
  if (has_spare_) {
    has_spare_ = false;
    return spare_;
  }
  const double u1 = nextUniform();
  const double u2 = nextUniform();
  const double r = std::sqrt(-2.0 * std::log(u1));
  const double theta = kTwoPi * u2;
  spare_ = r * std::sin(theta);
  has_spare_ = true;
  return r * std::cos(theta);
}

}  // namespace crest::synth
