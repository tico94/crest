/**
 * @file crest_synthesize.cpp
 * @brief Measurement synthesis.
 *
 * Usage:
 *   crest_synthesize REQUEST.json -o MEASUREMENTS.json [--check proposed|baseline]...
 *   crest_synthesize --detect-paper-position-order
 *   crest_synthesize --build-info
 *
 * REQUEST.json follows the schema crest/synthesis/v1; relative dataset paths are resolved against
 * the working directory. `--check METHOD` runs the association validator for that
 * method on the new set and prints its warnings (the set is written either way).
 * `--detect-paper-position-order` prints the axis order in which perturbPoint3, as
 * compiled in this binary, assigns its three draws.
 *
 * Exit status: 0 on success, 1 on an error in the request or the data, 2 on a usage error.
 */
#include <iostream>
#include <string>
#include <vector>

#include "crest/io/MeasurementSetIO.h"
#include "crest/synth/Association.h"
#include "crest/synth/Synthesis.h"

namespace {
int usage() {
  std::cerr << "usage: crest_synthesize REQUEST.json -o MEASUREMENTS.json [--check proposed|baseline]...\n"
               "       crest_synthesize --detect-paper-position-order\n"
               "       crest_synthesize --build-info\n";
  return 2;
}
}  // namespace

int main(int argc, char** argv) {
  std::string request, out;
  std::vector<crest::synth::Method> checks;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--detect-paper-position-order") {
      const std::string order = crest::synth::detectPaperPositionDrawOrder();
      std::cout << (order.empty() ? "none" : order) << "\n";
      return order.empty() ? 1 : 0;
    } else if (a == "--build-info") {
      for (const auto& [k, v] : crest::synth::buildDescription()) std::cout << k << ": " << v << "\n";
      return 0;
    } else if (a == "-o" && i + 1 < argc) {
      out = argv[++i];
    } else if (a == "--check" && i + 1 < argc) {
      const std::string m = argv[++i];
      if (m == "proposed") checks.push_back(crest::synth::Method::Proposed);
      else if (m == "baseline") checks.push_back(crest::synth::Method::Baseline);
      else return usage();
    } else if (a == "-h" || a == "--help") {
      usage();
      return 0;
    } else if (!a.empty() && a[0] == '-') {
      return usage();
    } else if (request.empty()) {
      request = a;
    } else {
      return usage();
    }
  }
  if (request.empty() || out.empty()) return usage();
  try {
    const auto req = crest::synth::readSynthesisRequest(request);
    const auto set = crest::synth::synthesize(req);
    crest::io::writeMeasurementSet(out, set);
    size_t n_meas = 0;
    for (const auto& r : set.runs) n_meas += r.measurements.size();
    std::cout << "crest_synthesize: " << set.runs.size() << " runs, " << n_meas << " measurements -> " << out << "\n";
    for (const auto method : checks) {
      const auto warnings = crest::synth::validateAssociation(set, method, req.nodes);
      std::cout << "association check (" << crest::synth::toString(method) << ", " << req.nodes
                << " nodes): " << warnings.size() << " warning(s)\n";
      for (const auto& w : warnings) std::cout << "  warning: " << w.message << "\n";
    }
  } catch (const std::exception& e) {
    std::cerr << "crest_synthesize: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
