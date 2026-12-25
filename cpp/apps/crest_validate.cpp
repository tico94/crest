/**
 * @file crest_validate.cpp
 * @brief Association validator for a measurement set (docs/measurements.md).
 *
 * Usage: crest_validate MEASUREMENTS.json --method proposed|baseline [--nodes N] [--divisions D]
 *
 * Prints one warning per measurement that the method attaches to a node farther than 1e-9 m away
 * (positions and poses for both methods, strain readings for the baseline), naming the node of
 * each method. N defaults to the set's validator_nodes, else 11; D defaults to 1. Exit status: 0
 * (warnings are not errors), 1 on a malformed set, 2 on a usage error.
 */
#include <iostream>
#include <string>

#include "crest/io/MeasurementSetIO.h"
#include "crest/synth/Association.h"

namespace {
int usage() {
  std::cerr << "usage: crest_validate MEASUREMENTS.json --method proposed|baseline [--nodes N] [--divisions D]\n";
  return 2;
}
}  // namespace

int main(int argc, char** argv) {
  std::string path, method;
  int nodes = -1, divisions = 1;
  try {
    for (int i = 1; i < argc; ++i) {
      const std::string a = argv[i];
      if (a == "--method" && i + 1 < argc) method = argv[++i];
      else if (a == "--nodes" && i + 1 < argc) nodes = std::stoi(argv[++i]);
      else if (a == "--divisions" && i + 1 < argc) divisions = std::stoi(argv[++i]);
      else if (!a.empty() && a[0] == '-') return usage();
      else if (path.empty()) path = a;
      else return usage();
    }
  } catch (const std::exception&) {
    return usage();
  }
  if (path.empty() || (method != "proposed" && method != "baseline")) return usage();
  try {
    const auto set = crest::io::readMeasurementSet(path);
    if (nodes < 0) nodes = set.validator_nodes ? *set.validator_nodes : 11;
    const auto m = method == "proposed" ? crest::synth::Method::Proposed : crest::synth::Method::Baseline;
    const auto warnings = crest::synth::validateAssociation(set, m, nodes, divisions);
    std::cout << "association check (" << method << ", " << nodes << " nodes, " << divisions
              << " division(s)): " << warnings.size() << " warning(s)\n";
    for (const auto& w : warnings) std::cout << "  warning: " << w.message << "\n";
  } catch (const std::exception& e) {
    std::cerr << "crest_validate: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
