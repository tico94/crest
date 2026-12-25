/**
 * @file crest_info.cpp
 * @brief Build and machine description: version, setup, linear
 *        solver of each estimator, GTSAM version string and config.h macros, Eigen and TBB
 *        versions, compiler and flags, OS, architecture, CPU model, GLIBC_TUNABLES. JSON on stdout.
 *
 * Usage: crest_info [--compact]
 */
#include <iostream>
#include <string>

#include "crest/run/EstimationRun.h"

int main(int argc, char** argv) {
  const bool compact = argc > 1 && std::string(argv[1]) == "--compact";
  std::cout << crest::run::infoJson(compact ? -1 : 1) << "\n";
  return 0;
}
