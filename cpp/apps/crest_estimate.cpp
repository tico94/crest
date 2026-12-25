/**
 * @file crest_estimate.cpp
 * @brief Estimation runner of.
 *
 * Usage: crest_estimate REQUEST.json [--overwrite]
 *        crest_estimate --version
 *
 * REQUEST.json follows schema crest/estimate/v1 (docs/estimation.md); relative paths in it are
 * taken relative to the directory of REQUEST.json. The pipeline, the outputs, and the validator
 * warnings are described in crest/run/EstimationRun.h. Exit status: 0 on success, 1 on an error,
 * 2 on a usage error.
 */
#include <iostream>
#include <string>

#include "crest/BuildInfo.h"
#include "crest/run/EstimationRun.h"

int main(int argc, char** argv) {
  std::string path;
  bool overwrite = false;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--overwrite") overwrite = true;
    else if (a == "--version") {
      std::cout << "crest_estimate " << crest::build::kVersion << " (" << crest::build::kSetup << " setup, GTSAM "
                << crest::build::kGtsamVersion << ")\n";
      return 0;
    } else if (!a.empty() && a[0] == '-') {
      std::cerr << "usage: crest_estimate REQUEST.json [--overwrite]\n       crest_estimate --version\n";
      return 2;
    } else if (path.empty()) path = a;
    else {
      std::cerr << "usage: crest_estimate REQUEST.json [--overwrite]\n       crest_estimate --version\n";
      return 2;
    }
  }
  if (path.empty()) {
    std::cerr << "usage: crest_estimate REQUEST.json [--overwrite]\n       crest_estimate --version\n";
    return 2;
  }
  try {
    auto req = crest::run::readEstimationRequest(path);
    if (overwrite) req.overwrite = true;
    const auto sum = crest::run::runEstimation(req);
    std::cout << "crest_estimate: " << sum.n_runs << " runs, " << sum.n_warnings << " association warning(s); outputs in "
              << sum.output_directory << "\n";
  } catch (const std::exception& e) {
    std::cerr << "crest_estimate: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
