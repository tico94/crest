/**
 * @file crest_dump.cpp
 * @brief Print a file of (or a measurement set) as JSON
 *. Used to cross-check the Python readers.
 *
 * Usage: crest_dump --format FORMAT [--pretty] FILE
 *
 * FORMAT is one of gt_batch (a), gt_single (b), exp_positions (c), exp_posdir (d), estimate (e),
 * performance (f), measurements (crest/measurements/v1). The JSON layout of each format is defined
 * in docs/data_formats.md, Section "crest_dump output", and is produced identically by
 * crest.io.binary.dump_dict in Python. Doubles are printed with round-trip precision; NaN and
 * infinities, which JSON cannot represent, are printed as the strings "NaN", "Infinity", and
 * "-Infinity". Experimental files are checked for their placeholder rotations and strains,
 * and only their positions (and tip directions) are printed.
 *
 * Exit status: 0 on success, 1 on a malformed file, 2 on a usage error.
 */
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "crest/io/FileFormats.h"
#include "crest/io/MeasurementSetIO.h"

namespace {

using ojson = nlohmann::ordered_json;
using namespace crest::io;

ojson num(double v) {
  if (std::isnan(v)) return "NaN";
  if (std::isinf(v)) return v > 0 ? "Infinity" : "-Infinity";
  return v;
}

template <typename Container>
ojson nums(const Container& c) {
  ojson a = ojson::array();
  for (double v : c) a.push_back(num(v));
  return a;
}

ojson recordsFull(const std::vector<Record152>& records) {
  ojson s = ojson::array(), p = ojson::array(), R = ojson::array(), strain = ojson::array();
  for (const auto& r : records) {
    s.push_back(num(r.s));
    p.push_back(nums(r.p));
    R.push_back(nums(r.R));
    strain.push_back(nums(r.strain));
  }
  ojson o = ojson::object();
  o["n_samples"] = records.size();
  o["s"] = s;
  o["p"] = p;
  o["R"] = R;
  o["strain"] = strain;
  return o;
}

ojson recordsPositions(const std::vector<Record152>& records, int32_t run_id) {
  const std::string bad = checkExperimentalPlaceholders(records);
  if (!bad.empty()) throw std::runtime_error("run " + std::to_string(run_id) + ", " + bad + "");
  ojson s = ojson::array(), p = ojson::array();
  for (const auto& r : records) {
    s.push_back(num(r.s));
    p.push_back(nums(r.p));
  }
  ojson o = ojson::object();
  o["n_samples"] = records.size();
  o["s"] = s;
  o["p"] = p;
  return o;
}

ojson dump(const std::string& format, const std::string& path) {
  ojson out = ojson::object();
  out["format"] = format;
  if (format == "measurements") {
    const MeasurementSet set = readMeasurementSet(path);
    // Re-emit the canonical serialization, parsed, so that the output is the C++ reading.
    ojson parsed = ojson::parse(serializeMeasurementSet(set));
    out["content"] = parsed;
    return out;
  }
  const std::string bytes = readFileBytes(path);
  if (format == "gt_batch") {
    const GtBatch b = parseGtBatch(bytes);
    ojson runs = ojson::array();
    for (const auto& r : b.runs) {
      ojson jr = ojson::object();
      jr["run_id"] = r.run_id;
      jr.update(recordsFull(r.records));
      runs.push_back(jr);
    }
    out["runs"] = runs;
  } else if (format == "gt_single") {
    out.update(recordsFull(parseGtSingle(bytes)));
  } else if (format == "exp_positions") {
    const GtBatch b = parseGtBatch(bytes);
    ojson runs = ojson::array();
    for (const auto& r : b.runs) {
      ojson jr = ojson::object();
      jr["run_id"] = r.run_id;
      jr.update(recordsPositions(r.records, r.run_id));
      runs.push_back(jr);
    }
    out["runs"] = runs;
  } else if (format == "exp_posdir") {
    const ExpBatch b = parseExpBatch(bytes);
    ojson runs = ojson::array();
    for (const auto& r : b.runs) {
      ojson jr = ojson::object();
      jr["run_id"] = r.run_id;
      jr.update(recordsPositions(r.records, r.run_id));
      jr["has_tip_direction"] = r.has_tip_direction == 1;
      jr["tip_direction"] = nums(r.tip_direction);
      runs.push_back(jr);
    }
    out["runs"] = runs;
  } else if (format == "estimate") {
    const EstimateBatch b = parseEstimateBatch(bytes);
    ojson runs = ojson::array();
    for (const auto& r : b.runs) {
      ojson jr = ojson::object();
      jr["run_id"] = r.run_id;
      jr["active_indices"] = r.active_indices;
      jr.update(recordsFull(r.records));
      runs.push_back(jr);
    }
    out["runs"] = runs;
  } else if (format == "performance") {
    const PerformanceFile f = parsePerformanceFile(bytes);
    out["entry_bytes"] = f.entry_bytes;
    ojson entries = ojson::array();
    for (const auto& e : f.entries) {
      ojson je = ojson::object();
      je["N_nodes"] = e.N_nodes;
      je["N_measurements"] = e.N_measurements ? ojson(*e.N_measurements) : ojson(nullptr);
      for (size_t i = 0; i < e.values.size(); ++i) je[performanceFieldNames()[i]] = num(e.values[i]);
      entries.push_back(je);
    }
    out["entries"] = entries;
    if (f.per_run) {
      ojson pr = ojson::array();
      for (const auto& p : *f.per_run) {
        pr.push_back({{"avg_pos_err_pct", num(p.avg_pos_err_pct)},
                      {"iterations", num(p.iterations)},
                      {"tip_rot_err_deg", num(p.tip_rot_err_deg)}});
      }
      out["per_run"] = pr;
    } else {
      out["per_run"] = nullptr;
    }
  } else {
    throw std::invalid_argument("unknown format \"" + format +
                                "\" (gt_batch, gt_single, exp_positions, exp_posdir, estimate, "
                                "performance, measurements)");
  }
  return out;
}

int usage() {
  std::cerr << "usage: crest_dump --format FORMAT [--pretty] FILE\n"
               "FORMAT: gt_batch | gt_single | exp_positions | exp_posdir | estimate | performance | measurements\n";
  return 2;
}

}  // namespace

int main(int argc, char** argv) {
  std::string format, path;
  bool pretty = false;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--format" && i + 1 < argc) {
      format = argv[++i];
    } else if (a == "--pretty") {
      pretty = true;
    } else if (a == "-h" || a == "--help") {
      usage();
      return 0;
    } else if (!a.empty() && a[0] == '-') {
      return usage();
    } else if (path.empty()) {
      path = a;
    } else {
      return usage();
    }
  }
  if (format.empty() || path.empty()) return usage();
  try {
    const ojson out = dump(format, path);
    std::cout << out.dump(pretty ? 2 : -1) << "\n";
  } catch (const std::invalid_argument& e) {
    std::cerr << "crest_dump: " << e.what() << "\n";
    return 2;
  } catch (const std::exception& e) {
    std::cerr << "crest_dump: " << path << ": " << e.what() << "\n";
    return 1;
  }
  return 0;
}
