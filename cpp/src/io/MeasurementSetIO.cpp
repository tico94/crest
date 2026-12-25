#include "crest/io/MeasurementSetIO.h"

#include <cmath>
#include <set>
#include <stdexcept>

#include <nlohmann/json.hpp>

#include "crest/io/FileFormats.h"

namespace crest::io {
namespace {

using json = nlohmann::ordered_json;  // keeps the key order of generator blocks

[[noreturn]] void fail(const std::string& where, const std::string& what) {
  throw std::runtime_error("measurement set: " + where + ": " + what);
}

const json& member(const json& obj, const char* key, const std::string& where) {
  if (!obj.is_object()) fail(where, "expected an object");
  const auto it = obj.find(key);
  if (it == obj.end()) fail(where, std::string("missing key \"") + key + "\"");
  return *it;
}

void requireKeys(const json& obj, const std::set<std::string>& allowed, const std::string& where) {
  for (auto it = obj.begin(); it != obj.end(); ++it) {
    if (!allowed.count(it.key())) fail(where, "unknown key \"" + it.key() + "\"");
  }
}

double number(const json& j, const std::string& where) {
  if (!j.is_number()) fail(where, "expected a number");
  const double v = j.get<double>();
  if (!std::isfinite(v)) fail(where, "non-finite number");
  return v;
}

int64_t integer(const json& j, const std::string& where) {
  if (!j.is_number_integer()) fail(where, "expected an integer");
  return j.get<int64_t>();
}

std::string text(const json& j, const std::string& where) {
  if (!j.is_string()) fail(where, "expected a string");
  return j.get<std::string>();
}

std::vector<double> numbers(const json& j, size_t n, const std::string& where) {
  if (!j.is_array() || j.size() != n) fail(where, "expected an array of " + std::to_string(n) + " numbers");
  std::vector<double> out;
  out.reserve(n);
  for (size_t i = 0; i < n; ++i) out.push_back(number(j[i], where + "[" + std::to_string(i) + "]"));
  return out;
}

MeasurementType parseType(const std::string& t, const std::string& where) {
  if (t == "position") return MeasurementType::Position;
  if (t == "pose") return MeasurementType::Pose;
  if (t == "strain") return MeasurementType::Strain;
  fail(where, "unknown measurement type \"" + t + "\" (position, pose, strain)");
}

}  // namespace

const char* toString(MeasurementType type) {
  switch (type) {
    case MeasurementType::Position: return "position";
    case MeasurementType::Pose: return "pose";
    case MeasurementType::Strain: return "strain";
  }
  return "?";
}

size_t valueSize(MeasurementType type) {
  switch (type) {
    case MeasurementType::Position: return 3;
    case MeasurementType::Pose: return 12;
    case MeasurementType::Strain: return 6;
  }
  return 0;
}

size_t sigmaSize(MeasurementType type) { return type == MeasurementType::Position ? 3 : 6; }

void validateMeasurementSet(const MeasurementSet& set) {
  if (set.scenario.empty()) fail("scenario", "empty");
  if (set.rng_mode != "paper" && set.rng_mode != "portable" && set.rng_mode != "none") {
    fail("rng.mode", "must be paper, portable, or none");
  }
  if ((set.rng_mode == "none") == set.rng_seed.has_value()) {
    fail("rng.seed", "required for paper and portable mode, absent for none");
  }
  if (set.validator_nodes && *set.validator_nodes < 2) fail("validator_nodes", "must be at least 2");
  std::set<int32_t> ids;
  for (size_t r = 0; r < set.runs.size(); ++r) {
    const auto& run = set.runs[r];
    const std::string where = "runs[" + std::to_string(r) + "]";
    if (!ids.insert(run.run_id).second) fail(where + ".run_id", "duplicate run id " + std::to_string(run.run_id));
    if (!std::isfinite(run.L) || run.L <= 0.0) fail(where + ".L", "must be finite and positive");
    for (size_t m = 0; m < run.measurements.size(); ++m) {
      const auto& meas = run.measurements[m];
      const std::string wm = where + ".measurements[" + std::to_string(m) + "]";
      if (!std::isfinite(meas.s) || meas.s < 0.0 || meas.s > run.L) {
        fail(wm + ".s", "arclength outside [0, L]");
      }
      if (meas.value.size() != valueSize(meas.type)) fail(wm + ".value", "wrong size");
      if (meas.sigma.size() != sigmaSize(meas.type)) fail(wm + ".sigma", "wrong size");
      for (double v : meas.value) {
        if (!std::isfinite(v)) fail(wm + ".value", "non-finite number");
      }
      for (double v : meas.sigma) {
        if (!std::isfinite(v) || v <= 0.0) fail(wm + ".sigma", "must be finite and positive");
      }
    }
  }
}

MeasurementSet parseMeasurementSet(const std::string& json_text) {
  json root;
  try {
    root = json::parse(json_text);
  } catch (const json::parse_error& e) {
    throw std::runtime_error(std::string("measurement set: invalid JSON: ") + e.what());
  }
  requireKeys(root, {"schema", "scenario", "rng", "validator_nodes", "dataset", "generator", "runs"}, "$");
  if (text(member(root, "schema", "$"), "$.schema") != kMeasurementSetSchema) {
    fail("$.schema", std::string("expected \"") + kMeasurementSetSchema + "\"");
  }
  MeasurementSet set;
  set.scenario = text(member(root, "scenario", "$"), "$.scenario");

  const json& rng = member(root, "rng", "$");
  requireKeys(rng, {"mode", "seed"}, "$.rng");
  set.rng_mode = text(member(rng, "mode", "$.rng"), "$.rng.mode");
  const json& seed = member(rng, "seed", "$.rng");
  if (!seed.is_null()) {
    const int64_t s = integer(seed, "$.rng.seed");
    if (s < 0 || s > static_cast<int64_t>(UINT32_MAX)) fail("$.rng.seed", "outside [0, 2^32 - 1]");
    set.rng_seed = static_cast<uint32_t>(s);
  }

  if (root.contains("validator_nodes") && !root["validator_nodes"].is_null()) {
    set.validator_nodes = static_cast<int32_t>(integer(root["validator_nodes"], "$.validator_nodes"));
  }
  if (root.contains("dataset") && !root["dataset"].is_null()) {
    const json& ds = root["dataset"];
    requireKeys(ds, {"name", "sha256"}, "$.dataset");
    set.dataset = text(member(ds, "name", "$.dataset"), "$.dataset.name");
    const json& sha = member(ds, "sha256", "$.dataset");
    if (!sha.is_null()) set.dataset_sha256 = text(sha, "$.dataset.sha256");
  }

  if (root.contains("generator") && !root["generator"].is_null()) {
    const json& g = root["generator"];
    if (!g.is_object()) fail("$.generator", "expected an object of strings");
    for (auto it = g.begin(); it != g.end(); ++it) {
      set.generator.emplace_back(it.key(), text(it.value(), "$.generator." + it.key()));
    }
  }

  const json& runs = member(root, "runs", "$");
  if (!runs.is_array()) fail("$.runs", "expected an array");
  for (size_t r = 0; r < runs.size(); ++r) {
    const std::string where = "$.runs[" + std::to_string(r) + "]";
    const json& jr = runs[r];
    requireKeys(jr, {"run_id", "L", "active_indices", "measurements"}, where);
    RunMeasurements run;
    run.run_id = static_cast<int32_t>(integer(member(jr, "run_id", where), where + ".run_id"));
    run.L = number(member(jr, "L", where), where + ".L");
    const json& act = member(jr, "active_indices", where);
    if (!act.is_array()) fail(where + ".active_indices", "expected an array");
    for (size_t i = 0; i < act.size(); ++i) {
      run.active_indices.push_back(
          static_cast<int32_t>(integer(act[i], where + ".active_indices[" + std::to_string(i) + "]")));
    }
    const json& ms = member(jr, "measurements", where);
    if (!ms.is_array()) fail(where + ".measurements", "expected an array");
    for (size_t m = 0; m < ms.size(); ++m) {
      const std::string wm = where + ".measurements[" + std::to_string(m) + "]";
      const json& jm = ms[m];
      requireKeys(jm, {"type", "s", "value", "sigma"}, wm);
      MeasurementRecord rec;
      rec.type = parseType(text(member(jm, "type", wm), wm + ".type"), wm + ".type");
      rec.s = number(member(jm, "s", wm), wm + ".s");
      const json& jv = member(jm, "value", wm);
      if (rec.type == MeasurementType::Pose) {
        requireKeys(jv, {"R", "t"}, wm + ".value");
        const json& jR = member(jv, "R", wm + ".value");
        if (!jR.is_array() || jR.size() != 3) fail(wm + ".value.R", "expected 3 rows");
        for (size_t i = 0; i < 3; ++i) {
          const auto row = numbers(jR[i], 3, wm + ".value.R[" + std::to_string(i) + "]");
          rec.value.insert(rec.value.end(), row.begin(), row.end());
        }
        const auto t = numbers(member(jv, "t", wm + ".value"), 3, wm + ".value.t");
        rec.value.insert(rec.value.end(), t.begin(), t.end());
      } else {
        rec.value = numbers(jv, valueSize(rec.type), wm + ".value");
      }
      rec.sigma = numbers(member(jm, "sigma", wm), sigmaSize(rec.type), wm + ".sigma");
      run.measurements.push_back(std::move(rec));
    }
    set.runs.push_back(std::move(run));
  }
  validateMeasurementSet(set);
  return set;
}

std::string serializeMeasurementSet(const MeasurementSet& set) {
  validateMeasurementSet(set);
  using ojson = nlohmann::ordered_json;  // keys in the documented order
  ojson root = ojson::object();
  root["schema"] = kMeasurementSetSchema;
  root["scenario"] = set.scenario;
  root["rng"] = {{"mode", set.rng_mode}, {"seed", set.rng_seed ? ojson(*set.rng_seed) : ojson(nullptr)}};
  root["validator_nodes"] = set.validator_nodes ? ojson(*set.validator_nodes) : ojson(nullptr);
  if (set.dataset) {
    root["dataset"] = {{"name", *set.dataset},
                       {"sha256", set.dataset_sha256 ? ojson(*set.dataset_sha256) : ojson(nullptr)}};
  } else {
    root["dataset"] = nullptr;
  }
  if (set.generator.empty()) {
    root["generator"] = nullptr;
  } else {
    ojson g = ojson::object();
    for (const auto& [k, v] : set.generator) g[k] = v;
    root["generator"] = g;
  }
  ojson runs = ojson::array();
  for (const auto& run : set.runs) {
    ojson jr = ojson::object();
    jr["run_id"] = run.run_id;
    jr["L"] = run.L;
    jr["active_indices"] = run.active_indices;
    ojson ms = ojson::array();
    for (const auto& m : run.measurements) {
      ojson jm = ojson::object();
      jm["type"] = toString(m.type);
      jm["s"] = m.s;
      if (m.type == MeasurementType::Pose) {
        ojson R = ojson::array();
        for (size_t i = 0; i < 3; ++i) R.push_back({m.value[3 * i], m.value[3 * i + 1], m.value[3 * i + 2]});
        jm["value"] = {{"R", R}, {"t", {m.value[9], m.value[10], m.value[11]}}};
      } else {
        jm["value"] = m.value;
      }
      jm["sigma"] = m.sigma;
      ms.push_back(std::move(jm));
    }
    jr["measurements"] = std::move(ms);
    runs.push_back(std::move(jr));
  }
  root["runs"] = std::move(runs);
  return root.dump(2) + "\n";
}

MeasurementSet readMeasurementSet(const std::string& path) { return parseMeasurementSet(readFileBytes(path)); }

void writeMeasurementSet(const std::string& path, const MeasurementSet& set) {
  writeFileBytes(path, serializeMeasurementSet(set));
}

}  // namespace crest::io
