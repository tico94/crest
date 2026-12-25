#include "crest/synth/Synthesis.h"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>

#include <nlohmann/json.hpp>

#include "crest/BuildInfo.h"
#include "crest/io/BatchIO.h"
#include "crest/io/FileFormats.h"
#include "crest/synth/BatchUtils.h"
#include "crest/synth/PortableRng.h"

namespace crest::synth {
namespace {

using json = nlohmann::ordered_json;

[[noreturn]] void fail(const std::string& where, const std::string& what) {
  throw std::runtime_error("synthesis request: " + where + ": " + what);
}

void requireKeys(const json& obj, const std::set<std::string>& allowed, const std::string& where) {
  if (!obj.is_object()) fail(where, "expected an object");
  for (auto it = obj.begin(); it != obj.end(); ++it) {
    if (!allowed.count(it.key())) fail(where, "unknown key \"" + it.key() + "\"");
  }
}

const json& member(const json& obj, const char* key, const std::string& where) {
  const auto it = obj.find(key);
  if (it == obj.end()) fail(where, std::string("missing key \"") + key + "\"");
  return *it;
}

double number(const json& j, const std::string& where) {
  if (!j.is_number()) fail(where, "expected a number");
  const double v = j.get<double>();
  if (!std::isfinite(v)) fail(where, "non-finite number");
  return v;
}

double positive(const json& j, const std::string& where) {
  const double v = number(j, where);
  if (v <= 0.0) fail(where, "must be positive");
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

std::string stdlibDescription() {
#if defined(_LIBCPP_VERSION)
  return "libc++ " + std::to_string(_LIBCPP_VERSION);
#elif defined(__GLIBCXX__)
  return "libstdc++ " + std::to_string(__GLIBCXX__);
#else
  return "unknown";
#endif
}

bool isPermutationOfXyz(const std::string& order) {
  std::string s = order;
  std::sort(s.begin(), s.end());
  return s == "xyz";
}

/// Active indices of the estimate-file header (docs/data_formats.md).
std::vector<int32_t> activeIndices(const std::vector<io::MeasurementRecord>& ms, double L, int32_t nodes) {
  std::set<int32_t> idx;
  for (const auto& m : ms) {
    idx.insert(static_cast<int32_t>(std::floor(static_cast<double>(nodes - 1) * m.s / L + 1e-9)));
  }
  return {idx.begin(), idx.end()};
}

io::MeasurementRecord poseRecord(double s, const gtsam::Pose3& pose, const gtsam::Vector6& model_sigmas) {
  io::MeasurementRecord r;
  r.type = io::MeasurementType::Pose;
  r.s = s;
  const gtsam::Matrix3 R = pose.rotation().matrix();
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) r.value.push_back(R(i, j));
  }
  const gtsam::Point3 t = pose.translation();
  r.value.insert(r.value.end(), {t.x(), t.y(), t.z()});
  r.sigma.assign(model_sigmas.data(), model_sigmas.data() + 6);
  return r;
}

io::MeasurementRecord vectorRecord(io::MeasurementType type, double s, const double* v, size_t nv,
                                   const double* sig, size_t ns) {
  io::MeasurementRecord r;
  r.type = type;
  r.s = s;
  r.value.assign(v, v + nv);
  r.sigma.assign(sig, sig + ns);
  return r;
}

}  // namespace

SynthesisRequest parseSynthesisRequest(const std::string& json_text) {
  json root;
  try {
    root = json::parse(json_text);
  } catch (const json::parse_error& e) {
    throw std::runtime_error(std::string("synthesis request: invalid JSON: ") + e.what());
  }
  requireKeys(root, {"schema", "scenario", "data", "nodes", "sensors", "active_disks", "noise",
                     "variance_inflation", "rng"}, "$");
  if (text(member(root, "schema", "$"), "$.schema") != "crest/synthesis/v1") {
    fail("$.schema", "expected \"crest/synthesis/v1\"");
  }
  SynthesisRequest r;
  r.scenario = text(member(root, "scenario", "$"), "$.scenario");
  if (r.scenario.empty()) fail("$.scenario", "empty");

  const json& data = member(root, "data", "$");
  requireKeys(data, {"mode", "name", "path", "sha256", "runs"}, "$.data");
  const std::string mode = text(member(data, "mode", "$.data"), "$.data.mode");
  if (mode != "simulated" && mode != "experimental") fail("$.data.mode", "simulated or experimental");
  r.experimental = mode == "experimental";
  r.dataset_name = text(member(data, "name", "$.data"), "$.data.name");
  r.dataset_path = text(member(data, "path", "$.data"), "$.data.path");
  if (data.contains("sha256") && !data["sha256"].is_null()) r.dataset_sha256 = text(data["sha256"], "$.data.sha256");
  if (data.contains("runs") && !data["runs"].is_null()) {
    const json& runs = data["runs"];
    if (!runs.is_array() || runs.empty()) fail("$.data.runs", "expected a non-empty list of run ids or null");
    std::vector<int32_t> ids;
    for (size_t i = 0; i < runs.size(); ++i) {
      ids.push_back(static_cast<int32_t>(integer(runs[i], "$.data.runs[" + std::to_string(i) + "]")));
    }
    r.run_ids = ids;
  }

  const int64_t nodes = integer(member(root, "nodes", "$"), "$.nodes");
  if (nodes < 2) fail("$.nodes", "at least 2");
  r.nodes = static_cast<int32_t>(nodes);

  const json& noise = member(root, "noise", "$");
  requireKeys(noise, {"position", "rotation", "strain"}, "$.noise");
  r.sigma_position = positive(member(noise, "position", "$.noise"), "$.noise.position");
  if (noise.contains("rotation")) r.sigma_rotation = positive(noise["rotation"], "$.noise.rotation");
  if (noise.contains("strain")) {
    const json& st = noise["strain"];
    if (!st.is_array() || st.size() != 6) fail("$.noise.strain", "expected 6 numbers");
    for (size_t i = 0; i < 6; ++i) r.sigma_strain[i] = positive(st[i], "$.noise.strain[" + std::to_string(i) + "]");
  }
  r.variance_inflation = positive(member(root, "variance_inflation", "$"), "$.variance_inflation");

  const json& rng = member(root, "rng", "$");
  requireKeys(rng, {"mode", "seed", "position_draw_order"}, "$.rng");
  r.rng_mode = text(member(rng, "mode", "$.rng"), "$.rng.mode");
  const json& seed = member(rng, "seed", "$.rng");
  if (seed.is_null()) {
    r.rng_seed.reset();
  } else {
    const int64_t sd = integer(seed, "$.rng.seed");
    if (sd < 0 || sd > static_cast<int64_t>(UINT32_MAX)) fail("$.rng.seed", "outside [0, 2^32 - 1]");
    r.rng_seed = static_cast<uint32_t>(sd);
  }
  if (rng.contains("position_draw_order") && !rng["position_draw_order"].is_null()) {
    r.position_draw_order = text(rng["position_draw_order"], "$.rng.position_draw_order");
    if (!isPermutationOfXyz(r.position_draw_order)) fail("$.rng.position_draw_order", "a permutation of xyz");
    if (r.rng_mode != "paper") fail("$.rng.position_draw_order", "only for paper mode");
  }

  if (r.experimental) {
    if (root.contains("sensors")) fail("$.sensors", "not allowed for experimental data");
    if (r.rng_mode != "none" || r.rng_seed) fail("$.rng", "experimental data: mode none and seed null (no injected noise)");
    const json& ad = member(root, "active_disks", "$");
    if (!ad.is_array() || ad.empty()) fail("$.active_disks", "expected a non-empty list of disk indices");
    for (size_t i = 0; i < ad.size(); ++i) {
      const int64_t d = integer(ad[i], "$.active_disks[" + std::to_string(i) + "]");
      if (d < 0) fail("$.active_disks", "negative disk index");
      r.active_disks.push_back(static_cast<int32_t>(d));
    }
  } else {
    if (root.contains("active_disks")) fail("$.active_disks", "only for experimental data");
    if (r.rng_mode != "paper" && r.rng_mode != "portable") fail("$.rng.mode", "paper or portable for simulated data");
    if (!r.rng_seed) fail("$.rng.seed", "required for simulated data");
    const json& sensors = member(root, "sensors", "$");
    if (!sensors.is_array() || sensors.empty()) fail("$.sensors", "expected a non-empty list");
    for (size_t k = 0; k < sensors.size(); ++k) {
      const std::string w = "$.sensors[" + std::to_string(k) + "]";
      const json& js = sensors[k];
      requireKeys(js, {"type", "s", "s_unit"}, w);
      SensorSpec spec;
      const std::string t = text(member(js, "type", w), w + ".type");
      if (t == "position") spec.type = io::MeasurementType::Position;
      else if (t == "pose") spec.type = io::MeasurementType::Pose;
      else if (t == "strain") spec.type = io::MeasurementType::Strain;
      else fail(w + ".type", "position, pose, or strain");
      const std::string unit = js.contains("s_unit") ? text(js["s_unit"], w + ".s_unit") : "fraction";
      if (unit != "fraction" && unit != "m") fail(w + ".s_unit", "fraction or m");
      spec.s_is_fraction = unit == "fraction";
      const json& ss = member(js, "s", w);
      if (!ss.is_array() || ss.empty()) fail(w + ".s", "expected a non-empty list");
      for (size_t i = 0; i < ss.size(); ++i) spec.s.push_back(number(ss[i], w + ".s[" + std::to_string(i) + "]"));
      r.sensors.push_back(std::move(spec));
    }
  }
  return r;
}

SynthesisRequest readSynthesisRequest(const std::string& path) {
  return parseSynthesisRequest(io::readFileBytes(path));
}

gtsam::Point3 perturbPoint3Sequenced(const gtsam::Point3& p, const double sigma, std::mt19937& gen,
                                     const std::string& order) {
  if (order.size() != 3 || !isPermutationOfXyz(order)) {
    throw std::invalid_argument("position draw order must be a permutation of xyz");
  }
  std::normal_distribution<double> d(0.0, 1.0);
  double n[3] = {0.0, 0.0, 0.0};
  for (const char axis : order) {
    const double draw = d(gen);
    n[axis - 'x'] = draw;
  }
  return gtsam::Point3(p.x() + n[0] * sigma, p.y() + n[1] * sigma, p.z() + n[2] * sigma);
}

std::string detectPaperPositionDrawOrder() {
  for (const std::string order : {"xyz", "xzy", "yxz", "yzx", "zxy", "zyx"}) {
    std::mt19937 a(12345), b(12345);
    bool same = true;
    for (int k = 0; k < 1000 && same; ++k) {
      const gtsam::Point3 p(0.01 * k, -0.02 * k, 0.4 - 1e-4 * k);
      const double sigma = 1e-3 * (1 + k % 7);
      const gtsam::Point3 x = batch::perturbPoint3(p, sigma, a);
      const gtsam::Point3 y = perturbPoint3Sequenced(p, sigma, b, order);
      same = x.x() == y.x() && x.y() == y.y() && x.z() == y.z();
    }
    if (same) return order;
  }
  return "";
}

std::vector<std::pair<std::string, std::string>> buildDescription() {
  return {{"setup", build::kSetup},
          {"gtsam", build::kGtsamVersion},
          {"compiler", build::kCompiler},
          {"stdlib", stdlibDescription()}};
}

io::MeasurementSet synthesize(const SynthesisRequest& req) {
  io::MeasurementSet set;
  set.scenario = req.scenario;
  set.rng_mode = req.rng_mode;
  set.rng_seed = req.rng_seed;
  set.validator_nodes = req.nodes;
  set.dataset = req.dataset_name;
  set.dataset_sha256 = req.dataset_sha256;
  set.generator = {{"program", "crest_synthesize"}};
  for (auto& kv : buildDescription()) set.generator.push_back(kv);
  if (req.rng_mode == "paper") {
    set.generator.emplace_back("noise", "paper: std::normal_distribution per perturbation (" + stdlibDescription() + ")");
    set.generator.emplace_back("position_draw_order", req.position_draw_order);
  } else if (req.rng_mode == "portable") {
    set.generator.emplace_back("noise", kPortableAlgorithm);
  } else {
    set.generator.emplace_back("noise", "none");
  }

  const double inflation = std::sqrt(req.variance_inflation);
  std::set<int32_t> wanted;
  if (req.run_ids) wanted.insert(req.run_ids->begin(), req.run_ids->end());
  std::set<int32_t> seen;

  auto in = batch::openInputBinaryOrThrow(req.dataset_path);
  const int32_t n_runs = batch::readBatchRunCount(in);

  if (req.experimental) {
    const gtsam::Vector3 model = gtsam::Vector3::Constant(req.sigma_position * inflation);
    for (int32_t r = 0; r < n_runs; ++r) {
      const auto exp = batch::readExperimentalRun(in);
      const auto& gt = exp.gt;
      if (!wanted.empty() && !wanted.count(gt.id)) continue;
      seen.insert(gt.id);
      io::RunMeasurements run;
      run.run_id = gt.id;
      run.L = gt.nodes.back().s;
      for (const int32_t d : req.active_disks) {
        if (d >= static_cast<int32_t>(gt.nodes.size())) {
          throw std::runtime_error("synthesis: active disk " + std::to_string(d) + " but run " +
                                   std::to_string(gt.id) + " has " + std::to_string(gt.nodes.size()) + " disks");
        }
      }
      for (size_t i = 0; i < gt.nodes.size(); ++i) {
        if (std::find(req.active_disks.begin(), req.active_disks.end(), static_cast<int32_t>(i)) ==
            req.active_disks.end()) {
          continue;
        }
        const gtsam::Point3 p = gt.nodes[i].pose.translation();
        const double v[3] = {p.x(), p.y(), p.z()};
        run.measurements.push_back(vectorRecord(io::MeasurementType::Position, gt.nodes[i].s, v, 3, model.data(), 3));
      }
      run.active_indices = activeIndices(run.measurements, run.L, req.nodes);
      set.runs.push_back(std::move(run));
    }
  } else {
    gtsam::Vector6 pose_sigmas;
    pose_sigmas << req.sigma_rotation, req.sigma_rotation, req.sigma_rotation, req.sigma_position,
        req.sigma_position, req.sigma_position;
    gtsam::Vector6 strain_sigmas;
    for (int i = 0; i < 6; ++i) strain_sigmas(i) = req.sigma_strain[static_cast<size_t>(i)];
    // Noise-model sigmas, computed as in the programs that produced the published results (vector times sqrt, scalar times sqrt).
    const gtsam::Vector6 pose_model = pose_sigmas * inflation;
    const gtsam::Vector6 strain_model = strain_sigmas * inflation;
    const gtsam::Vector3 pos_model = gtsam::Vector3::Constant(req.sigma_position * inflation);

    std::mt19937 gen(req.rng_seed.value_or(0));
    PortableNormalStream stream(req.rng_seed.value_or(0));
    const bool paper_mode = req.rng_mode == "paper";

    for (int32_t r = 0; r < n_runs; ++r) {
      const auto gt = batch::readGroundTruthRun(in);
      if (!wanted.empty() && !wanted.count(gt.id)) continue;
      seen.insert(gt.id);
      const double L = gt.total_length;
      io::RunMeasurements run;
      run.run_id = gt.id;
      run.L = L;
      for (size_t k = 0; k < req.sensors.size(); ++k) {
        const SensorSpec& sensor = req.sensors[k];
        for (const double s_req : sensor.s) {
          const double s = sensor.s_is_fraction ? s_req * L : s_req;
          if (!(s >= 0.0 && s <= L)) {
            throw std::runtime_error("synthesis: sensor " + std::to_string(k) + ": arclength " +
                                     std::to_string(s) + " m outside [0, L = " + std::to_string(L) +
                                     " m] in run " + std::to_string(gt.id));
          }
          const auto sample = batch::getSampleAt(gt, s);
          if (sensor.type == io::MeasurementType::Pose) {
            gtsam::Pose3 meas;
            if (paper_mode) {
              meas = batch::perturbPose(sample.pose, pose_sigmas, gen);
            } else {
              gtsam::Vector6 noise;
              for (int i = 0; i < 6; ++i) noise(i) = stream.next() * pose_sigmas(i);
              meas = sample.pose.expmap(noise);
            }
            run.measurements.push_back(poseRecord(s, meas, pose_model));
          } else if (sensor.type == io::MeasurementType::Strain) {
            gtsam::Vector6 meas;
            if (paper_mode) {
              meas = batch::perturbVector(sample.strain, strain_sigmas, gen);
            } else {
              gtsam::Vector6 noise;
              for (int i = 0; i < 6; ++i) noise(i) = stream.next() * strain_sigmas(i);
              meas = sample.strain + noise;
            }
            run.measurements.push_back(
                vectorRecord(io::MeasurementType::Strain, s, meas.data(), 6, strain_model.data(), 6));
          } else {
            const gtsam::Point3 p = sample.pose.translation();
            gtsam::Point3 meas;
            if (paper_mode) {
              meas = perturbPoint3Sequenced(p, req.sigma_position, gen, req.position_draw_order);
            } else {
              const double nx = stream.next();
              const double ny = stream.next();
              const double nz = stream.next();
              meas = gtsam::Point3(p.x() + nx * req.sigma_position, p.y() + ny * req.sigma_position,
                                   p.z() + nz * req.sigma_position);
            }
            const double v[3] = {meas.x(), meas.y(), meas.z()};
            run.measurements.push_back(vectorRecord(io::MeasurementType::Position, s, v, 3, pos_model.data(), 3));
          }
        }
      }
      run.active_indices = activeIndices(run.measurements, L, req.nodes);
      set.runs.push_back(std::move(run));
    }
  }
  for (const int32_t id : wanted) {
    if (!seen.count(id)) throw std::runtime_error("synthesis: run id " + std::to_string(id) + " not in the dataset");
  }
  io::validateMeasurementSet(set);
  return set;
}

}  // namespace crest::synth
