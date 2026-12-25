/**
 * @file EstimationRun.cpp
 * @brief Estimation runner (crest_estimate); see EstimationRun.h for the pipeline of the published programs.
 *
 * Every expression on the path from the inputs to the estimate and performance files restates the
 * corresponding expression of the published programs, in the same order, so that
 * the outputs are byte-identical to those of the published programs run on the same measurements.
 */
#include "crest/run/EstimationRun.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>

#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/NoiseModel.h>

#include <nlohmann/json.hpp>

#include "crest/core/SoftRobotModel.h"
#include "crest/estimators/LilgeBatchEstimator.h"
#include "crest/estimators/MagnusBatchEstimator.h"
#include "crest/eval/BatchStats.h"
#include "crest/io/BatchIO.h"
#include "crest/io/BatchTypes.h"
#include "crest/io/MeasurementSetIO.h"
#include "crest/synth/Association.h"
#include "crest/synth/BatchUtils.h"

namespace fs = std::filesystem;
using json = nlohmann::ordered_json;

namespace crest::run {
namespace {

constexpr const char* kSchema = "crest/estimate/v1";
constexpr double kPi = 3.14159265358979323846;  // as in the programs that produced the published results (M_PI has the same value)

[[noreturn]] void fail(const std::string& msg) { throw std::runtime_error("estimation request: " + msg); }

std::string readText(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw std::runtime_error("cannot open " + path);
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

std::string resolvePath(const std::string& p, const std::string& base) {
  if (p.empty() || base.empty() || fs::path(p).is_absolute()) return p;
  return (fs::path(base) / p).lexically_normal().string();
}

template <size_t N>
std::array<double, N> arrayOf(const json& j, const char* key, size_t expected = N) {
  if (!j.is_array() || j.size() != expected) fail(std::string(key) + " must be a list of " + std::to_string(N) + " numbers");
  std::array<double, N> a{};
  for (size_t i = 0; i < N; ++i) {
    if (!j[i].is_number() || !std::isfinite(j[i].get<double>())) fail(std::string(key) + " must contain finite numbers");
    a[i] = j[i].get<double>();
  }
  return a;
}

void checkKeys(const json& j, std::initializer_list<const char*> allowed, const std::string& where) {
  if (!j.is_object()) fail(where + " must be an object");
  for (auto it = j.begin(); it != j.end(); ++it) {
    bool ok = false;
    for (const char* k : allowed) ok = ok || it.key() == k;
    if (!ok) fail("unknown key '" + it.key() + "' in " + where);
  }
}

BasisType basisFromName(const std::string& n) {
  if (n == "monomial") return BasisType::Monomial;
  if (n == "legendre") return BasisType::Legendre;
  if (n == "bspline") return BasisType::BSpline;
  if (n == "fem_linear") return BasisType::FEMLinear;
  if (n == "fem_quadratic") return BasisType::FEMQuadratic;
  if (n == "fem_cubic") return BasisType::FEMCubic;
  fail("unknown basis '" + n + "' (monomial, legendre, bspline, fem_linear, fem_quadratic, fem_cubic)");
}

uint64_t bitsOf(double x) {
  uint64_t u;
  std::memcpy(&u, &x, sizeof(u));
  return u;
}

std::string fmt17(double x) {
  if (std::isnan(x)) return "NaN";
  if (std::isinf(x)) return x > 0 ? "Inf" : "-Inf";
  char b[40];
  std::snprintf(b, sizeof(b), "%.17g", x);
  return b;
}

json numOrNull(double x) { return std::isfinite(x) ? json(x) : json(nullptr); }

json poseJson(const gtsam::Pose3& p) {
  const gtsam::Matrix3 R = p.rotation().matrix();
  const gtsam::Point3 t = p.translation();
  json r = json::array();
  for (int i = 0; i < 3; ++i) r.push_back(json::array({R(i, 0), R(i, 1), R(i, 2)}));
  return json{{"R", r}, {"t", json::array({t(0), t(1), t(2)})}};
}

json vecJson(const gtsam::Vector& v) {
  json a = json::array();
  for (Eigen::Index i = 0; i < v.size(); ++i) a.push_back(v(i));
  return a;
}

/// Conversion of one run of a measurement set to the measurement container of the
/// estimators: poses on node floor(s / ds + 0.5), strains and positions with their
/// arclength; noise models Diagonal::Sigmas(sigma) as in the mains.
batch::MeasurementSet toBatchMeasurements(const io::RunMeasurements& rm, double L, int32_t n) {
  batch::MeasurementSet out;
  for (const auto& m : rm.measurements) {
    switch (m.type) {
      case io::MeasurementType::Pose: {
        gtsam::Matrix3 R;
        R << m.value[0], m.value[1], m.value[2], m.value[3], m.value[4], m.value[5], m.value[6], m.value[7],
            m.value[8];
        const gtsam::Pose3 pose(gtsam::Rot3(R), gtsam::Point3(m.value[9], m.value[10], m.value[11]));
        gtsam::Vector6 sg;
        for (int i = 0; i < 6; ++i) sg(i) = m.sigma[static_cast<size_t>(i)];
        out.poses.push_back({synth::poseNodeIndex(m.s, L, n), pose, gtsam::noiseModel::Diagonal::Sigmas(sg)});
        break;
      }
      case io::MeasurementType::Strain: {
        gtsam::Vector6 v, sg;
        for (int i = 0; i < 6; ++i) {
          v(i) = m.value[static_cast<size_t>(i)];
          sg(i) = m.sigma[static_cast<size_t>(i)];
        }
        out.strains.push_back({m.s, v, gtsam::noiseModel::Diagonal::Sigmas(sg)});
        break;
      }
      case io::MeasurementType::Position: {
        gtsam::Vector3 sg(m.sigma[0], m.sigma[1], m.sigma[2]);
        out.positions.push_back(
            {m.s, gtsam::Point3(m.value[0], m.value[1], m.value[2]), gtsam::noiseModel::Diagonal::Sigmas(sg)});
        break;
      }
    }
  }
  return out;
}

/// Per-run result of the pipeline.
struct RunRecord {
  int32_t run_id{0};
  double L{0.0};
  double avg_pos_err{0.0}, max_pos_err{0.0}, avg_rot_err{0.0}, max_rot_err{0.0};
  double tip_pos_err{std::numeric_limits<double>::quiet_NaN()};       // simulated
  double avg_pos_err_pct{std::numeric_limits<double>::quiet_NaN()};   // experimental
  double tip_rot_err{std::numeric_limits<double>::quiet_NaN()};       // experimental, rad
  double tip_rot_err_deg{std::numeric_limits<double>::quiet_NaN()};   // experimental, as in the per-run block
  double solve_time_ms{0.0}, query_time_ms{0.0}, iterations{0.0};
  json state;
};

void prepareOutputDirectory(const std::string& dir, bool overwrite) {
  if (dir.empty()) fail("output.directory is empty");
  const fs::path p(dir);
  if (fs::exists(p)) {
    const bool empty = fs::is_directory(p) && fs::is_empty(p);
    if (!empty) {
      if (!overwrite) throw std::runtime_error("output directory " + dir + " exists (set output.overwrite)");
      // Remove only a previous crest output (identified by run.resolved.json), never other folders.
      if (!fs::exists(p / "run.resolved.json"))
        throw std::runtime_error("output directory " + dir + " exists and is not a crest output; not removed");
      fs::remove_all(p);
    }
  }
  fs::create_directories(p);
}

}  // namespace

EstimationRequest parseEstimationRequest(const std::string& json_text, const std::string& base_dir) {
  json j;
  try {
    j = json::parse(json_text);
  } catch (const std::exception& e) {
    fail(std::string("invalid JSON: ") + e.what());
  }
  checkKeys(j, {"schema", "name", "data", "measurements", "method", "query", "output", "provenance"}, "request");
  if (j.value("schema", "") != kSchema) fail(std::string("schema must be '") + kSchema + "'");
  EstimationRequest r;
  r.request_json = j.dump();
  r.name = j.value("name", "");
  const json& d = j.at("data");
  checkKeys(d, {"mode", "name", "path", "sha256"}, "data");
  const std::string mode = d.value("mode", "");
  if (mode != "simulated" && mode != "experimental") fail("data.mode must be simulated or experimental");
  r.experimental = mode == "experimental";
  r.dataset_name = d.value("name", "");
  r.dataset_path = resolvePath(d.at("path").get<std::string>(), base_dir);
  if (d.contains("sha256") && !d["sha256"].is_null()) r.dataset_sha256 = d["sha256"].get<std::string>();
  if (!j.at("measurements").is_string()) fail("measurements must be a path");
  r.measurements_path = resolvePath(j["measurements"].get<std::string>(), base_dir);

  const json& m = j.at("method");
  checkKeys(m, {"name", "method", "estimation_nodes", "proposed", "baseline"}, "method");
  MethodSpec& ms = r.method;
  ms.name = m.value("name", "");
  const std::string meth = m.value("method", "");
  if (meth != "proposed" && meth != "baseline") fail("method.method must be proposed or baseline");
  ms.proposed = meth == "proposed";
  ms.estimation_nodes = m.value("estimation_nodes", 11);
  if (ms.estimation_nodes < 2) fail("method.estimation_nodes must be at least 2");
  if (ms.proposed) {
    const json& p = m.at("proposed");
    checkKeys(p, {"basis", "basis_parameters", "divisions", "strain_prior_sigma", "magnus_sigma"}, "method.proposed");
    ms.basis = p.at("basis").get<std::string>();
    (void)basisFromName(ms.basis);
    const json& bp = p.at("basis_parameters");
    if (!bp.is_array() || bp.size() != 6) fail("method.proposed.basis_parameters must be a list of 6 integers");
    ms.basis_parameters.clear();
    for (const auto& v : bp) {
      if (!v.is_number_integer()) fail("method.proposed.basis_parameters must be integers");
      ms.basis_parameters.push_back(v.get<int>());
    }
    ms.divisions = p.value("divisions", 1);
    if (ms.divisions < 1 || (ms.estimation_nodes - 1) % ms.divisions != 0)
      fail("(estimation_nodes - 1) must be divisible by divisions");
    ms.strain_prior_sigma = arrayOf<6>(p.at("strain_prior_sigma"), "method.proposed.strain_prior_sigma");
    const json& msg = p.at("magnus_sigma");
    if (msg.is_number()) {
      ms.magnus_sigma.fill(msg.get<double>());
    } else {
      ms.magnus_sigma = arrayOf<6>(msg, "method.proposed.magnus_sigma");
    }
    for (double s : ms.strain_prior_sigma) if (!(s > 0)) fail("strain_prior_sigma must be positive");
    for (double s : ms.magnus_sigma) if (!(s > 0)) fail("magnus_sigma must be positive");
  } else {
    const json& b = m.at("baseline");
    checkKeys(b, {"Qc_diag", "relative_error_tol"}, "method.baseline");
    ms.Qc_diag = arrayOf<6>(b.at("Qc_diag"), "method.baseline.Qc_diag");
    ms.relative_error_tol = b.value("relative_error_tol", 1e-9);
    for (double q : ms.Qc_diag) if (!(q > 0)) fail("Qc_diag must be positive");
  }
  if (j.contains("query")) {
    checkKeys(j["query"], {"dense_points_between_nodes"}, "query");
    r.dense_points_between_nodes = j["query"].value("dense_points_between_nodes", 5);
    if (r.dense_points_between_nodes < 0) fail("query.dense_points_between_nodes must be >= 0");
  }
  const json& o = j.at("output");
  checkKeys(o, {"directory", "overwrite"}, "output");
  r.output_directory = resolvePath(o.at("directory").get<std::string>(), base_dir);
  r.overwrite = o.value("overwrite", false);
  return r;
}

EstimationRequest readEstimationRequest(const std::string& path) {
  return parseEstimationRequest(readText(path), fs::path(path).parent_path().string());
}

EstimationSummary runEstimation(const EstimationRequest& req) {
  const MethodSpec& M = req.method;
  const int32_t n_est_nodes = M.estimation_nodes;

  // --- Inputs and their checks ---
  const std::string set_text = readText(req.measurements_path);
  const io::MeasurementSet set = io::parseMeasurementSet(set_text);
  const std::string dataset_sha = sha256File(req.dataset_path);
  if (req.dataset_sha256 && *req.dataset_sha256 != dataset_sha)
    throw std::runtime_error("dataset " + req.dataset_path + ": SHA-256 " + dataset_sha + " differs from the request (" +
                             *req.dataset_sha256 + ")");
  if (set.dataset_sha256 && *set.dataset_sha256 != dataset_sha)
    throw std::runtime_error("the measurement set was synthesized from a different dataset (SHA-256 " +
                             *set.dataset_sha256 + ", dataset file " + dataset_sha + ")");
  if (req.experimental != (set.rng_mode == "none"))
    throw std::runtime_error(std::string("data.mode is ") + (req.experimental ? "experimental" : "simulated") +
                             " but the measurement set has rng mode '" + set.rng_mode + "'");

  std::map<int32_t, batch::GroundTruth> gt_by_id;
  std::map<int32_t, batch::ExperimentalRun> exp_by_id;
  {
    auto fin = batch::openInputBinaryOrThrow(req.dataset_path);
    const int32_t n = batch::readBatchRunCount(fin);
    for (int32_t i = 0; i < n; ++i) {
      if (req.experimental) {
        auto e = batch::readExperimentalRun(fin);
        const int32_t id = e.gt.id;
        if (!exp_by_id.emplace(id, std::move(e)).second) throw std::runtime_error("duplicate run id in dataset");
      } else {
        auto g = batch::readGroundTruthRun(fin);
        const int32_t id = g.id;
        if (!gt_by_id.emplace(id, std::move(g)).second) throw std::runtime_error("duplicate run id in dataset");
      }
    }
  }
  if (set.runs.empty()) throw std::runtime_error("the measurement set has no runs");

  prepareOutputDirectory(req.output_directory, req.overwrite);
  const fs::path out_dir(req.output_directory);
  std::ofstream logf(out_dir / "log.txt");
  auto logln = [&](const std::string& s) {
    std::cout << s << "\n";
    logf << s << "\n";
  };

  // --- Validator ---
  const auto vmethod = M.proposed ? synth::Method::Proposed : synth::Method::Baseline;
  const auto warnings = synth::validateAssociation(set, vmethod, n_est_nodes, M.proposed ? M.divisions : 1);
  logln(std::string("association check (") + (M.proposed ? "proposed" : "baseline") + ", " +
        std::to_string(n_est_nodes) + " nodes): " + std::to_string(warnings.size()) + " warning(s)");
  for (const auto& w : warnings) logln("  warning: " + w.message);

  // --- Method setup, restating the mains ---
  const int num_divisions = M.proposed ? M.divisions : 1;
  const int nodes_per_div = (n_est_nodes - 1) / num_divisions + 1;
  const BasisType basis_type = basisFromName(M.proposed ? M.basis : std::string("fem_linear"));
  const std::vector<int> degrees = M.basis_parameters;
  const std::array<double, 6> strain_sigmas = M.strain_prior_sigma;
  const std::array<double, 6> magnus_sigmas = M.magnus_sigma;
  gtsam::Vector6 Qc_diag;
  Qc_diag << M.Qc_diag[0], M.Qc_diag[1], M.Qc_diag[2], M.Qc_diag[3], M.Qc_diag[4], M.Qc_diag[5];
  const int n_interp_points = req.dense_points_between_nodes;

  const auto n_runs = static_cast<int32_t>(set.runs.size());
  auto fo = batch::openOutputBinaryOrThrow((out_dir / "estimates.bin").string());
  batch::writeBatchRunCount(fo, n_runs);

  batch::BatchStatsAccumulator stats;
  std::vector<RunRecord> records;
  records.reserve(set.runs.size());

  logln(std::string("=== crest_estimate: ") + (M.proposed ? "proposed (" + M.basis + ")" : std::string("baseline")) +
        ", " + (req.experimental ? "experimental" : "simulated") + " data, " + std::to_string(n_runs) + " runs ===");

  for (int32_t run_idx = 0; run_idx < n_runs; ++run_idx) {
    const io::RunMeasurements& rm = set.runs[static_cast<size_t>(run_idx)];
    RunRecord rec;
    rec.run_id = rm.run_id;

    if (!req.experimental) {
      // ----------------------------------------------------------------- simulated (main_*_batch)
      const auto it = gt_by_id.find(rm.run_id);
      if (it == gt_by_id.end()) throw std::runtime_error("run " + std::to_string(rm.run_id) + " not in the dataset");
      const auto& gt = it->second;
      const double L = gt.total_length;
      if (bitsOf(L) != bitsOf(rm.L))
        throw std::runtime_error("run " + std::to_string(rm.run_id) + ": L of the measurement set differs from the dataset");
      rec.L = L;
      const batch::MeasurementSet measurements = toBatchMeasurements(rm, L, n_est_nodes);

      std::vector<batch::MagnusTrajectorySampler::Sample> msamples;
      std::vector<batch::LilgeTrajectorySampler::Sample> lsamples;
      std::vector<gtsam::Pose3> sample_poses;
      std::vector<gtsam::Vector6> sample_strains;
      double solve_time_ms = 0.0, run_query_time_ms = 0.0, iterations = 0.0;

      if (M.proposed) {
        const auto t_m1 = std::chrono::steady_clock::now();
        const double L_div = L / static_cast<double>(num_divisions);
        std::vector<DivisionParams> divisions;
        divisions.reserve(static_cast<size_t>(num_divisions));
        for (int i = 0; i < num_divisions; ++i) {
          DivisionParams div;
          div.length = L_div;
          div.num_nodes = nodes_per_div;
          div.poly_degrees = degrees;
          divisions.push_back(div);
        }
        auto robot_model = std::make_shared<SoftRobotModel>(divisions, basis_type);
        const auto t_m2 = std::chrono::steady_clock::now();
        const double model_setup_ms = std::chrono::duration<double, std::milli>(t_m2 - t_m1).count();

        const auto solver = batch::runMagnusEstimator(robot_model, measurements, divisions, strain_sigmas, magnus_sigmas);
        solve_time_ms = model_setup_ms + solver.duration_ms;
        iterations = solver.iterations;

        batch::writeEstimatedRunHeader(fo, gt.id, static_cast<int32_t>(gt.nodes.size()), rm.active_indices);

        msamples.reserve(gt.nodes.size());
        const auto t_q1 = std::chrono::steady_clock::now();
        batch::MagnusTrajectorySampler sampler(solver.values, robot_model);
        for (const auto& gt_node : gt.nodes) msamples.push_back(sampler.sample(gt_node.s));
        const auto t_q2 = std::chrono::steady_clock::now();
        run_query_time_ms = std::chrono::duration<double, std::milli>(t_q2 - t_q1).count();
        for (const auto& s : msamples) { sample_poses.push_back(s.pose); sample_strains.push_back(s.strain); }

        json st;
        st["node_s"] = robot_model->getNodes();
        json poses = json::array();
        for (int i = 0; i < n_est_nodes; ++i)
          poses.push_back(poseJson(solver.values.at<gtsam::Pose3>(gtsam::symbol_shorthand::X(static_cast<size_t>(i)))));
        st["node_poses"] = poses;
        st["q"] = vecJson(solver.values.at<gtsam::Vector>(gtsam::symbol_shorthand::Q(0)));
        rec.state = st;
      } else {
        const auto solver = batch::runLilgeEstimator(n_est_nodes, L, measurements, Qc_diag, M.relative_error_tol);
        solve_time_ms = solver.duration_ms;
        iterations = solver.iterations;

        batch::writeEstimatedRunHeader(fo, gt.id, static_cast<int32_t>(gt.nodes.size()), rm.active_indices);

        lsamples.reserve(gt.nodes.size());
        const auto t_q1 = std::chrono::steady_clock::now();
        batch::LilgeTrajectorySampler sampler(solver.values, solver.s_est, solver.Qc);
        for (const auto& gt_node : gt.nodes) {
          sampler.ensureSegment(gt_node.s);
          lsamples.push_back(sampler.interpolate(gt_node.s));
        }
        const auto t_q2 = std::chrono::steady_clock::now();
        run_query_time_ms = std::chrono::duration<double, std::milli>(t_q2 - t_q1).count();
        for (const auto& s : lsamples) { sample_poses.push_back(s.pose); sample_strains.push_back(s.strain); }

        json st;
        st["node_s"] = solver.s_est;
        json poses = json::array(), strains = json::array();
        for (int i = 0; i < n_est_nodes; ++i) {
          poses.push_back(poseJson(solver.values.at<gtsam::Pose3>(gtsam::symbol_shorthand::X(static_cast<size_t>(i)))));
          strains.push_back(vecJson(solver.values.at<gtsam::Vector6>(gtsam::symbol_shorthand::E(static_cast<size_t>(i)))));
        }
        st["node_poses"] = poses;
        st["node_strains"] = strains;
        rec.state = st;
      }

      double run_pos_err_sum = 0.0, run_rot_err_sum = 0.0, run_max_pos = 0.0, run_max_rot = 0.0;
      for (size_t k = 0; k < gt.nodes.size(); ++k) {
        const auto& gt_node = gt.nodes[k];
        batch::writeEstimatedNode(fo, gt_node.s, sample_poses[k], sample_strains[k]);
        const double d_pos = (sample_poses[k].translation() - gt_node.pose.translation()).norm();
        const double d_rot = sample_poses[k].rotation().between(gt_node.pose.rotation()).axisAngle().second;
        run_pos_err_sum += d_pos;
        run_rot_err_sum += d_rot;
        run_max_pos = std::max(run_max_pos, d_pos);
        run_max_rot = std::max(run_max_rot, d_rot);
      }
      const double avg_pos_err = run_pos_err_sum / static_cast<double>(gt.nodes.size());
      const double avg_rot_err = run_rot_err_sum / static_cast<double>(gt.nodes.size());
      stats.addRun(avg_pos_err, avg_rot_err, solve_time_ms, run_query_time_ms, iterations, run_max_pos, run_max_rot);
      const double tip_pos_err = (sample_poses.back().translation() - gt.nodes.back().pose.translation()).norm();
      stats.addTipError(tip_pos_err, L);

      rec.avg_pos_err = avg_pos_err; rec.max_pos_err = run_max_pos;
      rec.avg_rot_err = avg_rot_err; rec.max_rot_err = run_max_rot;
      rec.tip_pos_err = tip_pos_err;
      rec.solve_time_ms = solve_time_ms; rec.query_time_ms = run_query_time_ms; rec.iterations = iterations;
      if ((run_idx + 1) % 10 == 0) std::cout << "  Processed " << (run_idx + 1) << "/" << n_runs << "\n";
    } else {
      // ----------------------------------------------------------------- experimental (main_*_exp)
      const auto it = exp_by_id.find(rm.run_id);
      if (it == exp_by_id.end()) throw std::runtime_error("run " + std::to_string(rm.run_id) + " not in the dataset");
      const auto& exp_data = it->second;
      const auto& exp_run = exp_data.gt;
      const double L = exp_run.nodes.back().s;
      if (bitsOf(L) != bitsOf(rm.L))
        throw std::runtime_error("run " + std::to_string(rm.run_id) + ": L of the measurement set differs from the dataset");
      rec.L = L;

      std::vector<gtsam::Pose3> err_poses;
      double solve_time_ms = 0.0, run_query_time_ms = 0.0, iterations = 0.0;

      if (M.proposed) {
        const auto t_m1 = std::chrono::steady_clock::now();
        const double L_div = L / static_cast<double>(num_divisions);
        std::vector<DivisionParams> divisions;
        divisions.reserve(static_cast<size_t>(num_divisions));
        for (int i = 0; i < num_divisions; ++i) {
          DivisionParams div;
          div.length = L_div;
          div.num_nodes = nodes_per_div;
          div.poly_degrees = degrees;
          divisions.push_back(div);
        }
        auto robot_model = std::make_shared<SoftRobotModel>(divisions, basis_type);
        const auto t_m2 = std::chrono::steady_clock::now();
        const double model_setup_ms = std::chrono::duration<double, std::milli>(t_m2 - t_m1).count();

        const batch::MeasurementSet measurements = toBatchMeasurements(rm, L, n_est_nodes);
        const auto solver = batch::runMagnusEstimator(robot_model, measurements, divisions, strain_sigmas, magnus_sigmas);
        solve_time_ms = model_setup_ms + solver.duration_ms;
        iterations = solver.iterations;

        const auto& s_est = robot_model->getNodes();
        const int n_segments = static_cast<int>(s_est.size()) - 1;
        std::vector<double> s_dense;
        s_dense.reserve(static_cast<size_t>(n_segments * (n_interp_points + 1) + 1));
        for (int i = 0; i < n_segments; ++i) {
          const double s_left = s_est[static_cast<size_t>(i)];
          const double s_right = s_est[static_cast<size_t>(i + 1)];
          for (int j = 0; j <= n_interp_points; ++j) {
            const double alpha = static_cast<double>(j) / static_cast<double>(n_interp_points + 1);
            s_dense.push_back(s_left + alpha * (s_right - s_left));
          }
        }
        s_dense.push_back(s_est.back());

        batch::writeEstimatedRunHeader(fo, exp_run.id, static_cast<int32_t>(s_dense.size()), rm.active_indices);
        batch::MagnusTrajectorySampler sampler(solver.values, robot_model);
        for (const double s_query : s_dense) {
          const auto sample = sampler.sample(s_query);
          batch::writeEstimatedNode(fo, s_query, sample.pose, sample.strain);
        }

        std::vector<batch::MagnusTrajectorySampler::Sample> samples;
        samples.reserve(exp_run.nodes.size());
        const auto t_q1 = std::chrono::steady_clock::now();
        batch::MagnusTrajectorySampler error_sampler(solver.values, robot_model);
        for (const auto& exp_node : exp_run.nodes) samples.push_back(error_sampler.sample(exp_node.s));
        const auto t_q2 = std::chrono::steady_clock::now();
        run_query_time_ms = std::chrono::duration<double, std::milli>(t_q2 - t_q1).count();
        for (const auto& s : samples) err_poses.push_back(s.pose);

        json st;
        st["node_s"] = robot_model->getNodes();
        json poses = json::array();
        for (int i = 0; i < n_est_nodes; ++i)
          poses.push_back(poseJson(solver.values.at<gtsam::Pose3>(gtsam::symbol_shorthand::X(static_cast<size_t>(i)))));
        st["node_poses"] = poses;
        st["q"] = vecJson(solver.values.at<gtsam::Vector>(gtsam::symbol_shorthand::Q(0)));
        rec.state = st;
      } else {
        const batch::MeasurementSet measurements = toBatchMeasurements(rm, L, n_est_nodes);
        const auto solver = batch::runLilgeEstimator(n_est_nodes, L, measurements, Qc_diag, M.relative_error_tol);
        solve_time_ms = solver.duration_ms;
        iterations = solver.iterations;

        const auto& s_est = solver.s_est;
        const int n_segments = static_cast<int>(s_est.size()) - 1;
        std::vector<double> s_dense;
        s_dense.reserve(static_cast<size_t>(n_segments * (n_interp_points + 1) + 1));
        for (int i = 0; i < n_segments; ++i) {
          const double s_left = s_est[static_cast<size_t>(i)];
          const double s_right = s_est[static_cast<size_t>(i + 1)];
          for (int j = 0; j <= n_interp_points; ++j) {
            const double alpha = static_cast<double>(j) / static_cast<double>(n_interp_points + 1);
            s_dense.push_back(s_left + alpha * (s_right - s_left));
          }
        }
        s_dense.push_back(s_est.back());

        batch::writeEstimatedRunHeader(fo, exp_run.id, static_cast<int32_t>(s_dense.size()), rm.active_indices);
        batch::LilgeTrajectorySampler sampler(solver.values, solver.s_est, solver.Qc);
        for (const double s_query : s_dense) {
          sampler.ensureSegment(s_query);
          const auto sample = sampler.interpolate(s_query);
          batch::writeEstimatedNode(fo, s_query, sample.pose, sample.strain);
        }

        std::vector<batch::LilgeTrajectorySampler::Sample> samples;
        samples.reserve(exp_run.nodes.size());
        const auto t_q1 = std::chrono::steady_clock::now();
        batch::LilgeTrajectorySampler error_sampler(solver.values, solver.s_est, solver.Qc);
        for (const auto& exp_node : exp_run.nodes) {
          error_sampler.ensureSegment(exp_node.s);
          samples.push_back(error_sampler.interpolate(exp_node.s));
        }
        const auto t_q2 = std::chrono::steady_clock::now();
        run_query_time_ms = std::chrono::duration<double, std::milli>(t_q2 - t_q1).count();
        for (const auto& s : samples) err_poses.push_back(s.pose);

        json st;
        st["node_s"] = solver.s_est;
        json poses = json::array(), strains = json::array();
        for (int i = 0; i < n_est_nodes; ++i) {
          poses.push_back(poseJson(solver.values.at<gtsam::Pose3>(gtsam::symbol_shorthand::X(static_cast<size_t>(i)))));
          strains.push_back(vecJson(solver.values.at<gtsam::Vector6>(gtsam::symbol_shorthand::E(static_cast<size_t>(i)))));
        }
        st["node_poses"] = poses;
        st["node_strains"] = strains;
        rec.state = st;
      }

      double run_pos_err_sum = 0.0, run_max_pos = 0.0;
      for (size_t k = 0; k < exp_run.nodes.size(); ++k) {
        const double d_pos = (err_poses[k].translation() - exp_run.nodes[k].pose.translation()).norm();
        run_pos_err_sum += d_pos;
        run_max_pos = std::max(run_max_pos, d_pos);
      }
      const gtsam::Rot3 R_tip_est = err_poses.back().rotation();
      const double avg_pos_err = run_pos_err_sum / static_cast<double>(exp_run.nodes.size());
      stats.addRun(avg_pos_err, 0.0, solve_time_ms, run_query_time_ms, iterations, run_max_pos, 0.0);

      double tip_rot_err_deg = std::numeric_limits<double>::quiet_NaN();
      if (exp_data.has_tip_direction) {
        const double tip_rot_err = batch::tipDirectionError(R_tip_est, exp_data.tip_direction);
        stats.addTipRotError(tip_rot_err);
        tip_rot_err_deg = tip_rot_err * 180.0 / M_PI;
        rec.tip_rot_err = tip_rot_err;
      }
      rec.avg_pos_err = avg_pos_err; rec.max_pos_err = run_max_pos;
      rec.avg_rot_err = std::numeric_limits<double>::quiet_NaN();
      rec.max_rot_err = std::numeric_limits<double>::quiet_NaN();
      rec.avg_pos_err_pct = (avg_pos_err / L) * 100.0;
      rec.tip_rot_err_deg = tip_rot_err_deg;
      rec.solve_time_ms = solve_time_ms; rec.query_time_ms = run_query_time_ms; rec.iterations = iterations;
      if ((run_idx + 1) % 5 == 0) std::cout << "  Optimized " << (run_idx + 1) << "/" << n_runs << " runs...\n";
    }
    records.push_back(std::move(rec));
  }
  fo.close();
  if (!fo) throw std::runtime_error("error writing estimates.bin");

  // --- Performance entry and performance file ---
  auto perf = stats.toPerformanceEntry(n_est_nodes);
  const auto tip = stats.tipErrorSummary();
  const auto tip_rot = stats.tipRotErrorSummary();
  if (req.experimental) {
    // Published programs: the size of the configured disk subset; here the measurement count of the runs.
    perf.N_measurements = static_cast<int32_t>(set.runs.front().measurements.size());
    perf.avg_rot_err = tip_rot.avg;
    perf.std_rot_err = tip_rot.std;
    perf.max_rot_err = tip_rot.max;
  }
  const std::string perf_file = (out_dir / "performance.bin").string();
  if (req.experimental) {
    batch::upsertPerformanceEntryByMeasurements(perf_file, perf);
    std::ofstream fa(perf_file, std::ios::binary | std::ios::app);
    if (!fa) throw std::runtime_error("cannot append per-run data to " + perf_file);
    const int32_t nr = static_cast<int32_t>(records.size());
    fa.write(reinterpret_cast<const char*>(&nr), sizeof(nr));
    for (const auto& r : records) {
      const double pct = r.avg_pos_err_pct, it = r.iterations, deg = r.tip_rot_err_deg;
      fa.write(reinterpret_cast<const char*>(&pct), sizeof(double));
      fa.write(reinterpret_cast<const char*>(&it), sizeof(double));
      fa.write(reinterpret_cast<const char*>(&deg), sizeof(double));
    }
  } else {
    batch::upsertPerformanceEntry(perf_file, perf);
  }

  // --- Summary on stdout, with the labels and formatting of the published programs ---
  {
    std::ostringstream o;
    o << "\n=== FINAL BATCH RESULTS (" << n_runs << " Runs) ===\n";
    if (!req.experimental) {
      o << std::fixed << std::setprecision(2);
      o << "Method: " << (M.proposed ? "Proposed" : "Lilge") << "\n";
      o << "Estimation Nodes:  " << n_est_nodes << "\n";
      o << "-----------------------------------\n";
      o << "Avg Pos Error:     " << perf.avg_pos_err * 1000.0 << " +/- " << perf.std_pos_err * 1000.0 << " mm\n";
      o << "Max Pos Error:     " << perf.max_pos_err * 1000.0 << " mm\n";
      o << "Avg Rot Error:     " << perf.avg_rot_err * 180.0 / kPi << " +/- " << perf.std_rot_err * 180.0 / kPi << " deg\n";
      o << "Max Rot Error:     " << perf.max_rot_err * 180.0 / kPi << " deg\n";
      o << "Avg Tip Pos Error: " << tip.avg * 1000.0 << " +/- " << tip.std * 1000.0 << " mm (" << tip.avg_rel * 100.0
        << " +/- " << tip.std_rel * 100.0 << " % of L)\n";
      o << "Max Tip Pos Error: " << tip.max * 1000.0 << " mm (" << tip.max_rel * 100.0 << " % of L)\n";
    } else {
      o << "Method: " << (M.proposed ? "Proposed (Magnus)" : "Lilge") << "\n";
      o << "Estimation Nodes:   " << n_est_nodes << "\n";
      o << "Interp Points/Seg:  " << n_interp_points << "\n";
      o << "Dense Output Nodes: " << (n_est_nodes - 1) * (n_interp_points + 1) + 1 << "\n";
      if (M.proposed)
        o << "Strain DOFs: " << degrees[0] << " " << degrees[1] << " " << degrees[2] << " " << degrees[3] << " "
          << degrees[4] << " " << degrees[5] << "\n";
      o << "-----------------------------------\n";
      o << "Avg Pos Error:     " << perf.avg_pos_err * 1000.0 << " +/- " << perf.std_pos_err * 1000.0 << " mm\n";
      o << "Max Pos Error:     " << perf.max_pos_err * 1000.0 << " mm\n";
      if (tip_rot.n > 0) {
        o << "Avg Tip Rot Error: " << perf.avg_rot_err * 180.0 / M_PI << " +/- " << perf.std_rot_err * 180.0 / M_PI
          << " deg (" << tip_rot.n << "/" << n_runs << " runs with tip GT)\n";
        o << "Max Tip Rot Error: " << perf.max_rot_err * 180.0 / M_PI << " deg\n";
      } else {
        o << "Tip Rot Error:     n/a (no tip-direction ground truth)\n";
      }
    }
    o << "\n--- Timing (ms) ---\n";
    o << "Avg Total Time:      " << perf.avg_total_time << " +/- " << perf.std_total_time << " ms\n";
    o << "Avg Estimation Time: " << perf.avg_est_time << " +/- " << perf.std_est_time << " ms\n";
    o << "Avg Query Time:      " << perf.avg_qry_time << " +/- " << perf.std_qry_time << " ms\n";
    o << "Avg Iterations:      " << perf.avg_iters << " +/- " << perf.std_iters << "\n";
    o << "Output Saved:        " << (out_dir / "estimates.bin").string() << "\n";
    std::cout << o.str();
    logf << o.str();
  }

  // --- metrics.json and per_run.csv ---
  {
    json agg;
    agg["N_nodes"] = perf.N_nodes;
    agg["N_measurements"] = perf.N_measurements;
    agg["n_runs"] = n_runs;
    agg["avg_pos_err_m"] = perf.avg_pos_err;
    agg["std_pos_err_m"] = perf.std_pos_err;
    agg["max_pos_err_m"] = perf.max_pos_err;
    if (!req.experimental) {
      agg["avg_rot_err_rad"] = perf.avg_rot_err;
      agg["std_rot_err_rad"] = perf.std_rot_err;
      agg["max_rot_err_rad"] = perf.max_rot_err;
      agg["tip_pos_err"] = {{"avg_m", tip.avg}, {"std_m", tip.std}, {"max_m", tip.max},
                            {"avg_rel", tip.avg_rel}, {"std_rel", tip.std_rel}, {"max_rel", tip.max_rel}};
    } else {
      // Without a measured direction the accumulator's zeros are not errors: null, as in crest.metrics.
      const json none = nullptr;
      agg["tip_rot_err"] = {{"n_runs_with_direction", tip_rot.n},
                            {"avg_rad", tip_rot.n > 0 ? json(tip_rot.avg) : none},
                            {"std_rad", tip_rot.n > 0 ? json(tip_rot.std) : none},
                            {"max_rad", tip_rot.n > 0 ? json(tip_rot.max) : none}};
    }
    agg["avg_solve_time_ms"] = perf.avg_est_time;
    agg["std_solve_time_ms"] = perf.std_est_time;
    agg["avg_query_time_ms"] = perf.avg_qry_time;
    agg["std_query_time_ms"] = perf.std_qry_time;
    agg["avg_total_time_ms"] = perf.avg_total_time;
    agg["std_total_time_ms"] = perf.std_total_time;
    agg["avg_iterations"] = perf.avg_iters;
    agg["std_iterations"] = perf.std_iters;

    json runs = json::array();
    std::ofstream csv(out_dir / "per_run.csv");
    if (!req.experimental)
      csv << "run_id,avg_pos_err_m,max_pos_err_m,avg_rot_err_rad,max_rot_err_rad,tip_pos_err_m,solve_time_ms,"
             "query_time_ms,iterations\n";
    else
      csv << "run_id,avg_pos_err_m,max_pos_err_m,avg_pos_err_pct,tip_rot_err_rad,solve_time_ms,query_time_ms,iterations\n";
    for (const auto& r : records) {
      json jr;
      jr["run_id"] = r.run_id;
      jr["L_m"] = r.L;
      jr["avg_pos_err_m"] = r.avg_pos_err;
      jr["max_pos_err_m"] = r.max_pos_err;
      if (!req.experimental) {
        jr["avg_rot_err_rad"] = r.avg_rot_err;
        jr["max_rot_err_rad"] = r.max_rot_err;
        jr["tip_pos_err_m"] = r.tip_pos_err;
        csv << r.run_id << "," << fmt17(r.avg_pos_err) << "," << fmt17(r.max_pos_err) << "," << fmt17(r.avg_rot_err)
            << "," << fmt17(r.max_rot_err) << "," << fmt17(r.tip_pos_err) << "," << fmt17(r.solve_time_ms) << ","
            << fmt17(r.query_time_ms) << "," << fmt17(r.iterations) << "\n";
      } else {
        jr["avg_pos_err_pct"] = r.avg_pos_err_pct;
        jr["tip_rot_err_rad"] = numOrNull(r.tip_rot_err);
        csv << r.run_id << "," << fmt17(r.avg_pos_err) << "," << fmt17(r.max_pos_err) << "," << fmt17(r.avg_pos_err_pct)
            << "," << fmt17(r.tip_rot_err) << "," << fmt17(r.solve_time_ms) << "," << fmt17(r.query_time_ms) << ","
            << fmt17(r.iterations) << "\n";
      }
      jr["solve_time_ms"] = r.solve_time_ms;
      jr["query_time_ms"] = r.query_time_ms;
      jr["iterations"] = r.iterations;
      runs.push_back(jr);
    }
    json mj;
    mj["schema"] = "crest/metrics/v1";
    mj["name"] = req.name;
    mj["data_mode"] = req.experimental ? "experimental" : "simulated";
    mj["method"] = M.proposed ? "proposed" : "baseline";
    mj["aggregate"] = agg;
    mj["runs"] = runs;
    std::ofstream(out_dir / "metrics.json") << mj.dump(1) << "\n";
  }

  // --- states.json ---
  {
    json sj;
    sj["schema"] = "crest/states/v1";
    sj["method"] = M.proposed ? "proposed" : "baseline";
    if (M.proposed)
      sj["basis"] = {{"type", M.basis}, {"basis_parameters", M.basis_parameters}, {"divisions", M.divisions},
                     {"note", "xi(s) = Phi(s) q + xi*, xi* = [0,0,0,0,0,1], ordering [kx, ky, kz, px, py, pz]"}};
    json runs = json::array();
    for (const auto& r : records) {
      json jr;
      jr["run_id"] = r.run_id;
      jr["iterations"] = r.iterations;
      jr["solve_time_ms"] = r.solve_time_ms;
      jr["query_time_ms"] = r.query_time_ms;
      for (auto it = r.state.begin(); it != r.state.end(); ++it) jr[it.key()] = it.value();
      runs.push_back(jr);
    }
    sj["runs"] = runs;
    std::ofstream(out_dir / "states.json") << sj.dump(1) << "\n";
  }

  // --- measurements.json (byte copy) and run.resolved.json ---
  {
    std::ofstream(out_dir / "measurements.json", std::ios::binary) << set_text;
    json rj;
    rj["schema"] = "crest/run-resolved/v1";
    rj["request"] = json::parse(req.request_json);
    rj["resolved_paths"] = {{"dataset", fs::absolute(req.dataset_path).string()},
                            {"measurements", fs::absolute(req.measurements_path).string()},
                            {"output", fs::absolute(req.output_directory).string()}};
    rj["dataset_sha256"] = dataset_sha;
    rj["measurements_sha256"] = sha256File(req.measurements_path);
    json fixed;
    if (M.proposed) {
      fixed = {{"coarse_magnus_sigma_inflation", 1e4},
               {"coarse_relative_error_tol", 1e-4},
               {"fine_relative_error_tol", 1e-9},
               {"other_lm_parameters", "GTSAM defaults"},
               {"pose_node_index", "floor(s / ds + 0.5), ds = L / (n - 1)"}};
    } else {
      fixed = {{"relative_error_tol", M.relative_error_tol},
               {"other_lm_parameters", "GTSAM defaults"},
               {"pose_node_index", "floor(s / ds + 0.5), ds = L / (n - 1)"}};
    }
    rj["fixed_settings"] = fixed;
    rj["validator_warnings"] = warnings.size();
    rj["build"] = json::parse(infoJson(-1));
    std::ofstream(out_dir / "run.resolved.json") << rj.dump(1) << "\n";
  }

  EstimationSummary sum;
  sum.n_runs = n_runs;
  sum.n_warnings = warnings.size();
  sum.output_directory = req.output_directory;
  return sum;
}

}  // namespace crest::run
