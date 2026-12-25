/**
 * @file test_estimate.cpp
 * @brief Tests of the estimation runner (crest_estimate).
 *
 * - SHA-256 against the FIPS 180-4 example vectors;
 * - request parsing: defaults, relative paths, scalar Magnus sigma, and rejections;
 * - the pipeline on the shipped paper sets: estimate-file layout (header with the set's active
 *   indices, GT arclengths), performance file equal to metrics.json, metrics consistent with the
 *   estimate file and the GT (errors recomputed here from the files), states.json (q of size S,
 *   node poses at the estimate's node arclengths), per_run.csv, the byte copy of the set;
 * - pose node indices: S1 attaches its poses to nodes 5 and 10, which the estimate reproduces;
 * - the S2 association warnings through crest_estimate: nodes 3 and 8 with the baseline, none for
 *   the proposed method; experimental dense output of 61 samples;
 * - input checks: data mode against the set's RNG mode, dataset SHA-256, existing output folders
 *   (only a previous crest output is replaced).
 */
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <functional>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <CppUnitLite/TestHarness.h>
#include <nlohmann/json.hpp>

#include "crest/io/BatchIO.h"
#include "crest/io/FileFormats.h"
#include "crest/io/MeasurementSetIO.h"
#include "crest/run/EstimationRun.h"

using namespace crest;
namespace fs = std::filesystem;
using json = nlohmann::json;

namespace {

const std::string kSrc = CREST_SOURCE_DIR;
const std::string kTmp = CREST_TEST_TMP_DIR;
#ifndef CREST_TEST_NODE_TOL
#define CREST_TEST_NODE_TOL 1e-9
#endif
constexpr double kNodeTol = CREST_TEST_NODE_TOL;  // estimate at a node versus the node pose (m)

std::string slurp(const std::string& p) {
  std::ifstream in(p, std::ios::binary);
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

void writeText(const std::string& p, const std::string& s) { std::ofstream(p, std::ios::binary) << s; }

json methodBlock(const std::string& which) {
  if (which == "B")
    return {{"name", "B_baseline"}, {"method", "baseline"}, {"estimation_nodes", 11},
            {"baseline", {{"Qc_diag", {1000, 1000, 1000, 1, 1, 1}}, {"relative_error_tol", 1e-9}}}};
  return {{"name", "M2_fem_linear"}, {"method", "proposed"}, {"estimation_nodes", 11},
          {"proposed", {{"basis", "fem_linear"}, {"basis_parameters", {5, 5, 5, 5, 5, 5}}, {"divisions", 1},
                        {"strain_prior_sigma", {3000, 3000, 3000, 30, 30, 30}}, {"magnus_sigma", 1e-6}}}};
}

json request(const std::string& set, const std::string& which, const std::string& out, bool experimental = false) {
  return {{"schema", "crest/estimate/v1"},
          {"name", set + "-" + which},
          {"data", {{"mode", experimental ? "experimental" : "simulated"},
                    {"path", kSrc + (experimental ? "/data/exp/uiuc_tdcr/runs.bin" : "/data/sim/C1_helical/gt.bin")}}},
          {"measurements", kSrc + "/data/paper/measurements/" + set + ".json"},
          {"method", methodBlock(which)},
          {"output", {{"directory", kTmp + "/" + out}, {"overwrite", true}}}};
}

run::EstimationSummary runReq(const json& j) { return run::runEstimation(run::parseEstimationRequest(j.dump())); }

bool throws(const std::function<void()>& f) {
  try {
    f();
  } catch (const std::exception&) {
    return true;
  }
  return false;
}

}  // namespace

// --- SHA-256 --------------------------------------------------------------------------------------

TEST(Sha256, Fips180Vectors) {
  const std::string p = kTmp + "/sha_input.txt";
  writeText(p, "abc");
  CHECK(run::sha256File(p) == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
  writeText(p, "");
  CHECK(run::sha256File(p) == "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
  writeText(p, "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq");
  CHECK(run::sha256File(p) == "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
  writeText(p, std::string(1000000, 'a'));
  CHECK(run::sha256File(p) == "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");
  // Shipped dataset: the SHA-256 of 
  CHECK(run::sha256File(kSrc + "/data/sim/C1_helical/gt.bin") ==
        "58ea82da23730417e35d641c0ed431e49e4c241ee7bbbfb18cc8a68c960a32f0");
}

// --- request parsing -----------------------------------------------------------------------------

TEST(Request, DefaultsAndRelativePaths) {
  json j = request("S3", "M2", "unused");
  j["data"]["path"] = "gt.bin";
  j["measurements"] = "m.json";
  j["output"] = {{"directory", "out"}};
  const auto r = run::parseEstimationRequest(j.dump(), "/base/dir");
  CHECK(r.dataset_path == "/base/dir/gt.bin" && r.measurements_path == "/base/dir/m.json");
  CHECK(r.output_directory == "/base/dir/out" && !r.overwrite);
  CHECK(r.dense_points_between_nodes == 5);
  CHECK(r.method.proposed && r.method.basis == "fem_linear" && r.method.estimation_nodes == 11);
  for (double s : r.method.magnus_sigma) DOUBLES_EQUAL(1e-6, s, 0.0);
  const auto b = run::parseEstimationRequest(request("S3", "B", "x").dump());
  CHECK(!b.method.proposed && b.method.relative_error_tol == 1e-9 && b.method.Qc_diag[0] == 1000.0);
}

TEST(Request, Rejections) {
  const json ok = request("S3", "M2", "x");
  auto bad = [&](const std::function<void(json&)>& edit) {
    json j = ok;
    edit(j);
    return throws([&] { run::parseEstimationRequest(j.dump()); });
  };
  CHECK(!bad([](json&) {}));
  CHECK(bad([](json& j) { j["schema"] = "crest/estimate/v2"; }));
  CHECK(bad([](json& j) { j["extra"] = 1; }));
  CHECK(bad([](json& j) { j["data"]["mode"] = "mixed"; }));
  CHECK(bad([](json& j) { j["method"]["method"] = "other"; }));
  CHECK(bad([](json& j) { j["method"]["proposed"]["basis"] = "no_such_basis"; }));
  CHECK(bad([](json& j) { j["method"]["proposed"]["basis_parameters"] = {5, 5, 5}; }));
  CHECK(bad([](json& j) { j["method"]["proposed"]["basis_parameters"][0] = 5.5; }));
  CHECK(bad([](json& j) { j["method"]["proposed"]["divisions"] = 3; }));  // 10 not divisible by 3
  CHECK(bad([](json& j) { j["method"]["proposed"]["strain_prior_sigma"][2] = 0.0; }));
  CHECK(bad([](json& j) { j["method"]["proposed"]["magnus_sigma"] = {1e-6, 1e-6}; }));
  CHECK(bad([](json& j) { j["method"]["proposed"]["unknown"] = 1; }));
  CHECK(bad([](json& j) { j["method"]["estimation_nodes"] = 1; }));
  CHECK(bad([](json& j) { j["query"] = {{"dense_points_between_nodes", -1}}; }));
  CHECK(bad([](json& j) { j.erase("output"); }));
  json b = request("S3", "B", "x");
  b["method"]["baseline"]["Qc_diag"][4] = -1.0;
  CHECK(throws([&] { run::parseEstimationRequest(b.dump()); }));
}

// --- pipeline on the paper sets -------------------------------------------------------------------

TEST(Pipeline, SimulatedOutputsAreConsistent) {
  const auto sum = runReq(request("S3", "M2", "s3_m2"));
  LONGS_EQUAL(60, sum.n_runs);
  LONGS_EQUAL(0, static_cast<long>(sum.n_warnings));
  const std::string d = kTmp + "/s3_m2";
  for (const char* f : {"estimates.bin", "performance.bin", "metrics.json", "per_run.csv", "states.json",
                        "measurements.json", "run.resolved.json", "log.txt"})
    CHECK(fs::exists(d + "/" + f));
  CHECK(slurp(d + "/measurements.json") == slurp(kSrc + "/data/paper/measurements/S3.json"));

  const auto set = io::readMeasurementSet(kSrc + "/data/paper/measurements/S3.json");
  const auto est = io::parseEstimateBatch(io::readFileBytes(d + "/estimates.bin"));
  const auto gt = io::parseGtBatch(io::readFileBytes(kSrc + "/data/sim/C1_helical/gt.bin"));
  LONGS_EQUAL(60, static_cast<long>(est.runs.size()));
  const json metrics = json::parse(slurp(d + "/metrics.json"));
  const json states = json::parse(slurp(d + "/states.json"));
  double sum_avg = 0.0;
  for (size_t r = 0; r < est.runs.size(); ++r) {
    const auto& er = est.runs[r];
    const auto& g = gt.runs[r];
    CHECK(er.run_id == set.runs[r].run_id && er.run_id == g.run_id);
    CHECK(er.active_indices == set.runs[r].active_indices);
    LONGS_EQUAL(static_cast<long>(g.records.size()), static_cast<long>(er.records.size()));
    double err_sum = 0.0, err_max = 0.0;
    for (size_t k = 0; k < er.records.size(); ++k) {
      CHECK(std::memcmp(&er.records[k].s, &g.records[k].s, sizeof(double)) == 0);
      const double dx = er.records[k].p[0] - g.records[k].p[0], dy = er.records[k].p[1] - g.records[k].p[1],
                   dz = er.records[k].p[2] - g.records[k].p[2];
      const double e = std::sqrt(dx * dx + dy * dy + dz * dz);
      err_sum += e;
      err_max = std::max(err_max, e);
    }
    const json& mr = metrics["runs"][r];
    DOUBLES_EQUAL(mr["avg_pos_err_m"].get<double>(), err_sum / static_cast<double>(er.records.size()), 1e-15);
    DOUBLES_EQUAL(mr["max_pos_err_m"].get<double>(), err_max, 1e-15);
    sum_avg += mr["avg_pos_err_m"].get<double>();
    const json& sr = states["runs"][r];
    LONGS_EQUAL(36, static_cast<long>(sr["q"].size()));
    LONGS_EQUAL(11, static_cast<long>(sr["node_poses"].size()));
    // The estimate at the node arclengths (GT samples 36 k) equals the node poses up to the Magnus
    // factor residual: at a node the sampler may integrate the previous segment to its end
    // (g_{i-1} Exp(Omega_{i-1})) instead of returning g_i; measured at most 2.3e-11 m, exact at the base.
    // (The tolerance is a named variable: CppUnitLite's DOUBLES_EQUAL does not parenthesize its
    // threshold, so a conditional expression there is parsed into the comparison.)
    for (int i = 0; i <= 10; ++i) {
      const auto& rec = er.records[static_cast<size_t>(36 * i)];
      const double tol = (i == 0) ? 0.0 : kNodeTol;
      for (int c = 0; c < 3; ++c)
        DOUBLES_EQUAL(sr["node_poses"][i]["t"][c].get<double>(), rec.p[static_cast<size_t>(c)], tol);
    }
  }
  DOUBLES_EQUAL(metrics["aggregate"]["avg_pos_err_m"].get<double>(), sum_avg / 60.0, 1e-15);
  const auto perf = io::parsePerformanceFile(io::readFileBytes(d + "/performance.bin"));
  LONGS_EQUAL(1, static_cast<long>(perf.entries.size()));
  CHECK(perf.entries[0].values[0] == metrics["aggregate"]["avg_pos_err_m"].get<double>());
  CHECK(perf.entries[0].values[12] == metrics["aggregate"]["avg_iterations"].get<double>());
  CHECK(perf.entries[0].N_nodes == 11 && perf.entries[0].N_measurements.value_or(-1) == 0 && !perf.per_run);
  // per_run.csv: header and 60 rows.
  std::ifstream csv(d + "/per_run.csv");
  std::string line;
  int rows = -1;
  while (std::getline(csv, line)) ++rows;
  LONGS_EQUAL(60, rows);
  const json resolved = json::parse(slurp(d + "/run.resolved.json"));
  CHECK(resolved["build"]["setup"].is_string());
  CHECK(resolved["dataset_sha256"] == "58ea82da23730417e35d641c0ed431e49e4c241ee7bbbfb18cc8a68c960a32f0");
}

TEST(Pipeline, PoseNodeIndicesOfS1) {
  // S1 measures poses at L/2 and L: nodes 5 and 10 ((n-1)/2 and n-1). With M2 the estimate of a
  // run passes close to both measured poses at the node arclengths.
  runReq(request("S1", "M2", "s1_m2"));
  const auto set = io::readMeasurementSet(kSrc + "/data/paper/measurements/S1.json");
  const json states = json::parse(slurp(kTmp + "/s1_m2/states.json"));
  for (size_t r = 0; r < 5; ++r) {
    const auto& ms = set.runs[r].measurements;
    for (int k = 0; k < 2; ++k) {
      const int node = k == 0 ? 5 : 10;
      for (int c = 0; c < 3; ++c)
        CHECK(std::abs(states["runs"][r]["node_poses"][node]["t"][c].get<double>() - ms[static_cast<size_t>(k)].value[9 + c]) < 0.02);
    }
  }
}

TEST(Pipeline, S2AssociationWarnings) {
  const auto sb = runReq(request("S2", "B", "s2_b"));
  LONGS_EQUAL(120, static_cast<long>(sb.n_warnings));
  const std::string log = slurp(kTmp + "/s2_b/log.txt");
  CHECK(log.find("node 3 (s = 0.12 m)") != std::string::npos);
  CHECK(log.find("node 8 (s = 0.32 m)") != std::string::npos);
  const auto sp = runReq(request("S2", "M2", "s2_m2"));
  LONGS_EQUAL(0, static_cast<long>(sp.n_warnings));
}

TEST(Pipeline, ExperimentalDenseOutput) {
  runReq(request("E2_567", "M2", "e2_567_m2", true));
  const auto est = io::parseEstimateBatch(io::readFileBytes(kTmp + "/e2_567_m2/estimates.bin"));
  LONGS_EQUAL(5, static_cast<long>(est.runs.size()));
  for (const auto& r : est.runs) {
    LONGS_EQUAL(61, static_cast<long>(r.records.size()));  // (11 - 1) * 6 + 1
    CHECK(r.active_indices == std::vector<int32_t>({6, 8, 10}));
  }
  CHECK(est.runs[0].run_id == 6);  // dataset run ids
  const auto perf = io::parsePerformanceFile(io::readFileBytes(kTmp + "/e2_567_m2/performance.bin"));
  LONGS_EQUAL(3, perf.entries[0].N_measurements.value_or(-1));
  CHECK(perf.per_run.has_value());
  LONGS_EQUAL(5, static_cast<long>(perf.per_run->size()));
  CHECK(std::isnan((*perf.per_run)[1].tip_rot_err_deg));  // run 7: no measured tip direction
  const json m = json::parse(slurp(kTmp + "/e2_567_m2/metrics.json"));
  LONGS_EQUAL(4, m["aggregate"]["tip_rot_err"]["n_runs_with_direction"].get<long>());
  CHECK(m["runs"][1]["tip_rot_err_rad"].is_null());
}

// --- input checks --------------------------------------------------------------------------------

TEST(Pipeline, InputChecks) {
  // Experimental data with a simulated (noisy) set, and the reverse.
  CHECK(throws([] { runReq(request("S3", "M2", "bad1", true)); }));
  json j = request("E2_567", "M2", "bad2", false);
  CHECK(throws([&] { runReq(j); }));
  // Wrong dataset SHA-256 in the request.
  j = request("S3", "M2", "bad3");
  j["data"]["sha256"] = std::string(64, '0');
  CHECK(throws([&] { runReq(j); }));
  // A non-empty folder that is not a crest output is never replaced.
  const std::string other = kTmp + "/not_crest";
  fs::create_directories(other);
  writeText(other + "/keep.txt", "x");
  j = request("S3", "M2", "not_crest");
  CHECK(throws([&] { runReq(j); }));
  CHECK(fs::exists(other + "/keep.txt"));
  // An existing crest output is replaced only with overwrite.
  j = request("S3", "B", "s3_b");
  runReq(j);
  j["output"]["overwrite"] = false;
  CHECK(throws([&] { runReq(j); }));
}

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
