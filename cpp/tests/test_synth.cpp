/**
 * @file test_synth.cpp
 * @brief Tests of measurement synthesis and association.
 *
 * Covered: portable-v1 (std::mt19937 against the value required by the C++ standard; exact
 * uniforms; the published test vectors); paper mode against the synthesis loop that produced
 * the published measurements (S1, S2, S3, all 60 runs, bit patterns of values and sigmas), with the position draw order
 * detected for this compiler; the sequenced position draws in every order; experimental
 * subsampling; active indices; the association validator (S2 with the baseline:
 * nodes 3 and 8; no strain warning for the proposed method; positions between nodes; on-node
 * scenarios silent); rejection of arclengths outside [0, L], of arclengths without a GT sample,
 * of unknown run ids, and of malformed requests.
 */
#include <cmath>
#include <cstring>
#include <functional>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include <CppUnitLite/TestHarness.h>
#include <nlohmann/json.hpp>

#include "crest/io/BatchIO.h"
#include "crest/io/FileFormats.h"
#include "crest/synth/Association.h"
#include "crest/synth/BatchUtils.h"
#include "crest/synth/PortableRng.h"
#include "crest/synth/Synthesis.h"

using namespace crest;
using io::MeasurementType;

namespace {

const std::string kSource = CREST_SOURCE_DIR;
const std::string kGt = kSource + "/data/sim/C1_helical/gt.bin";
const std::string kExp = kSource + "/data/exp/uiuc_tdcr/runs.bin";

uint64_t bits(double v) {
  uint64_t b;
  std::memcpy(&b, &v, sizeof b);
  return b;
}

bool throwsRuntime(const std::function<void()>& f) {
  try {
    f();
  } catch (const std::runtime_error&) {
    return true;
  }
  return false;
}

synth::SynthesisRequest simRequest(std::vector<synth::SensorSpec> sensors, const std::string& order = "") {
  synth::SynthesisRequest r;
  r.scenario = "test";
  r.dataset_name = "C1_helical";
  r.dataset_path = kGt;
  r.sensors = std::move(sensors);
  r.position_draw_order = order.empty() ? synth::detectPaperPositionDrawOrder() : order;
  r.rng_mode = "paper";
  return r;
}

synth::SensorSpec sensor(MeasurementType t, std::vector<double> s, bool fraction = true) {
  synth::SensorSpec x;
  x.type = t;
  x.s = std::move(s);
  x.s_is_fraction = fraction;
  return x;
}

synth::SynthesisRequest expRequest(std::vector<int32_t> disks, std::optional<std::vector<int32_t>> runs = {}) {
  synth::SynthesisRequest r;
  r.scenario = "test";
  r.experimental = true;
  r.dataset_name = "uiuc_tdcr";
  r.dataset_path = kExp;
  r.active_disks = std::move(disks);
  r.run_ids = std::move(runs);
  r.rng_mode = "none";
  r.rng_seed.reset();
  return r;
}

bool sameVec(const std::vector<double>& a, const double* b, size_t n) {
  if (a.size() != n) return false;
  for (size_t i = 0; i < n; ++i) {
    if (bits(a[i]) != bits(b[i])) return false;
  }
  return true;
}

}  // namespace

// --- portable-v1 -------------------------------------------------------------------------------

TEST(Portable, Mt19937StandardValue) {
  std::mt19937 g;  // default seed 5489: the 10000th output is 4123659995 ([rand.predef])
  g.discard(9999);
  CHECK(g() == 4123659995u);
}

TEST(Portable, UniformsExactAndOpen) {
  CHECK(synth::portableUniform(0u, 0u) == 0.5 / 4503599627370496.0);
  CHECK(synth::portableUniform(0xFFFFFFFFu, 0xFFFFFFFFu) < 1.0);
  CHECK(synth::portableUniform(0xFFFFFFFFu, 0xFFFFFFFFu) == (4503599627370495.0 + 0.5) / 4503599627370496.0);
  CHECK(synth::portableUniform(0x12345678u, 0x9ABCDEF0u) ==
        ((0x12345678u >> 6) * 67108864.0 + (0x9ABCDEF0u >> 6) + 0.5) / 4503599627370496.0);
}

TEST(Portable, PublishedVectors) {
  const auto v = nlohmann::json::parse(io::readFileBytes(kSource + "/cpp/tests/data/portable_rng_v1.json"));
  CHECK(v["algorithm"] == "portable-v1");
  const uint32_t seed = v["seed"].get<uint32_t>();
  std::mt19937 g(seed);
  for (const auto& w : v["words"]) CHECK(static_cast<uint32_t>(g()) == w.get<uint32_t>());
  synth::PortableNormalStream st(seed);
  synth::PortableNormalStream st2(seed);
  for (const auto& u : v["uniforms"]) CHECK(bits(st.nextUniform()) == bits(u.get<double>()));
  int64_t max_ulp = 0;
  for (const auto& z : v["normals"]) {
    const double a = st2.next(), b = z.get<double>();
    int64_t ia, ib;
    std::memcpy(&ia, &a, 8);
    std::memcpy(&ib, &b, 8);
    max_ulp = std::max<int64_t>(max_ulp, std::llabs(ia - ib));
  }
  // Exact on the platform that produced the vectors; a few ulp elsewhere (libm).
  CHECK(max_ulp <= 4);
  CHECK(st2.count() == v["normals"].size());
}

// --- paper mode against the published synthesis ----------------------------------------------------

TEST(PaperMode, DetectedOrderAndSequencedDraws) {
  const std::string order = synth::detectPaperPositionDrawOrder();
  CHECK(!order.empty());
  for (const std::string o : {"xyz", "xzy", "yxz", "yzx", "zxy", "zyx"}) {
    std::mt19937 a(7), b(7);
    std::normal_distribution<double> d(0.0, 1.0);
    const gtsam::Point3 p(0.1, -0.2, 0.3);
    const gtsam::Point3 q = synth::perturbPoint3Sequenced(p, 1e-3, a, o);
    double n[3];
    for (char ax : o) n[ax - 'x'] = d(b);
    CHECK(bits(q.x()) == bits(p.x() + n[0] * 1e-3) && bits(q.y()) == bits(p.y() + n[1] * 1e-3) &&
          bits(q.z()) == bits(p.z() + n[2] * 1e-3));
  }
}

// The synthesis loops that produced the published measurements of S1, S2, S3, restated with the
// helpers of BatchUtils.h; crest_synthesize must give the same bits.
TEST(PaperMode, MatchesPublishedSynthesis) {
  const double sig_pos = 0.001, sig_rot = 0.01;
  gtsam::Vector6 phys;
  phys << sig_rot, sig_rot, sig_rot, sig_pos, sig_pos, sig_pos;
  const gtsam::Vector6 pose_model = phys * std::sqrt(10.0);
  const gtsam::Vector6 strain_sig = gtsam::Vector6::Constant(0.05);
  const gtsam::Vector6 strain_model = strain_sig * std::sqrt(10.0);
  const gtsam::Vector3 pos_model = gtsam::Vector3::Constant(sig_pos * std::sqrt(10.0));

  for (int scenario = 0; scenario < 3; ++scenario) {
    std::vector<synth::SensorSpec> sensors;
    if (scenario == 0) sensors = {sensor(MeasurementType::Pose, {0.5, 1.0})};
    if (scenario == 1) sensors = {sensor(MeasurementType::Strain, {0.25, 0.5, 0.75}), sensor(MeasurementType::Pose, {1.0})};
    if (scenario == 2) sensors = {sensor(MeasurementType::Position, {0.2, 0.4, 0.6, 0.8, 1.0})};
    const io::MeasurementSet set = synth::synthesize(simRequest(sensors));
    LONGS_EQUAL(60, static_cast<long>(set.runs.size()));

    auto fs = batch::openInputBinaryOrThrow(kGt);
    const int32_t n_runs = batch::readBatchRunCount(fs);
    std::mt19937 gen(42);
    for (int32_t r = 0; r < n_runs; ++r) {
      const auto gt = batch::readGroundTruthRun(fs);
      const double L = gt.total_length;
      const auto& ms = set.runs[static_cast<size_t>(r)].measurements;
      LONGS_EQUAL(gt.id, set.runs[static_cast<size_t>(r)].run_id);
      CHECK(bits(L) == bits(set.runs[static_cast<size_t>(r)].L));
      auto checkPose = [&](const io::MeasurementRecord& m, const gtsam::Pose3& p) {
        const gtsam::Matrix3 R = p.rotation().matrix();
        double v[12];
        for (int i = 0; i < 3; ++i)
          for (int j = 0; j < 3; ++j) v[3 * i + j] = R(i, j);
        v[9] = p.translation().x();
        v[10] = p.translation().y();
        v[11] = p.translation().z();
        return m.type == MeasurementType::Pose && sameVec(m.value, v, 12) && sameVec(m.sigma, pose_model.data(), 6);
      };
      if (scenario == 1) {
        size_t k = 0;
        for (double s : {0.25 * L, 0.50 * L, 0.75 * L}) {
          const auto gs = batch::getSampleAt(gt, s);
          const gtsam::Vector6 v = batch::perturbVector(gs.strain, strain_sig, gen);
          CHECK(sameVec(ms[k].value, v.data(), 6) && sameVec(ms[k].sigma, strain_model.data(), 6));
          CHECK(bits(ms[k].s) == bits(s));
          ++k;
        }
        const auto tip = batch::getSampleAt(gt, L);
        CHECK(checkPose(ms[3], batch::perturbPose(tip.pose, phys, gen)));
      } else if (scenario == 2) {
        for (int k = 1; k <= 5; ++k) {
          const double s = L * static_cast<double>(k) / 5.0;
          const auto gs = batch::getSampleAt(gt, s);
          const gtsam::Point3 p = batch::perturbPoint3(gs.pose.translation(), sig_pos, gen);
          const double v[3] = {p.x(), p.y(), p.z()};
          CHECK(sameVec(ms[static_cast<size_t>(k - 1)].value, v, 3));
          CHECK(sameVec(ms[static_cast<size_t>(k - 1)].sigma, pos_model.data(), 3));
          // Requested arclength f * L; the published synthesis used L * k / 5.0. Both have the same nodes.
          CHECK(std::abs(ms[static_cast<size_t>(k - 1)].s - s) < 1e-15);
        }
      } else {
        const auto mid = batch::getSampleAt(gt, L * 0.5);
        const auto tip = batch::getSampleAt(gt, L);
        const gtsam::Pose3 a = batch::perturbPose(mid.pose, phys, gen);
        const gtsam::Pose3 b = batch::perturbPose(tip.pose, phys, gen);
        CHECK(checkPose(ms[0], a) && checkPose(ms[1], b));
        CHECK(synth::poseNodeIndex(ms[0].s, L, 11) == 5 && synth::poseNodeIndex(ms[1].s, L, 11) == 10);
      }
    }
  }
}

TEST(PaperMode, ActiveIndices) {
  using V = std::vector<int32_t>;
  CHECK((synth::synthesize(simRequest({sensor(MeasurementType::Pose, {0.5, 1.0})})).runs[0].active_indices == V{5, 10}));
  CHECK((synth::synthesize(simRequest({sensor(MeasurementType::Strain, {0.25, 0.5, 0.75}),
                                       sensor(MeasurementType::Pose, {1.0})}))
             .runs[7].active_indices == V{2, 5, 7, 10}));
  CHECK((synth::synthesize(simRequest({sensor(MeasurementType::Position, {0.2, 0.4, 0.6, 0.8, 1.0})}))
             .runs[59].active_indices == V{2, 4, 6, 8, 10}));
  CHECK((synth::synthesize(expRequest({2, 4, 6, 8, 10})).runs[3].active_indices == V{2, 4, 6, 8, 10}));
  CHECK((synth::synthesize(expRequest({10, 8, 6})).runs[0].active_indices == V{6, 8, 10}));
}

// --- experimental subsampling ------------------------------------------------------------------

TEST(Experimental, Subsampling) {
  const auto set = synth::synthesize(expRequest({10, 6, 8}, std::vector<int32_t>{6, 7, 8, 9, 10}));
  LONGS_EQUAL(5, static_cast<long>(set.runs.size()));
  CHECK(set.rng_mode == "none" && !set.rng_seed);
  const auto exp = io::parseExpBatch(io::readFileBytes(kExp));
  const double sigma = 1e-3 * std::sqrt(10.0);
  for (size_t r = 0; r < 5; ++r) {
    const auto& run = set.runs[r];
    const auto& src = exp.runs[5 + r];
    LONGS_EQUAL(src.run_id, run.run_id);
    CHECK(bits(run.L) == bits(src.records.back().s));
    LONGS_EQUAL(3, static_cast<long>(run.measurements.size()));
    const int disks[3] = {6, 8, 10};  // disk order, whatever the order of active_disks
    for (size_t k = 0; k < 3; ++k) {
      const auto& m = run.measurements[k];
      const auto& rec = src.records[static_cast<size_t>(disks[k])];
      CHECK(m.type == MeasurementType::Position && bits(m.s) == bits(rec.s));
      CHECK(sameVec(m.value, rec.p.data(), 3));
      for (double sg : m.sigma) CHECK(bits(sg) == bits(sigma));
    }
  }
  CHECK(throwsRuntime([] { synth::synthesize(expRequest({11})); }));
}

// --- portable mode -----------------------------------------------------------------------------

TEST(PortableMode, ConsumptionOrder) {
  auto req = simRequest({sensor(MeasurementType::Position, {0.2, 0.4}), sensor(MeasurementType::Pose, {1.0})});
  req.rng_mode = "portable";
  const auto set = synth::synthesize(req);
  CHECK(set.generator.back().second == "portable-v1");
  synth::PortableNormalStream st(42);
  auto fs = batch::openInputBinaryOrThrow(kGt);
  batch::readBatchRunCount(fs);
  for (int r = 0; r < 3; ++r) {
    const auto gt = batch::readGroundTruthRun(fs);
    const auto& ms = set.runs[static_cast<size_t>(r)].measurements;
    for (size_t k = 0; k < 2; ++k) {
      const gtsam::Point3 p = batch::getSampleAt(gt, (k == 0 ? 0.2 : 0.4) * gt.total_length).pose.translation();
      const double nx = st.next(), ny = st.next(), nz = st.next();
      const double v[3] = {p.x() + nx * 1e-3, p.y() + ny * 1e-3, p.z() + nz * 1e-3};
      CHECK(sameVec(ms[k].value, v, 3));
    }
    gtsam::Vector6 noise;
    for (int i = 0; i < 6; ++i) noise(i) = st.next() * (i < 3 ? 1e-2 : 1e-3);
    const gtsam::Pose3 q = batch::getSampleAt(gt, gt.total_length).pose.expmap(noise);
    CHECK(bits(ms[2].value[9]) == bits(q.translation().x()) && bits(ms[2].value[0]) == bits(q.rotation().matrix()(0, 0)));
  }
}

// --- association validator ---------------------------------------------------------------------

TEST(Validator, S2BaselineWarnsAtNodes3And8) {
  const auto set = synth::synthesize(simRequest({sensor(MeasurementType::Strain, {0.25, 0.5, 0.75}),
                                                 sensor(MeasurementType::Pose, {1.0})}));
  const auto wb = synth::validateAssociation(set, synth::Method::Baseline, 11);
  LONGS_EQUAL(120, static_cast<long>(wb.size()));
  for (size_t i = 0; i < wb.size(); ++i) {
    CHECK(wb[i].type == MeasurementType::Strain);
    CHECK(wb[i].node_baseline == (i % 2 == 0 ? 3 : 8));
    CHECK(std::abs(wb[i].offset - 0.02) < 1e-12);
    CHECK(wb[i].message.find(i % 2 == 0 ? "node 3 (s = 0.12 m)" : "node 8 (s = 0.32 m)") != std::string::npos);
    CHECK(wb[i].message.find("exact arclength") != std::string::npos);
  }
  CHECK(synth::validateAssociation(set, synth::Method::Proposed, 11).empty());
}

TEST(Validator, OnNodeScenariosAreSilent) {
  for (const auto& sensors : std::vector<std::vector<synth::SensorSpec>>{
           {sensor(MeasurementType::Pose, {0.5, 1.0})},
           {sensor(MeasurementType::Position, {0.2, 0.4, 0.6, 0.8, 1.0})}}) {
    const auto set = synth::synthesize(simRequest(sensors));
    CHECK(synth::validateAssociation(set, synth::Method::Proposed, 11).empty());
    CHECK(synth::validateAssociation(set, synth::Method::Baseline, 11).empty());
  }
  for (const auto& disks : std::vector<std::vector<int32_t>>{{2, 4, 6, 8, 10}, {6, 8, 10}}) {
    const auto set = synth::synthesize(expRequest(disks));
    CHECK(synth::validateAssociation(set, synth::Method::Proposed, 11).empty());
    CHECK(synth::validateAssociation(set, synth::Method::Baseline, 11).empty());
  }
  // E1 with 12 nodes: the disks are no longer on nodes.
  CHECK(!synth::validateAssociation(synth::synthesize(expRequest({2, 4, 6, 8, 10})), synth::Method::Proposed, 12).empty());
}

TEST(Validator, PositionBetweenNodesNamesEachMethodsNode) {
  // 0.05999999999999999 m is the exact midpoint of nodes 1 and 2 for L = 0.39999999999999997 m in
  // both grids (s / ds = 1.5): the proposed method takes the lower index, the baseline rounds away
  // from zero. 0.07 m: both take node 2.
  const auto set = synth::synthesize(simRequest({sensor(MeasurementType::Position, {0.05999999999999999, 0.07}, false)}));
  const auto w = synth::validateAssociation(set, synth::Method::Proposed, 11);
  LONGS_EQUAL(120, static_cast<long>(w.size()));
  CHECK(w[0].node_proposed == 1 && w[0].node_baseline == 2);
  CHECK(w[0].message.find("proposed method uses node 1") != std::string::npos);
  CHECK(w[0].message.find("baseline node 2") != std::string::npos);
  CHECK(w[1].node_proposed == 2 && w[1].node_baseline == 2);
  CHECK(bits(set.runs[0].measurements[0].s) == bits(0.05999999999999999));  // requested arclength kept
}

TEST(Validator, Rejections) {
  CHECK(throwsRuntime([] { synth::synthesize(simRequest({sensor(MeasurementType::Position, {1.01})})); }));
  CHECK(throwsRuntime([] { synth::synthesize(simRequest({sensor(MeasurementType::Position, {-0.01})})); }));
  CHECK(throwsRuntime([] { synth::synthesize(simRequest({sensor(MeasurementType::Position, {0.0005}, false)})); }));
  auto req = simRequest({sensor(MeasurementType::Pose, {1.0})});
  req.run_ids = std::vector<int32_t>{3, 61};
  CHECK(throwsRuntime([&] { synth::synthesize(req); }));
}

TEST(Requests, ParseAndReject) {
  const std::string good = R"({"schema": "crest/synthesis/v1", "scenario": "S3",
    "data": {"mode": "simulated", "name": "C1_helical", "path": "x.bin", "sha256": null, "runs": [1, 2]},
    "nodes": 11, "sensors": [{"type": "position", "s": [0.2, 1.0], "s_unit": "fraction"}],
    "noise": {"position": 0.001, "rotation": 0.01, "strain": [0.05, 0.05, 0.05, 0.05, 0.05, 0.05]},
    "variance_inflation": 10, "rng": {"mode": "paper", "seed": 42, "position_draw_order": "zyx"}})";
  const auto r = synth::parseSynthesisRequest(good);
  CHECK(r.position_draw_order == "zyx" && r.run_ids && r.run_ids->size() == 2 && r.sensors[0].s.size() == 2);
  auto bad = [&](const std::string& from, const std::string& to) {
    std::string t = good;
    const auto p = t.find(from);
    if (p == std::string::npos) throw std::logic_error("test setup");
    t.replace(p, from.size(), to);
    return throwsRuntime([&] { synth::parseSynthesisRequest(t); });
  };
  CHECK(bad("\"zyx\"", "\"zzx\""));
  CHECK(bad("\"paper\"", "\"none\""));
  CHECK(bad("\"nodes\": 11", "\"nodes\": 1"));
  CHECK(bad("\"s_unit\": \"fraction\"", "\"s_unit\": \"mm\""));
  CHECK(bad("\"scenario\"", "\"scenery\""));
  CHECK(bad("\"simulated\"", "\"experimental\""));
  CHECK(bad("\"position\": 0.001", "\"position\": 0"));
}

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
