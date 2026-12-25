/**
 * @file test_io.cpp
 * @brief Tests of the data layer.
 *
 * Covered: byte-exact round trip of every shipped binary file through the exact readers and
 * writers of FileFormats.h; agreement of these readers with the BatchIO readers of the
 * estimators on the shipped files; agreement with the BatchIO writers of estimate and performance
 * files (including the per-run block of experimental files); size checks (truncated files, trailing bytes);
 * bit-identical write-read round trip of measurement sets on special values and on
 * random bit patterns; rejection of malformed measurement sets.
 *
 * CREST_SOURCE_DIR (compile definition) locates the shipped datasets.
 */
#include <cmath>
#include <cstdint>
#include <cstring>
#include <algorithm>
#include <functional>
#include <fstream>
#include <limits>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>

#include <CppUnitLite/TestHarness.h>

#include "crest/io/BatchIO.h"
#include "crest/io/FileFormats.h"
#include "crest/io/MeasurementSetIO.h"

using namespace crest::io;

namespace {

const std::string kSource = CREST_SOURCE_DIR;
const std::string kGt = kSource + "/data/sim/C1_helical/gt.bin";
const std::string kExp = kSource + "/data/exp/uiuc_tdcr/runs.bin";

uint64_t bits(double v) {
  uint64_t b;
  std::memcpy(&b, &v, sizeof b);
  return b;
}

double fromBits(uint64_t b) {
  double v;
  std::memcpy(&v, &b, sizeof v);
  return v;
}

bool expectThrow(const std::function<void()>& f) {
  try {
    f();
  } catch (const std::runtime_error&) {
    return true;
  }
  return false;
}

std::string tmpPath(const std::string& name) { return std::string(CREST_TEST_TMP_DIR) + "/" + name; }

}  // namespace

// --- Shipped binary files -------------------------------------------------------------------

TEST(ShippedFiles, GtBatchRoundTripAndLayout) {
  const std::string bytes = readFileBytes(kGt);
  const GtBatch b = parseGtBatch(bytes);
  CHECK(serializeGtBatch(b) == bytes);
  LONGS_EQUAL(60, static_cast<long>(b.runs.size()));
  for (size_t r = 0; r < b.runs.size(); ++r) {
    LONGS_EQUAL(static_cast<long>(r + 1), b.runs[r].run_id);
    LONGS_EQUAL(361, static_cast<long>(b.runs[r].records.size()));
  }
}

TEST(ShippedFiles, GtBatchAgreesWithBatchReader) {
  const GtBatch b = parseGtBatch(readFileBytes(kGt));
  auto in = crest::batch::openInputBinaryOrThrow(kGt);
  LONGS_EQUAL(60, crest::batch::readBatchRunCount(in));
  for (const auto& run : b.runs) {
    const auto gt = crest::batch::readGroundTruthRun(in);
    LONGS_EQUAL(run.run_id, gt.id);
    CHECK(bits(gt.total_length) == bits(run.records.back().s));
    for (size_t i = 0; i < run.records.size(); ++i) {
      const auto& rec = run.records[i];
      const auto& node = gt.nodes[i];
      CHECK(bits(node.s) == bits(rec.s));
      const auto t = node.pose.translation();
      const auto R = node.pose.rotation().matrix();
      for (int k = 0; k < 3; ++k) CHECK(bits(t(k)) == bits(rec.p[k]));
      for (int k = 0; k < 9; ++k) CHECK(bits(R.data()[k]) == bits(rec.R[k]));  // column-major
      for (int k = 0; k < 6; ++k) CHECK(bits(node.strain(k)) == bits(rec.strain[k]));
    }
  }
}

TEST(ShippedFiles, ExperimentalRoundTripPlaceholdersAndBatchReader) {
  const std::string bytes = readFileBytes(kExp);
  const ExpBatch b = parseExpBatch(bytes);
  CHECK(serializeExpBatch(b) == bytes);
  LONGS_EQUAL(20, static_cast<long>(b.runs.size()));
  auto in = crest::batch::openInputBinaryOrThrow(kExp);
  LONGS_EQUAL(20, crest::batch::readBatchRunCount(in));
  for (const auto& run : b.runs) {
    LONGS_EQUAL(11, static_cast<long>(run.records.size()));
    CHECK(checkExperimentalPlaceholders(run.records).empty());
    const auto batch_run = crest::batch::readExperimentalRun(in);
    LONGS_EQUAL(run.run_id, batch_run.gt.id);
    CHECK(batch_run.has_tip_direction == (run.has_tip_direction == 1));
    for (size_t i = 0; i < run.records.size(); ++i) {
      const auto t = batch_run.gt.nodes[i].pose.translation();
      for (int k = 0; k < 3; ++k) CHECK(bits(t(k)) == bits(run.records[i].p[k]));
    }
    if (run.has_tip_direction == 1) {
      // The BatchIO reader normalizes the stored direction.
      const gtsam::Vector3 d(run.tip_direction[0], run.tip_direction[1], run.tip_direction[2]);
      CHECK((batch_run.tip_direction - d / d.norm()).norm() == 0.0);
    } else {
      for (double v : run.tip_direction) CHECK(v == 0.0);
    }
  }
}

// --- BatchIO writers ------------------------------------------------------------------------

TEST(BatchWriters, EstimateFile) {
  const std::string path = tmpPath("test_io_estimate.bin");
  {
    auto out = crest::batch::openOutputBinaryOrThrow(path);
    crest::batch::writeBatchRunCount(out, 2);
    for (int32_t run = 1; run <= 2; ++run) {
      crest::batch::writeEstimatedRunHeader(out, run * 7, 3, {2, 5, 7, 10});
      for (int i = 0; i < 3; ++i) {
        const gtsam::Pose3 pose(gtsam::Rot3::RzRyRx(0.1 * i, -0.2 * run, 0.3), gtsam::Point3(i, -run, 0.5 * i));
        gtsam::Vector6 strain;
        strain << 0.1 * i, 0.2, -0.3 * run, 1e-3, -2e-3, 1.0 + 1e-4 * i;
        crest::batch::writeEstimatedNode(out, 0.1 * i, pose, strain);
      }
    }
  }
  const std::string bytes = readFileBytes(path);
  const EstimateBatch b = parseEstimateBatch(bytes);
  CHECK(serializeEstimateBatch(b) == bytes);
  LONGS_EQUAL(2, static_cast<long>(b.runs.size()));
  LONGS_EQUAL(14, b.runs[1].run_id);
  CHECK((b.runs[0].active_indices == std::vector<int32_t>{2, 5, 7, 10}));
  const gtsam::Pose3 pose(gtsam::Rot3::RzRyRx(0.2, -0.4, 0.3), gtsam::Point3(2, -2, 1.0));
  const auto& rec = b.runs[1].records[2];
  const auto R = pose.rotation().matrix();
  for (int k = 0; k < 9; ++k) CHECK(bits(R.data()[k]) == bits(rec.R[k]));
  CHECK(bits(rec.s) == bits(0.1 * 2));
  CHECK(bits(rec.strain[2]) == bits(-0.3 * 2));
}

TEST(BatchWriters, PerformanceFileAndExperimentalBlock) {
  const std::string path = tmpPath("test_io_perf.bin");
  crest::batch::PerformanceEntry e;
  e.N_nodes = 11;
  e.N_measurements = 3;
  e.avg_pos_err = 1.85e-3;
  e.max_rot_err = std::numeric_limits<double>::quiet_NaN();
  e.std_iters = 4.87;
  crest::batch::writePerformanceFile(path, {{11, e}});
  {
    const PerformanceFile f = parsePerformanceFile(readFileBytes(path));
    LONGS_EQUAL(120, f.entry_bytes);
    LONGS_EQUAL(1, static_cast<long>(f.entries.size()));
    CHECK(!f.per_run);
    LONGS_EQUAL(3, *f.entries[0].N_measurements);
    CHECK(bits(f.entries[0].values[0]) == bits(1.85e-3));
    CHECK(std::isnan(f.entries[0].values[5]));
    CHECK(serializePerformanceFile(f) == readFileBytes(path));
    // The BatchIO reader reads what the exact writer writes.
    const auto entries = crest::batch::readPerformanceFile(path);
    LONGS_EQUAL(1, static_cast<long>(entries.size()));
    CHECK(bits(entries.at(11).std_iters) == bits(4.87));
  }
  // Per-run block exactly as appended by main_{Magnus,Lilge}_exp.cpp.
  {
    std::ofstream fa(path, std::ios::binary | std::ios::app);
    const int32_t nr = 2;
    fa.write(reinterpret_cast<const char*>(&nr), sizeof nr);
    const double rows[2][3] = {{0.68, 12.0, 10.1}, {0.71, 8.0, std::numeric_limits<double>::quiet_NaN()}};
    for (const auto& row : rows) fa.write(reinterpret_cast<const char*>(row), sizeof row);
  }
  const std::string bytes = readFileBytes(path);
  LONGS_EQUAL(120 + 4 + 2 * 24, static_cast<long>(bytes.size()));
  const PerformanceFile f = parsePerformanceFile(bytes);
  CHECK(f.per_run && f.per_run->size() == 2);
  CHECK(bits((*f.per_run)[0].iterations) == bits(12.0));
  CHECK(std::isnan((*f.per_run)[1].tip_rot_err_deg));
  CHECK(serializePerformanceFile(f) == bytes);
  // Characterization of the BatchIO reader: it returns no entries for a file with a per-run
  // block, so an upsert into an experimental file keeps only the newest entry.
  CHECK(crest::batch::readPerformanceFile(path, /*key_by_measurements=*/true).empty());
}

TEST(BatchWriters, PerformanceLayout116) {
  std::string bytes;
  for (int32_t n : {11, 21}) {
    bytes.append(reinterpret_cast<const char*>(&n), 4);
    for (int i = 0; i < 14; ++i) {
      const double v = n + 0.5 * i;
      bytes.append(reinterpret_cast<const char*>(&v), 8);
    }
  }
  const PerformanceFile f = parsePerformanceFile(bytes);
  LONGS_EQUAL(116, f.entry_bytes);
  LONGS_EQUAL(2, static_cast<long>(f.entries.size()));
  CHECK(!f.entries[1].N_measurements);
  LONGS_EQUAL(21, f.entries[1].N_nodes);
  CHECK(serializePerformanceFile(f) == bytes);
}

// --- Size checks ----------------------------------------------------------------------------

TEST(SizeChecks, TruncatedAndTrailing) {
  const std::string bytes = readFileBytes(kGt);
  CHECK(expectThrow([&] { parseGtBatch(bytes.substr(0, bytes.size() - 1)); }));
  CHECK(expectThrow([&] { parseGtBatch(bytes + std::string(1, '\0')); }));
  CHECK(expectThrow([&] { parseExpBatch(bytes); }));  // format (a) read as (d)
  const std::string exp = readFileBytes(kExp);
  CHECK(expectThrow([&] { parseGtBatch(exp); }));     // format (d) read as (a)
  CHECK(expectThrow([&] { parsePerformanceFile(std::string(121, '\0')); }));
  CHECK(expectThrow([&] { parseGtSingle(std::string(3, '\0')); }));
}

TEST(SizeChecks, GtSingleRoundTrip) {
  std::vector<Record152> recs(4);
  for (size_t i = 0; i < recs.size(); ++i) {
    recs[i].s = 0.1 * i;
    recs[i].R = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    recs[i].strain = {0, 0, 0, 0, 0, 1};
  }
  const std::string bytes = serializeGtSingle(recs);
  LONGS_EQUAL(4 + 4 * 152, static_cast<long>(bytes.size()));
  const auto back = parseGtSingle(bytes);
  CHECK(serializeGtSingle(back) == bytes);
}

// --- Measurement sets -----------------------------------------------------------------------

namespace {

MeasurementSet sampleSet(const std::vector<double>& pool) {
  MeasurementSet set;
  set.scenario = "test";
  set.rng_mode = "paper";
  set.rng_seed = 42;
  set.validator_nodes = 11;
  set.dataset = "C1_helical";
  set.dataset_sha256 = "58ea82da23730417e35d641c0ed431e49e4c241ee7bbbfb18cc8a68c960a32f0";
  size_t k = 0;
  auto next = [&] { return pool[k++ % pool.size()]; };
  for (int32_t r = 1; r <= 3; ++r) {
    RunMeasurements run;
    run.run_id = r;
    run.L = 0.39999999999999997;
    run.active_indices = {2, 5, 7, 10};
    for (MeasurementType t : {MeasurementType::Strain, MeasurementType::Pose, MeasurementType::Position}) {
      MeasurementRecord m;
      m.type = t;
      m.s = 0.25 * run.L * r;
      for (size_t i = 0; i < valueSize(t); ++i) m.value.push_back(next());
      for (size_t i = 0; i < sigmaSize(t); ++i) m.sigma.push_back(std::fabs(next()) + 1e-300);
      run.measurements.push_back(m);
    }
    set.runs.push_back(run);
  }
  return set;
}

bool bitIdentical(const MeasurementSet& a, const MeasurementSet& b) {
  if (a.scenario != b.scenario || a.rng_mode != b.rng_mode || a.rng_seed != b.rng_seed ||
      a.validator_nodes != b.validator_nodes || a.dataset != b.dataset || a.dataset_sha256 != b.dataset_sha256 ||
      a.runs.size() != b.runs.size()) {
    return false;
  }
  for (size_t r = 0; r < a.runs.size(); ++r) {
    const auto &x = a.runs[r], &y = b.runs[r];
    if (x.run_id != y.run_id || bits(x.L) != bits(y.L) || x.active_indices != y.active_indices ||
        x.measurements.size() != y.measurements.size()) {
      return false;
    }
    for (size_t m = 0; m < x.measurements.size(); ++m) {
      const auto &p = x.measurements[m], &q = y.measurements[m];
      if (p.type != q.type || bits(p.s) != bits(q.s) || p.value.size() != q.value.size() ||
          p.sigma.size() != q.sigma.size()) {
        return false;
      }
      for (size_t i = 0; i < p.value.size(); ++i) {
        if (bits(p.value[i]) != bits(q.value[i])) return false;
      }
      for (size_t i = 0; i < p.sigma.size(); ++i) {
        if (bits(p.sigma[i]) != bits(q.sigma[i])) return false;
      }
    }
  }
  return true;
}

}  // namespace

TEST(MeasurementSets, RoundTripSpecialValues) {
  const std::vector<double> pool = {0.0,
                                    -0.0,
                                    0.1,
                                    1.0 / 3.0,
                                    -2.5e-17,
                                    std::numeric_limits<double>::denorm_min(),
                                    -std::numeric_limits<double>::denorm_min(),
                                    std::numeric_limits<double>::min(),
                                    std::numeric_limits<double>::max(),
                                    -std::numeric_limits<double>::max(),
                                    std::nextafter(1.0, 2.0),
                                    std::nextafter(1.0, 0.0),
                                    1e-3 * std::sqrt(10.0),
                                    9007199254740993.0,
                                    123456789.0};
  const MeasurementSet set = sampleSet(pool);
  const std::string text = serializeMeasurementSet(set);
  const MeasurementSet back = parseMeasurementSet(text);
  CHECK(bitIdentical(set, back));
  CHECK(serializeMeasurementSet(back) == text);
  // File wrappers.
  const std::string path = tmpPath("test_io_measurements.json");
  writeMeasurementSet(path, set);
  CHECK(bitIdentical(set, readMeasurementSet(path)));
}

TEST(MeasurementSets, RoundTripRandomBitPatterns) {
  std::mt19937_64 gen(20261026);
  std::vector<double> pool;
  while (pool.size() < 200000) {
    const double v = fromBits(gen());
    if (std::isfinite(v)) pool.push_back(v);
  }
  // 200000 values through 3 runs of 3 measurements per call; cycle through the pool.
  size_t offset = 0;
  long checked = 0;
  while (offset < pool.size()) {
    const std::vector<double> chunk(pool.begin() + static_cast<long>(offset),
                                    pool.begin() + static_cast<long>(std::min(pool.size(), offset + 63)));
    offset += 63;
    const MeasurementSet set = sampleSet(chunk);
    const MeasurementSet back = parseMeasurementSet(serializeMeasurementSet(set));
    CHECK(bitIdentical(set, back));
    ++checked;
  }
  CHECK(checked > 3000);
}

TEST(MeasurementSets, Rejections) {
  const MeasurementSet good = sampleSet({0.5, 0.25, 0.125});
  const std::string text = serializeMeasurementSet(good);
  auto replaced = [&](const std::string& from, const std::string& to) -> std::string {
    std::string t = text;
    const auto pos = t.find(from);
    if (pos == std::string::npos) throw std::logic_error("test setup: \"" + from + "\" not in the serialization");
    t.replace(pos, from.size(), to);
    return t;
  };
  CHECK(expectThrow([&] { parseMeasurementSet(replaced("crest/measurements/v1", "crest/measurements/v2")); }));
  CHECK(expectThrow([&] { parseMeasurementSet(replaced("\"strain\"", "\"angle\"")); }));
  CHECK(expectThrow([&] { parseMeasurementSet(replaced("\"run_id\": 2", "\"run_id\": 1")); }));
  CHECK(expectThrow([&] { parseMeasurementSet(replaced("\"scenario\"", "\"scenery\"")); }));
  CHECK(expectThrow([&] { parseMeasurementSet(replaced("\"seed\": 42", "\"seed\": null")); }));
  CHECK(expectThrow([&] { parseMeasurementSet("{"); }));
  MeasurementSet bad = good;
  bad.runs[0].measurements[0].s = bad.runs[0].L * (1.0 + 1e-15);
  CHECK(expectThrow([&] { serializeMeasurementSet(bad); }));
  bad = good;
  bad.runs[0].measurements[1].sigma[0] = 0.0;
  CHECK(expectThrow([&] { serializeMeasurementSet(bad); }));
  bad = good;
  bad.runs[0].measurements[2].value[0] = std::numeric_limits<double>::quiet_NaN();
  CHECK(expectThrow([&] { serializeMeasurementSet(bad); }));
  bad = good;
  bad.runs[0].measurements[2].value.pop_back();
  CHECK(expectThrow([&] { serializeMeasurementSet(bad); }));
  bad = good;
  bad.rng_mode = "none";
  CHECK(expectThrow([&] { serializeMeasurementSet(bad); }));
}

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
