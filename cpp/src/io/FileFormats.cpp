#include "crest/io/FileFormats.h"

#include <cstring>
#include <fstream>
#include <iterator>
#include <sstream>
#include <stdexcept>

namespace crest::io {
namespace {

constexpr size_t kRecordBytes = 152;
constexpr size_t kPerfDoubles = 14;
constexpr size_t kPerfEntryBytes = 4 + 4 + kPerfDoubles * 8;        // 120
constexpr size_t kPerf116EntryBytes = 4 + kPerfDoubles * 8;      // 116
constexpr size_t kPerRunBytes = 3 * 8;                              // 24

void requireLittleEndian() {
  const uint16_t probe = 1;
  unsigned char first = 0;
  std::memcpy(&first, &probe, 1);
  if (first != 1) {
    throw std::runtime_error("crest::io: big-endian hosts are not supported (all formats are little-endian)");
  }
}

/// Sequential reader over a byte buffer with exact bounds checks.
class Cursor {
 public:
  explicit Cursor(const std::string& bytes) : bytes_(bytes) { requireLittleEndian(); }

  template <typename T>
  T get(const char* what) {
    if (bytes_.size() - pos_ < sizeof(T)) {
      throw std::runtime_error(std::string("truncated file: cannot read ") + what + " at byte " +
                               std::to_string(pos_) + " of " + std::to_string(bytes_.size()));
    }
    T v;
    std::memcpy(&v, bytes_.data() + pos_, sizeof(T));
    pos_ += sizeof(T);
    return v;
  }

  template <size_t N>
  void getArray(std::array<double, N>& out, const char* what) {
    for (size_t i = 0; i < N; ++i) out[i] = get<double>(what);
  }

  int32_t getCount(const char* what) {
    const int32_t n = get<int32_t>(what);
    if (n < 0) {
      throw std::runtime_error(std::string("negative ") + what + " (" + std::to_string(n) + ") at byte " +
                               std::to_string(pos_ - 4));
    }
    return n;
  }

  Record152 getRecord() {
    Record152 r;
    r.s = get<double>("record s");
    getArray(r.p, "record p");
    getArray(r.R, "record R");
    getArray(r.strain, "record strain");
    return r;
  }

  std::vector<Record152> getRecords(int32_t n) {
    if (static_cast<size_t>(n) > (bytes_.size() - pos_) / kRecordBytes) {
      throw std::runtime_error("truncated file: " + std::to_string(n) + " records declared at byte " +
                               std::to_string(pos_) + ", " + std::to_string(bytes_.size() - pos_) +
                               " bytes left");
    }
    std::vector<Record152> out;
    out.reserve(static_cast<size_t>(n));
    for (int32_t i = 0; i < n; ++i) out.push_back(getRecord());
    return out;
  }

  size_t position() const { return pos_; }
  size_t remaining() const { return bytes_.size() - pos_; }

  void requireEnd(const char* format) const {
    if (pos_ != bytes_.size()) {
      throw std::runtime_error(std::string(format) + ": " + std::to_string(bytes_.size() - pos_) +
                               " trailing bytes after the declared content (byte " + std::to_string(pos_) +
                               " of " + std::to_string(bytes_.size()) + ")");
    }
  }

 private:
  const std::string& bytes_;
  size_t pos_{0};
};

class Sink {
 public:
  Sink() { requireLittleEndian(); }
  template <typename T>
  void put(const T& v) {
    const auto* p = reinterpret_cast<const char*>(&v);
    out_.append(p, sizeof(T));
  }
  template <size_t N>
  void putArray(const std::array<double, N>& a) {
    for (double v : a) put(v);
  }
  void putRecord(const Record152& r) {
    put(r.s);
    putArray(r.p);
    putArray(r.R);
    putArray(r.strain);
  }
  void putCount(size_t n, const char* what) {
    if (n > static_cast<size_t>(INT32_MAX)) {
      throw std::runtime_error(std::string("too many ") + what + " for an int32 count");
    }
    put(static_cast<int32_t>(n));
  }
  std::string take() { return std::move(out_); }

 private:
  std::string out_;
};

}  // namespace

const std::array<const char*, 14>& performanceFieldNames() {
  static const std::array<const char*, 14> names = {
      "avg_pos_err", "std_pos_err", "max_pos_err",   "avg_rot_err",    "std_rot_err",
      "max_rot_err", "avg_est_time", "std_est_time", "avg_qry_time",   "std_qry_time",
      "avg_total_time", "std_total_time", "avg_iters", "std_iters"};
  return names;
}

std::string readFileBytes(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in.is_open()) {
    throw std::runtime_error("cannot open " + path);
  }
  std::ostringstream ss;
  ss << in.rdbuf();
  if (in.bad()) {
    throw std::runtime_error("cannot read " + path);
  }
  return ss.str();
}

void writeFileBytes(const std::string& path, const std::string& bytes) {
  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  if (!out.is_open()) {
    throw std::runtime_error("cannot create " + path);
  }
  out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
  if (!out) {
    throw std::runtime_error("cannot write " + path);
  }
}

GtBatch parseGtBatch(const std::string& bytes) {
  Cursor c(bytes);
  GtBatch batch;
  const int32_t n_runs = c.getCount("n_runs");
  for (int32_t r = 0; r < n_runs; ++r) {
    GtRun run;
    run.run_id = c.get<int32_t>("run_id");
    run.records = c.getRecords(c.getCount("n_nodes"));
    batch.runs.push_back(std::move(run));
  }
  c.requireEnd("GT batch (format a)");
  return batch;
}

std::string serializeGtBatch(const GtBatch& batch) {
  Sink s;
  s.putCount(batch.runs.size(), "runs");
  for (const auto& run : batch.runs) {
    s.put(run.run_id);
    s.putCount(run.records.size(), "records");
    for (const auto& r : run.records) s.putRecord(r);
  }
  return s.take();
}

std::vector<Record152> parseGtSingle(const std::string& bytes) {
  Cursor c(bytes);
  auto records = c.getRecords(c.getCount("n_nodes"));
  c.requireEnd("single-run GT (format b)");
  return records;
}

std::string serializeGtSingle(const std::vector<Record152>& records) {
  Sink s;
  s.putCount(records.size(), "records");
  for (const auto& r : records) s.putRecord(r);
  return s.take();
}

ExpBatch parseExpBatch(const std::string& bytes) {
  Cursor c(bytes);
  ExpBatch batch;
  const int32_t n_runs = c.getCount("n_runs");
  for (int32_t r = 0; r < n_runs; ++r) {
    ExpRun run;
    run.run_id = c.get<int32_t>("run_id");
    run.records = c.getRecords(c.getCount("n_nodes"));
    run.has_tip_direction = c.get<int32_t>("has_tip_direction");
    if (run.has_tip_direction != 0 && run.has_tip_direction != 1) {
      throw std::runtime_error("format d: invalid tip-direction flag " + std::to_string(run.has_tip_direction) +
                               " in run " + std::to_string(run.run_id) + " (is this a position-only file?)");
    }
    c.getArray(run.tip_direction, "tip direction");
    batch.runs.push_back(std::move(run));
  }
  c.requireEnd("experimental positions with tip direction (format d)");
  return batch;
}

std::string serializeExpBatch(const ExpBatch& batch) {
  Sink s;
  s.putCount(batch.runs.size(), "runs");
  for (const auto& run : batch.runs) {
    s.put(run.run_id);
    s.putCount(run.records.size(), "records");
    for (const auto& r : run.records) s.putRecord(r);
    s.put(run.has_tip_direction);
    s.putArray(run.tip_direction);
  }
  return s.take();
}

EstimateBatch parseEstimateBatch(const std::string& bytes) {
  Cursor c(bytes);
  EstimateBatch batch;
  const int32_t n_runs = c.getCount("n_runs");
  for (int32_t r = 0; r < n_runs; ++r) {
    EstimateRun run;
    run.run_id = c.get<int32_t>("run_id");
    const int32_t n_nodes = c.getCount("n_nodes");
    const int32_t n_active = c.getCount("n_active");
    if (static_cast<size_t>(n_active) > c.remaining() / 4) {
      throw std::runtime_error("format e: truncated active-index list in run " + std::to_string(run.run_id));
    }
    for (int32_t i = 0; i < n_active; ++i) run.active_indices.push_back(c.get<int32_t>("active index"));
    run.records = c.getRecords(n_nodes);
    batch.runs.push_back(std::move(run));
  }
  c.requireEnd("estimate file (format e)");
  return batch;
}

std::string serializeEstimateBatch(const EstimateBatch& batch) {
  Sink s;
  s.putCount(batch.runs.size(), "runs");
  for (const auto& run : batch.runs) {
    s.put(run.run_id);
    s.putCount(run.records.size(), "records");
    s.putCount(run.active_indices.size(), "active indices");
    for (int32_t a : run.active_indices) s.put(a);
    for (const auto& r : run.records) s.putRecord(r);
  }
  return s.take();
}

PerformanceFile parsePerformanceFile(const std::string& bytes) {
  const size_t n = bytes.size();
  auto readEntries = [&](Cursor& c, size_t count, bool with_measurements) {
    std::vector<PerformanceEntryRaw> entries;
    for (size_t i = 0; i < count; ++i) {
      PerformanceEntryRaw e;
      e.N_nodes = c.get<int32_t>("N_nodes");
      if (with_measurements) e.N_measurements = c.get<int32_t>("N_measurements");
      c.getArray(e.values, "performance values");
      entries.push_back(e);
    }
    return entries;
  };

  PerformanceFile file;
  if (n % kPerfEntryBytes == 0) {
    Cursor c(bytes);
    file.entry_bytes = 120;
    file.entries = readEntries(c, n / kPerfEntryBytes, true);
    c.requireEnd("performance file (format f)");
    return file;
  }
  for (size_t k = 1; k * kPerfEntryBytes + 4 <= n; ++k) {
    int32_t n_runs = 0;
    std::memcpy(&n_runs, bytes.data() + k * kPerfEntryBytes, 4);
    if (n_runs >= 0 && k * kPerfEntryBytes + 4 + static_cast<size_t>(n_runs) * kPerRunBytes == n) {
      Cursor c(bytes);
      file.entry_bytes = 120;
      file.entries = readEntries(c, k, true);
      c.get<int32_t>("n_runs");
      std::vector<PerRunExperimental> per_run;
      for (int32_t r = 0; r < n_runs; ++r) {
        PerRunExperimental p;
        p.avg_pos_err_pct = c.get<double>("avg_pos_err_pct");
        p.iterations = c.get<double>("iterations");
        p.tip_rot_err_deg = c.get<double>("tip_rot_err_deg");
        per_run.push_back(p);
      }
      c.requireEnd("experimental performance file (format f)");
      file.per_run = std::move(per_run);
      return file;
    }
  }
  if (n % kPerf116EntryBytes == 0) {
    Cursor c(bytes);
    file.entry_bytes = 116;
    file.entries = readEntries(c, n / kPerf116EntryBytes, false);
    c.requireEnd("performance file (format f, 116-byte entries)");
    return file;
  }
  throw std::runtime_error("performance file (format f): size " + std::to_string(n) +
                           " matches none of the layouts (120-byte entries, 120-byte entries with a "
                           "per-run block, 116-byte entries)");
}

std::string serializePerformanceFile(const PerformanceFile& file) {
  if (file.entry_bytes != 120 && file.entry_bytes != 116) {
    throw std::runtime_error("performance file: entry_bytes must be 120 or 116");
  }
  if (file.entry_bytes == 116 && file.per_run) {
    throw std::runtime_error("performance file: a per-run block requires 120-byte entries");
  }
  Sink s;
  for (const auto& e : file.entries) {
    s.put(e.N_nodes);
    if (file.entry_bytes == 120) {
      if (!e.N_measurements) throw std::runtime_error("performance file: 120-byte entry without N_measurements");
      s.put(*e.N_measurements);
    } else if (e.N_measurements) {
      throw std::runtime_error("performance file: 116-byte entry with N_measurements");
    }
    s.putArray(e.values);
  }
  if (file.per_run) {
    s.putCount(file.per_run->size(), "per-run entries");
    for (const auto& p : *file.per_run) {
      s.put(p.avg_pos_err_pct);
      s.put(p.iterations);
      s.put(p.tip_rot_err_deg);
    }
  }
  return s.take();
}

std::string checkExperimentalPlaceholders(const std::vector<Record152>& records) {
  static const std::array<double, 9> I = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  static const std::array<double, 6> xi = {0, 0, 0, 0, 0, 1};
  for (size_t i = 0; i < records.size(); ++i) {
    if (records[i].R != I) return "record " + std::to_string(i) + ": rotation is not the identity placeholder";
    if (records[i].strain != xi) return "record " + std::to_string(i) + ": strain is not the [0,0,0,0,0,1] placeholder";
  }
  return {};
}

}  // namespace crest::io
