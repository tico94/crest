/**
 * @file Info.cpp
 * @brief Build and machine description of `crest_info`, also
 *        recorded in every run.resolved.json.
 */
#include <cstdlib>
#include <fstream>
#include <string>

#include <sys/utsname.h>
#if defined(__APPLE__)
#include <sys/sysctl.h>
#endif

#include <Eigen/Core>
#include <gtsam/config.h>
#if defined(GTSAM_USE_TBB) && __has_include(<tbb/version.h>)
#include <tbb/version.h>
#define CREST_HAVE_TBB_VERSION 1
#endif

#include <nlohmann/json.hpp>

#include "crest/BuildInfo.h"
#include "crest/run/EstimationRun.h"

namespace crest::run {
namespace {

std::string cpuModel() {
#if defined(__APPLE__)
  char buf[256];
  size_t len = sizeof(buf);
  if (sysctlbyname("machdep.cpu.brand_string", buf, &len, nullptr, 0) == 0) return std::string(buf);
  return "";
#else
  std::ifstream in("/proc/cpuinfo");
  std::string line;
  while (std::getline(in, line)) {
    if (line.rfind("model name", 0) == 0) {
      const auto p = line.find(':');
      if (p != std::string::npos) {
        auto v = line.substr(p + 1);
        const auto b = v.find_first_not_of(" \t");
        return b == std::string::npos ? "" : v.substr(b);
      }
    }
  }
  return "";
#endif
}

std::string eigenVersion() {
#if defined(EIGEN_VERSION_STRING)
  return EIGEN_VERSION_STRING;
#else
  return std::to_string(EIGEN_WORLD_VERSION) + "." + std::to_string(EIGEN_MAJOR_VERSION) + "." +
         std::to_string(EIGEN_MINOR_VERSION);
#endif
}

}  // namespace

std::string infoJson(int indent) {
  nlohmann::ordered_json j;
  j["schema"] = "crest/info/v1";
  j["version"] = build::kVersion;
  j["git_commit_at_configure"] = build::kGitCommit;
  j["setup"] = build::kSetup;
  const bool published = std::string(build::kSetup) == "published";
  j["linear_solver"] = {
      {"proposed", published ? "MULTIFRONTAL_CHOLESKY (GTSAM default), both LM passes"
                             : "MULTIFRONTAL_QR, both LM passes"},
      {"baseline", "MULTIFRONTAL_CHOLESKY (GTSAM default)"}};
  j["gtsam_version_string"] = GTSAM_VERSION_STRING;
  nlohmann::ordered_json macros;
#define CREST_MACRO(name) macros[#name] = false;
#define CREST_MACRO_ON(name) macros[#name] = true;
#ifdef GTSAM_USE_TBB
  CREST_MACRO_ON(GTSAM_USE_TBB)
#else
  CREST_MACRO(GTSAM_USE_TBB)
#endif
#ifdef GTSAM_USE_SYSTEM_EIGEN
  CREST_MACRO_ON(GTSAM_USE_SYSTEM_EIGEN)
#else
  CREST_MACRO(GTSAM_USE_SYSTEM_EIGEN)
#endif
#ifdef GTSAM_SLOW_BUT_CORRECT_BETWEENFACTOR
  CREST_MACRO_ON(GTSAM_SLOW_BUT_CORRECT_BETWEENFACTOR)
#else
  CREST_MACRO(GTSAM_SLOW_BUT_CORRECT_BETWEENFACTOR)
#endif
#ifdef GTSAM_SLOW_BUT_CORRECT_EXPMAP
  CREST_MACRO_ON(GTSAM_SLOW_BUT_CORRECT_EXPMAP)
#else
  CREST_MACRO(GTSAM_SLOW_BUT_CORRECT_EXPMAP)
#endif
#ifdef GTSAM_POSE3_EXPMAP
  CREST_MACRO_ON(GTSAM_POSE3_EXPMAP)
#else
  CREST_MACRO(GTSAM_POSE3_EXPMAP)
#endif
#ifdef GTSAM_ROT3_EXPMAP
  CREST_MACRO_ON(GTSAM_ROT3_EXPMAP)
#else
  CREST_MACRO(GTSAM_ROT3_EXPMAP)
#endif
#ifdef GTSAM_USE_QUATERNIONS
  CREST_MACRO_ON(GTSAM_USE_QUATERNIONS)
#else
  CREST_MACRO(GTSAM_USE_QUATERNIONS)
#endif
#undef CREST_MACRO
#undef CREST_MACRO_ON
  j["gtsam_config_h"] = macros;
  j["eigen_version"] = eigenVersion();
#if defined(CREST_HAVE_TBB_VERSION) && defined(TBB_VERSION_STRING)
  j["tbb_version"] = TBB_VERSION_STRING;
#elif defined(CREST_HAVE_TBB_VERSION) && defined(TBB_VERSION_MAJOR)
  j["tbb_version"] = std::to_string(TBB_VERSION_MAJOR) + "." + std::to_string(TBB_VERSION_MINOR);
#else
  j["tbb_version"] = nullptr;
#endif
  j["compiler"] = build::kCompiler;
  j["build_type"] = build::kBuildType;
  j["cxx_flags"] = build::kCxxFlags;
#if defined(_LIBCPP_VERSION)
  j["cxx_stdlib"] = "libc++ " + std::to_string(_LIBCPP_VERSION);
#elif defined(__GLIBCXX__)
  j["cxx_stdlib"] = "libstdc++ " + std::to_string(__GLIBCXX__);
#else
  j["cxx_stdlib"] = "unknown";
#endif
  struct utsname u {};
  nlohmann::ordered_json m;
  if (uname(&u) == 0) {
    m["os"] = std::string(u.sysname) + " " + u.release;
    m["arch"] = u.machine;
  }
  m["cpu_model"] = cpuModel();
  const char* tun = std::getenv("GLIBC_TUNABLES");
  m["GLIBC_TUNABLES"] = tun ? nlohmann::ordered_json(tun) : nlohmann::ordered_json(nullptr);
  j["machine"] = m;
  return j.dump(indent);
}

}  // namespace crest::run
