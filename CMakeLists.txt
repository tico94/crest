# crest: continuum-robot state estimation.
# Presets schema 6 requires CMake 3.25.
cmake_minimum_required(VERSION 3.25)
project(crest VERSION 0.1.0 LANGUAGES CXX)

if(POLICY CMP0144)
  cmake_policy(SET CMP0144 NEW)  # <PACKAGE>_ROOT
endif()

# Language settings of the published results: C++17 with the compiler's default extensions
# (gnu++17), position-independent code, bin/ and lib/ output folders.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)

option(CREST_PUBLISHED_SETUP "Build the published setup (GTSAM 4.3a0, Cholesky in both estimators); not the supported user configuration" OFF)
option(CREST_BUILD_TESTS "Build the C++ tests" ON)

include(GNUInstallDirs)

# ------------------------------------------------------------------------------------------------
# Dependencies
# ------------------------------------------------------------------------------------------------
find_package(GTSAM REQUIRED CONFIG)

# GTSAM version check: the CMake package version is 4.3.0 for both 4.3a0 and 4.3.0,
# so the version string is read from gtsam/config.h.
get_target_property(_gtsam_inc gtsam INTERFACE_INCLUDE_DIRECTORIES)
set(_gtsam_config_h "")
foreach(_d IN LISTS GTSAM_INCLUDE_DIR _gtsam_inc)
  if(NOT _gtsam_config_h AND EXISTS "${_d}/gtsam/config.h")
    set(_gtsam_config_h "${_d}/gtsam/config.h")
  endif()
endforeach()
if(NOT _gtsam_config_h)
  message(FATAL_ERROR "crest: gtsam/config.h not found in the include directories of the gtsam target")
endif()
file(STRINGS "${_gtsam_config_h}" _gtsam_vs REGEX "^#define GTSAM_VERSION_STRING ")
string(REGEX REPLACE ".*\"([^\"]*)\".*" "\\1" CREST_GTSAM_VERSION_STRING "${_gtsam_vs}")
message(STATUS "crest: GTSAM ${CREST_GTSAM_VERSION_STRING} (${_gtsam_config_h})")
if(CREST_PUBLISHED_SETUP)
  if(NOT CREST_GTSAM_VERSION_STRING STREQUAL "4.3a0")
    message(FATAL_ERROR "crest: CREST_PUBLISHED_SETUP=ON requires GTSAM 4.3a0 (commit d48b1fc); "
                        "found ${CREST_GTSAM_VERSION_STRING}. Build it with scripts/build_gtsam_published.sh "
                        "and set GTSAM_DIR, or configure without the option.")
  endif()
  message(STATUS "crest: PUBLISHED SETUP. This build reproduces the configuration of the reference "
                 "publication (GTSAM 4.3a0, Cholesky in both estimators). It is not the supported user configuration.")
  if(NOT (APPLE AND CMAKE_SYSTEM_PROCESSOR MATCHES "arm64|aarch64"))
    message(WARNING "crest: the published setup is verified on macOS arm64 only; bit-identical "
                    "reproduction of the published numbers is not expected on this platform (docs/reproducing.md).")
  endif()
else()
  if(NOT CREST_GTSAM_VERSION_STRING STREQUAL "4.3.0")
    message(FATAL_ERROR "crest: the default setup requires GTSAM 4.3.0 (conda-forge); found "
                        "${CREST_GTSAM_VERSION_STRING}. For GTSAM 4.3a0, configure with -DCREST_PUBLISHED_SETUP=ON.")
  endif()
endif()

# Eigen. Default setup: Eigen comes only from the gtsam target (conda-forge GTSAM is built against
# the environment's Eigen). Published setup: the build of the published results put the
# environment's Eigen in front of GTSAM's bundled copy; reproduce that include order exactly.
set(_crest_eigen "")
set(_crest_eigen_dir "")
if(CREST_PUBLISHED_SETUP)
  find_package(Eigen3 REQUIRED)
  set(_crest_eigen Eigen3::Eigen)
  set(_crest_eigen_dir ${EIGEN3_INCLUDE_DIR})  # listed right after GTSAM_INCLUDE_DIR
endif()

# ------------------------------------------------------------------------------------------------
# Libraries
# ------------------------------------------------------------------------------------------------
set(CREST_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/cpp/include)

# Build description for the applications (setup, GTSAM version, compiler).
if(CREST_PUBLISHED_SETUP)
  set(CREST_SETUP_NAME published)
else()
  set(CREST_SETUP_NAME default)
endif()
string(TOUPPER "${CMAKE_BUILD_TYPE}" _crest_bt)
string(STRIP "${CMAKE_CXX_FLAGS} ${CMAKE_CXX_FLAGS_${_crest_bt}}" CREST_CXX_FLAGS_EFFECTIVE)
find_package(Git QUIET)
set(CREST_GIT_COMMIT "unknown")
if(GIT_FOUND)
  execute_process(COMMAND ${GIT_EXECUTABLE} -C ${CMAKE_CURRENT_SOURCE_DIR} rev-parse HEAD
                  OUTPUT_VARIABLE _crest_git OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET RESULT_VARIABLE _crest_git_rc)
  if(_crest_git_rc EQUAL 0)
    set(CREST_GIT_COMMIT "${_crest_git}")
  endif()
endif()
set(CREST_GENERATED_INCLUDE_DIR ${CMAKE_CURRENT_BINARY_DIR}/generated)
configure_file(cmake/BuildInfo.h.in ${CREST_GENERATED_INCLUDE_DIR}/crest/BuildInfo.h @ONLY)

# Estimation core: the model, the factors, and both estimators.
add_library(crest_core STATIC
  cpp/src/core/MathUtils.cpp
  cpp/src/core/SoftRobotModel.cpp
  cpp/src/core/factors/MagnusFactor.cpp
  cpp/src/core/factors/LilgePriorFactor.cpp
  cpp/src/estimators/MagnusBatchEstimator.cpp
  cpp/src/estimators/LilgeBatchEstimator.cpp)
target_include_directories(crest_core PUBLIC
  $<BUILD_INTERFACE:${CREST_INCLUDE_DIR}>
  $<BUILD_INTERFACE:${GTSAM_INCLUDE_DIR}>
  $<BUILD_INTERFACE:${_crest_eigen_dir}>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
target_link_libraries(crest_core PUBLIC gtsam ${_crest_eigen})
if(CREST_PUBLISHED_SETUP)
  # Selects GTSAM's default Cholesky solver in runMagnusEstimator.
  target_compile_definitions(crest_core PRIVATE CREST_PUBLISHED_SETUP)
endif()

# Batch I/O, measurement synthesis, statistics, the estimation runner.
# FileFormats and MeasurementSetIO use the vendored nlohmann_json privately; no public
# header includes it.
set(CREST_THIRD_PARTY_DIR ${CMAKE_CURRENT_SOURCE_DIR}/cpp/third_party)
add_library(crest_io STATIC
  cpp/src/io/BatchIO.cpp
  cpp/src/io/FileFormats.cpp
  cpp/src/io/MeasurementSetIO.cpp
  cpp/src/synth/BatchUtils.cpp
  cpp/src/synth/PortableRng.cpp
  cpp/src/synth/Synthesis.cpp
  cpp/src/synth/Association.cpp
  cpp/src/run/EstimationRun.cpp
  cpp/src/run/Info.cpp
  cpp/src/run/Sha256.cpp)
target_link_libraries(crest_io PUBLIC crest_core)
target_include_directories(crest_io PRIVATE ${CREST_THIRD_PARTY_DIR} ${CREST_GENERATED_INCLUDE_DIR})

add_library(crest INTERFACE)
target_link_libraries(crest INTERFACE crest_core crest_io)
add_library(crest::crest ALIAS crest)

# Run-time search paths: binaries find GTSAM and its dependencies without DYLD_/LD_LIBRARY_PATH.
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH ON)
get_target_property(_gtsam_loc gtsam LOCATION)
if(_gtsam_loc)
  get_filename_component(_gtsam_libdir "${_gtsam_loc}" DIRECTORY)
  list(APPEND CMAKE_BUILD_RPATH "${_gtsam_libdir}")
endif()

# ------------------------------------------------------------------------------------------------
# Applications
# ------------------------------------------------------------------------------------------------
foreach(_app crest_dump crest_synthesize crest_validate crest_estimate crest_info)
  add_executable(${_app} cpp/apps/${_app}.cpp)
  target_include_directories(${_app} PRIVATE ${CREST_THIRD_PARTY_DIR} ${CREST_GENERATED_INCLUDE_DIR})
  target_link_libraries(${_app} PRIVATE crest)
  install(TARGETS ${_app} RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endforeach()

# ------------------------------------------------------------------------------------------------
# Tests
# ------------------------------------------------------------------------------------------------
if(CREST_BUILD_TESTS)
  enable_testing()
  # CppUnitLite from the GTSAM 4.3.0 tag, linked only by tests.
  file(GLOB _cul_src cpp/third_party/CppUnitLite/*.cpp)
  add_library(crest_cppunitlite STATIC ${_cul_src})
  target_include_directories(crest_cppunitlite PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/cpp/third_party)

  # Unit tests of the model and the factors.
  foreach(_t test_model_FEM test_factor_Magnus test_factor_MagnusStrain test_factor_Lilge test_factor_PoseTranslation)
    add_executable(${_t} cpp/tests/${_t}.cpp)
    target_link_libraries(${_t} PRIVATE crest crest_cppunitlite)
    add_test(NAME unit.${_t} COMMAND ${_t})
  endforeach()

  # Tests of the estimation core.
  add_executable(test_core cpp/tests/test_core.cpp)
  target_link_libraries(test_core PRIVATE crest crest_cppunitlite)
  add_test(NAME core.test_core COMMAND test_core)

  # Data layer: exact readers and writers, BatchIO, measurement sets.
  set(_crest_test_tmp ${CMAKE_CURRENT_BINARY_DIR}/test_tmp)
  file(MAKE_DIRECTORY ${_crest_test_tmp})
  add_executable(test_io cpp/tests/test_io.cpp)
  target_link_libraries(test_io PRIVATE crest crest_cppunitlite)
  target_compile_definitions(test_io PRIVATE CREST_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
                                             CREST_TEST_TMP_DIR="${_crest_test_tmp}")
  add_test(NAME io.test_io COMMAND test_io)

  # Measurement synthesis and association.
  add_executable(test_synth cpp/tests/test_synth.cpp)
  target_link_libraries(test_synth PRIVATE crest crest_cppunitlite)
  target_include_directories(test_synth PRIVATE ${CREST_GENERATED_INCLUDE_DIR} ${CREST_THIRD_PARTY_DIR})
  target_compile_definitions(test_synth PRIVATE CREST_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
                                                CREST_TEST_TMP_DIR="${_crest_test_tmp}")
  add_test(NAME synth.test_synth COMMAND test_synth)

  # Estimation runner.
  add_executable(test_estimate cpp/tests/test_estimate.cpp)
  target_link_libraries(test_estimate PRIVATE crest crest_cppunitlite)
  target_include_directories(test_estimate PRIVATE ${CREST_THIRD_PARTY_DIR})
  target_compile_definitions(test_estimate PRIVATE CREST_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
                                                   CREST_TEST_TMP_DIR="${_crest_test_tmp}")
  add_test(NAME run.test_estimate COMMAND test_estimate)
endif()

# ------------------------------------------------------------------------------------------------
# Install and package export (find_package(crest CONFIG))
# ------------------------------------------------------------------------------------------------
install(TARGETS crest_core crest_io crest EXPORT crestTargets
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(DIRECTORY cpp/include/crest DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT crestTargets NAMESPACE crest:: DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/crest)
include(CMakePackageConfigHelpers)
file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/crestConfig.cmake.in
     "@PACKAGE_INIT@\ninclude(CMakeFindDependencyMacro)\nfind_dependency(GTSAM CONFIG)\n"
     "include(\"\${CMAKE_CURRENT_LIST_DIR}/crestTargets.cmake\")\n")
configure_package_config_file(${CMAKE_CURRENT_BINARY_DIR}/crestConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/crestConfig.cmake INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/crest)
write_basic_package_version_file(${CMAKE_CURRENT_BINARY_DIR}/crestConfigVersion.cmake
  COMPATIBILITY SameMinorVersion)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/crestConfig.cmake ${CMAKE_CURRENT_BINARY_DIR}/crestConfigVersion.cmake
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/crest)
