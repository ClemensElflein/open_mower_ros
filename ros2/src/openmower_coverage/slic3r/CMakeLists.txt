cmake_minimum_required(VERSION 3.22)
project(openmower_slic3r LANGUAGES CXX)

include(FetchContent)
## Required Slic3r revision for both fetched and local sources.
set(OPENMOWER_SLIC3R_COMMIT 026c1380e0ad12176dd2fc8cdf8f6f181deeb071)
set(OPENMOWER_SLIC3R_SOURCE_DIR "" CACHE PATH "Local checkout of the pinned Slic3r source")
if(OPENMOWER_SLIC3R_SOURCE_DIR)
  set(slic3r_SOURCE_DIR "${OPENMOWER_SLIC3R_SOURCE_DIR}")
  find_package(Git REQUIRED)
  execute_process(COMMAND "${GIT_EXECUTABLE}" -C "${slic3r_SOURCE_DIR}" rev-parse HEAD
    RESULT_VARIABLE slic3r_git_result OUTPUT_VARIABLE slic3r_commit OUTPUT_STRIP_TRAILING_WHITESPACE)
  if(NOT slic3r_git_result EQUAL 0 OR NOT slic3r_commit STREQUAL OPENMOWER_SLIC3R_COMMIT)
    message(FATAL_ERROR "OPENMOWER_SLIC3R_SOURCE_DIR must be a checkout of ${OPENMOWER_SLIC3R_COMMIT}")
  endif()
else()
  FetchContent_Declare(slic3r
    GIT_REPOSITORY https://github.com/ClemensElflein/Slic3r.git
    GIT_TAG "${OPENMOWER_SLIC3R_COMMIT}"
    SOURCE_SUBDIR openmower-no-upstream-build)
  FetchContent_MakeAvailable(slic3r)
endif()

# Build the fill and polygon sources without the legacy printer CLI, GUI, or Perl toolchain.
if(NOT CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  set(OPENMOWER_SLIC3R_LICENSE "${slic3r_SOURCE_DIR}/LICENSE" PARENT_SCOPE)
endif()
## Root of the C++ geometry code and bundled clipping library.
set(slic3r_xs "${slic3r_SOURCE_DIR}/xs/src")
## Library source directory used to resolve the fill implementation.
set(slic3r_source "${slic3r_xs}/libslic3r")
## Subset of Slic3r needed to build the standalone coverage worker.
set(slic3r_files
  BoundingBox.cpp ClipperUtils.cpp ExPolygon.cpp ExPolygonCollection.cpp Flow.cpp
  Geometry.cpp Line.cpp Log.cpp MultiPoint.cpp Point.cpp Polygon.cpp Polyline.cpp
  PolylineCollection.cpp Surface.cpp utils.cpp Fill/Fill.cpp Fill/FillConcentric.cpp Fill/FillRectilinear.cpp)
list(TRANSFORM slic3r_files PREPEND "${slic3r_source}/")
add_executable(slic3r_paths paths.cpp ${slic3r_files} "${slic3r_xs}/clipper.cpp")
find_package(Boost CONFIG REQUIRED)
target_include_directories(slic3r_paths SYSTEM PRIVATE
  "${slic3r_xs}" "${slic3r_source}" "${slic3r_xs}/admesh" ${Boost_INCLUDE_DIRS})
target_compile_features(slic3r_paths PRIVATE cxx_std_17)
target_compile_definitions(slic3r_paths PRIVATE NO_PERL)
# The pinned library groups unrelated 3D-printer functionality in the same source files.
# Retain only the sections reached by the mower's fill and outline algorithms.
target_compile_options(slic3r_paths PRIVATE -ffunction-sections -fdata-sections)
target_link_options(slic3r_paths PRIVATE -Wl,--gc-sections)
