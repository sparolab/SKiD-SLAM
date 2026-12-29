# ROS-independent SKiD-SLAM core: inter-robot loop detection, registration, PCM, and frame-graph optimization.
# Included by ros1/ and ros2/ via add_subdirectory(); builds the shared third-party libraries as well.
cmake_minimum_required(VERSION 3.16)
project(skid_core LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
# Build the third-party libraries statically so the node executables are self-contained
# (nothing extra to install next to them in catkin/colcon install spaces).
set(BUILD_SHARED_LIBS OFF)

set(SKID_THIRDPARTY ${CMAKE_CURRENT_LIST_DIR}/../thirdparty)
foreach(_dep SOLiD KISS-Matcher small_gicp)
  if(NOT EXISTS ${SKID_THIRDPARTY}/${_dep}/README.md)
    message(FATAL_ERROR "thirdparty/${_dep} is empty. Run: git submodule update --init")
  endif()
endforeach()

# SOLiD: place recognition descriptor (sparolab/SOLiD, branch `test`)
set(BUILD_SOLID_VERIFY OFF CACHE BOOL "" FORCE)
# Intra-robot loop closing (src/intra + SOLiD's solid::backend LoopCloser: GICP + iSAM2; skid_intra_node, intra_replay).
# OFF (default) = the build before. With SKID_WITH_INLIER the descriptor "inlier" is available (else solid only).
option(SKID_BUILD_INTRA "Build the intra-robot loop closing library (needs solid::backend: PCL, GTSAM, yaml-cpp)" OFF)
if(SKID_BUILD_INTRA)
  set(SOLID_BUILD_BACKEND ON CACHE BOOL "" FORCE)
endif()
add_subdirectory(${SKID_THIRDPARTY}/SOLiD/cpp ${CMAKE_CURRENT_BINARY_DIR}/solid EXCLUDE_FROM_ALL)

# KISS-Matcher: global registration (MIT-SPARK/KISS-Matcher)
# Use the system TBB (libtbb-dev): the oneTBB it would otherwise download clashes with GCC 9's <execution>.
set(USE_SYSTEM_TBB ON CACHE BOOL "" FORCE)
add_subdirectory(${SKID_THIRDPARTY}/KISS-Matcher/cpp/kiss_matcher ${CMAKE_CURRENT_BINARY_DIR}/kiss_matcher EXCLUDE_FROM_ALL)
# Build kiss_matcher_core with the Eigen definitions PCL gives its users (PCL_DEFINITIONS, e.g.
# EIGEN_HAS_CXX17_OVERALIGN=0) so that Eigen's aligned new/delete agree between it and skid_core, which inlines
# ~KISSMatcher. (A precaution: the map-fusion crashes were caused by a stale PCM graph file, see map_fusion.cpp.)
find_package(PCL REQUIRED QUIET)
string(REGEX MATCHALL "EIGEN_[A-Z0-9_]+=[0-9]+" _eigen_defs "${PCL_DEFINITIONS}")
foreach(_d ${_eigen_defs})
  target_compile_definitions(kiss_matcher_core PUBLIC ${_d})
  message(STATUS "kiss_matcher_core: ${_d} (as PCL users)")
endforeach()

# small_gicp: local registration (koide3/small_gicp)
set(BUILD_HELPER ON CACHE BOOL "" FORCE)
foreach(_opt BUILD_TESTS BUILD_EXAMPLES BUILD_BENCHMARKS BUILD_PYTHON_BINDINGS)
  set(${_opt} OFF CACHE BOOL "" FORCE)
endforeach()
add_subdirectory(${SKID_THIRDPARTY}/small_gicp ${CMAKE_CURRENT_BINARY_DIR}/small_gicp EXCLUDE_FROM_ALL)

# Maximum clique solver used by PCM
add_library(fast_max_clique_finder STATIC
  ${SKID_THIRDPARTY}/fast_max-clique_finder/src/findClique.cpp
  ${SKID_THIRDPARTY}/fast_max-clique_finder/src/findCliqueHeu.cpp
  ${SKID_THIRDPARTY}/fast_max-clique_finder/src/utils.cpp
  ${SKID_THIRDPARTY}/fast_max-clique_finder/src/graphIO.cpp
)
target_include_directories(fast_max_clique_finder PUBLIC ${SKID_THIRDPARTY})
target_compile_options(fast_max_clique_finder PRIVATE -w)

find_package(PCL REQUIRED COMPONENTS common filters kdtree)
find_package(GTSAM REQUIRED)

add_library(skid_core STATIC src/map_fusion.cpp src/retrieval.cpp src/registration.cpp
  src/link/link_model.cpp src/replay/kfdump.cpp)
target_include_directories(skid_core PUBLIC ${CMAKE_CURRENT_LIST_DIR}/include ${PCL_INCLUDE_DIRS})
target_link_libraries(skid_core
  PUBLIC solid::core ${PCL_LIBRARIES} gtsam
  PRIVATE kiss_matcher::kiss_matcher_core small_gicp fast_max_clique_finder)

# Cooperative exploration after the merge (regions, bids, CBBA; Eigen only). Tests: -DSKID_COOP_BUILD_TESTS=ON
add_subdirectory(src/coop)

# InLiER descriptor (descriptor: inlier). OFF (default) = the build before: SOLiD only.
option(SKID_WITH_INLIER "Build the InLiER descriptor and token database (thirdparty/InLiER)" OFF)
if(SKID_WITH_INLIER)
  if(NOT EXISTS ${SKID_THIRDPARTY}/InLiER/README.md)
    message(FATAL_ERROR "thirdparty/InLiER is empty. Run: git submodule update --init thirdparty/InLiER")
  endif()
  # inlier_core only (no Python bindings); fetches nanoflann when the system has none
  add_subdirectory(${SKID_THIRDPARTY}/InLiER/cpp/inlier_core ${CMAKE_CURRENT_BINARY_DIR}/inlier EXCLUDE_FROM_ALL)
  set_target_properties(inlier_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
  target_compile_definitions(skid_core PUBLIC SKID_WITH_INLIER)
  target_link_libraries(skid_core PRIVATE inlier_core)
endif()

if(SKID_BUILD_INTRA)
  add_library(skid_intra STATIC src/intra/intra_detector.cpp src/intra/loop_check.cpp
    src/intra/kiss_process.cpp src/intra/level_pose_graph.cpp)
  target_link_libraries(skid_intra PUBLIC skid_core solid::backend)
  add_executable(intra_replay tools/intra/intra_replay.cpp)
  target_link_libraries(intra_replay PRIVATE skid_intra)
endif()

# Replay tool (M2, tools/replay/skid_replay.cpp): distributed Commerge++ merge replayed from an exploration run's keyframe
# dumps through the link model. OFF (default) = the build before. Needs SKID_WITH_INLIER, jsoncpp and zlib; at run
# time the Commerge++ environment of commergepp/setup_env.sh.
option(SKID_BUILD_REPLAY "Build the skid_replay tool" OFF)
# Per-robot distributed merge library (src/merge: Commerge++ worker process + SKiD back end glue), shared by the replay
# and the ROS nodes. OFF (default) = the build before (no skid_merge library); ON with SKID_BUILD_REPLAY. Needs jsoncpp.
option(SKID_BUILD_MERGE "Build the skid_merge library" OFF)
if(SKID_BUILD_MERGE OR SKID_BUILD_REPLAY)
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(JSONCPP REQUIRED jsoncpp)
  add_library(skid_merge STATIC src/merge/commergepp_worker.cpp src/merge/robot_merge.cpp src/merge/wire.cpp)
  target_include_directories(skid_merge PUBLIC ${JSONCPP_INCLUDE_DIRS})
  target_link_libraries(skid_merge PUBLIC skid_core ${JSONCPP_LIBRARIES})
  # SKID_MATCHER=solid: the registration the Commerge++ worker runs as a process of its own (commergepp_solid.py)
  add_executable(skid_kiss_register src/merge/kiss_register_main.cpp)
  target_link_libraries(skid_kiss_register PRIVATE skid_core small_gicp)
endif()
if(SKID_BUILD_REPLAY)
  if(NOT SKID_WITH_INLIER)
    message(FATAL_ERROR "SKID_BUILD_REPLAY needs SKID_WITH_INLIER=ON")
  endif()
  find_package(ZLIB REQUIRED)
  add_executable(skid_replay tools/replay/skid_replay.cpp)
  target_link_libraries(skid_replay PRIVATE skid_merge inlier_core ZLIB::ZLIB)
endif()

# Unit tests (gtest), OFF by default: cmake -S core -B build -DSKID_CORE_BUILD_TESTS=ON; run: ctest -j1 (one process per test)
option(SKID_CORE_BUILD_TESTS "Build the skid_core unit tests" OFF)
if(SKID_CORE_BUILD_TESTS)
  find_package(GTest REQUIRED)
  add_executable(skid_core_tests test/single_thread.cpp test/test_default_path.cpp test/test_symmetric.cpp test/test_interfaces.cpp
    test/test_link.cpp test/test_robot_graph_noise.cpp test/test_pcm_direction.cpp test/test_stamp_pairer.cpp)
  target_compile_definitions(skid_core_tests PRIVATE SKID_TEST_DATA_DIR="${CMAKE_CURRENT_LIST_DIR}/test/data")
  target_link_libraries(skid_core_tests PRIVATE skid_core GTest::GTest GTest::Main tbb pthread)
  if(TARGET skid_intra)  # intra-robot loop closing (synthetic drift + loop)
    target_sources(skid_core_tests PRIVATE test/test_intra.cpp)
    target_link_libraries(skid_core_tests PRIVATE skid_intra)
    if(TARGET skid_kiss_register)
      target_compile_definitions(skid_core_tests PRIVATE SKID_TEST_KISS_REGISTER="$<TARGET_FILE:skid_kiss_register>")
      add_dependencies(skid_core_tests skid_kiss_register)
    endif()
  endif()
  if(TARGET skid_merge)  # the merge library's own tests (wire encoding)
    target_sources(skid_core_tests PRIVATE test/test_merge_wire.cpp test/test_merge_meeting.cpp test/test_merge_cross.cpp
      test/test_merge_groups.cpp test/test_merge_connected.cpp test/test_close_pair.cpp)
    # the hold and the meeting coordinator are headers of the ROS packages (ROS-free, Eigen only)
    target_include_directories(skid_core_tests PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/../exploration/common/skid_coop/include
      ${CMAKE_CURRENT_SOURCE_DIR}/../exploration/common/skid_rendezvous/include)
    target_compile_definitions(skid_core_tests PRIVATE
      SKID_TEST_MERGE_WORKER="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/noop_merge_worker.py"
      SKID_TEST_SCRIPTED_WORKER="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/scripted_merge_worker.py")
    target_link_libraries(skid_core_tests PRIVATE skid_merge)
  endif()
  # One process per test (ctest -j1): KISS-Matcher v1.0.2 leaks memory on every registration (~23 MB per call on a
  # 53k-point scan pair; ~7.6 GB over one synthetic pair run, on SKiD-SLAM main too), so tests in one process add up.
  enable_testing()
  # Every test (and the discovery) runs under prlimit --as=SKID_TEST_MEMORY_LIMIT bytes (default 16 GiB; "" = none).
  set(SKID_TEST_MEMORY_LIMIT "17179869184" CACHE STRING "Address-space cap per test process in bytes (empty: none)")
  find_program(PRLIMIT prlimit)
  if(PRLIMIT AND NOT SKID_TEST_MEMORY_LIMIT STREQUAL "")
    set_property(TARGET skid_core_tests PROPERTY CROSSCOMPILING_EMULATOR "${PRLIMIT};--as=${SKID_TEST_MEMORY_LIMIT}")
  endif()
  include(GoogleTest)
  gtest_discover_tests(skid_core_tests DISCOVERY_TIMEOUT 60)
endif()
