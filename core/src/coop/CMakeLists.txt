# Cooperative exploration library (ROS-free, Eigen only). Included by core/CMakeLists.txt; also builds on its own
# (no third-party submodules needed): cmake -S core/src/coop -B build_coop -DSKID_COOP_BUILD_TESTS=ON
cmake_minimum_required(VERSION 3.16)
if(NOT DEFINED PROJECT_NAME)
  project(skid_coop LANGUAGES CXX)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_POSITION_INDEPENDENT_CODE ON)
  if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
  endif()
endif()
find_package(Eigen3 REQUIRED NO_MODULE)
set(_coop_root ${CMAKE_CURRENT_LIST_DIR}/../..)
add_library(skid_coop STATIC params.cpp terrain.cpp regions.cpp cbba.cpp wire.cpp steer.cpp bidlog.cpp meet.cpp)
target_include_directories(skid_coop PUBLIC ${_coop_root}/include)
target_link_libraries(skid_coop PUBLIC Eigen3::Eigen)

option(SKID_COOP_BUILD_TESTS "Build the coop unit tests, the 3-robot harness and the stored-run replay" OFF)
if(SKID_COOP_BUILD_TESTS)
  find_package(GTest REQUIRED)
  find_package(Threads REQUIRED)
  add_executable(skid_coop_tests ${_coop_root}/test/test_coop_cbba.cpp ${_coop_root}/test/test_coop_regions.cpp
    ${_coop_root}/test/test_coop_harness.cpp ${_coop_root}/test/test_coop_steer.cpp
    ${_coop_root}/test/test_coop_bidlog.cpp ${_coop_root}/test/test_coop_meet.cpp)
  target_compile_definitions(skid_coop_tests PRIVATE SKID_COOP_CONFIG_DIR="${_coop_root}/../exploration/envs/common/ros1/skid_hardware/config"
    SKID_COOP_TEST_DATA_DIR="${_coop_root}/test/data")
  target_link_libraries(skid_coop_tests PRIVATE skid_coop GTest::GTest GTest::Main Threads::Threads)
  enable_testing()
  include(GoogleTest)
  gtest_discover_tests(skid_coop_tests DISCOVERY_TIMEOUT 60)
  add_executable(coop_replay ${_coop_root}/tools/coop/coop_replay.cpp)
  target_link_libraries(coop_replay PRIVATE skid_coop)
endif()
