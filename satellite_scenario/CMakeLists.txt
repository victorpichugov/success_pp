cmake_minimum_required(VERSION 3.22)
project(satellite_scenario CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_compile_options(-Wall -Wextra -Wpedantic)
if (CMAKE_BUILD_TYPE STREQUAL "Debug")
  add_compile_options(-Werror)
endif ()

find_package(GTest QUIET)
if (NOT GTest_FOUND)
  include(FetchContent)
  set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
  FetchContent_Declare(googletest
      GIT_REPOSITORY https://github.com/google/googletest.git
      GIT_TAG v1.14.0)
  FetchContent_MakeAvailable(googletest)
endif ()
set(SCENARIO_GTEST_TARGET GTest::gtest_main)

add_library(scenario_lib
    src/scenario/core/time.cpp
    src/scenario/core/format.cpp
    src/scenario/core/validation.cpp
    src/scenario/core/color.cpp
    src/scenario/core/tables.cpp
    src/scenario/core/geodesy.cpp
    src/scenario/core/transform.cpp
    src/scenario/propagators/kepler.cpp
    src/scenario/propagators/sgp4.cpp
    src/scenario/propagators/sdp4.cpp
    src/scenario/propagators/makima.cpp
    src/scenario/propagators/ephemeris.cpp
    src/scenario/propagators/trajectory.cpp
    src/scenario/propagators/gps.cpp
    src/scenario/objects/options.cpp
    src/scenario/objects/visual_model.cpp
    src/scenario/objects/satellite.cpp
    src/scenario/objects/ground_station.cpp
    src/scenario/objects/platform.cpp
    src/scenario/objects/gimbal.cpp
    src/scenario/objects/assets.cpp
    src/scenario/simulator.cpp
    src/scenario/simulator_histories.cpp
    src/scenario/satellite_scenario.cpp
    src/scenario/scenario_factories.cpp
    src/scenario/scenario_time.cpp)
target_include_directories(scenario_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)

enable_testing()

add_executable(scenario_tests
    tests/core_test.cpp
    tests/propagators_test.cpp
    tests/objects_test.cpp
    tests/scenario_construction_test.cpp
    tests/scenario_properties_test.cpp
    tests/scenario_advance_test.cpp
    tests/scenario_satellite_test.cpp
    tests/scenario_ground_station_test.cpp
    tests/scenario_gimbal_platform_test.cpp
    tests/scenario_states_test.cpp)
target_link_libraries(scenario_tests PRIVATE scenario_lib ${SCENARIO_GTEST_TARGET})

include(GoogleTest)
gtest_discover_tests(scenario_tests)
