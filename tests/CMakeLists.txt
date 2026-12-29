find_package(GTest CONFIG REQUIRED)

# The simulator is an executable, so the classes under test are compiled in directly.
add_executable(unit_tests
    MapsComparisonTest.cpp
    MockLidarTest.cpp
    ../Simulator/src/MapsComparison.cpp
    ../Simulator/src/MockLidar.cpp
    ../UserCommon/src/OrientationUtils.cpp
)
target_include_directories(unit_tests PRIVATE
    .
    ../Simulator/include
    ../UserCommon/include
)
target_link_libraries(unit_tests PRIVATE common::common GTest::gmock GTest::gtest_main)
drone_warnings(unit_tests)

include(GoogleTest)
gtest_discover_tests(unit_tests)

# Plugin used by tests/scripts to check that a crashing algorithm is isolated.
add_library(Algorithm_Faulty SHARED fixtures/FaultyAlgorithm.cpp)
target_link_libraries(Algorithm_Faulty PRIVATE common::common)
set_target_properties(Algorithm_Faulty PROPERTIES PREFIX "")
drone_warnings(Algorithm_Faulty)
