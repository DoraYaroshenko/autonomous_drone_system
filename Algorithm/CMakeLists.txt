add_library(Algorithm_team SHARED 
    src/OptimizedAlgorithmImpl.cpp
    ../UserCommon/src/CollisionUtils.cpp
    ../UserCommon/src/ScanResultToVoxels.cpp
    ../UserCommon/src/Logger.cpp
    ../UserCommon/src/TimeUtils.cpp
    ../UserCommon/src/OrientationUtils.cpp
)
target_include_directories(Algorithm_team PRIVATE include ../UserCommon/include)
target_link_libraries(Algorithm_team common::common)
set_target_properties(Algorithm_team PROPERTIES PREFIX "")

drone_warnings(Algorithm_team)
