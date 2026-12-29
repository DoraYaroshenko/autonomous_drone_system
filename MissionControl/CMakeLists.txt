add_library(MissionControl_team SHARED 
    src/MissionControlImpl.cpp
    src/DroneControlImpl.cpp
    ../UserCommon/src/CollisionUtils.cpp
    ../UserCommon/src/ScanResultToVoxels.cpp
    ../UserCommon/src/Logger.cpp
    ../UserCommon/src/TimeUtils.cpp
    ../UserCommon/src/OrientationUtils.cpp
)
target_include_directories(MissionControl_team PRIVATE include common_mission_control/include ../UserCommon/include)
target_link_libraries(MissionControl_team common::common)
set_target_properties(MissionControl_team PROPERTIES PREFIX "")
drone_warnings(MissionControl_team)
