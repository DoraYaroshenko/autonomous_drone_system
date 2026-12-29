#pragma once

#include <Common/Types.h>

namespace simulator::tests {

inline common::types::MapConfig makeTestMapConfig() {
    using namespace common;
    types::MapConfig config;
    config.resolution = 10.0 * cm;
    config.offset = Position3D{-50.0 * x_extent[cm], -50.0 * y_extent[cm], -50.0 * z_extent[cm]};
    config.boundaries.min_x = -50.0 * x_extent[cm];
    config.boundaries.max_x = 50.0 * x_extent[cm];
    config.boundaries.min_y = -50.0 * y_extent[cm];
    config.boundaries.max_y = 50.0 * y_extent[cm];
    config.boundaries.min_height = -50.0 * z_extent[cm];
    config.boundaries.max_height = 50.0 * z_extent[cm];
    return config;
}

inline common::types::LidarConfigData makeTestLidarConfig() {
    using namespace common;
    types::LidarConfigData config;
    config.z_min = 20.0 * cm;
    config.z_max = 120.0 * cm;
    config.d = 2.5 * cm;
    config.fov_circles = 5;
    return config;
}

} // namespace simulator::tests
