#pragma once

#include <gmock/gmock.h>

#include <Common/IGPS.h>
#include <Common/IMap3D.h>
#include <Common/Types.h>

namespace simulator::tests {

class MockGPS : public common::IGPS {
public:
    MOCK_METHOD(common::Position3D, position, (), (const, override));
    MOCK_METHOD(common::Orientation, heading, (), (const, override));
};

class MockMap3D : public common::IMap3D {
public:
    MOCK_METHOD(common::types::VoxelOccupancy, atVoxel, (const common::Position3D& pos), (const, override));
    MOCK_METHOD(common::types::MapConfig, getMapConfig, (), (const, override));
    MOCK_METHOD(bool, isInBounds, (const common::Position3D& pos), (const, override));
};

} // namespace simulator::tests
