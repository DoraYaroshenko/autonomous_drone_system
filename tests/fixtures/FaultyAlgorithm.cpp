// Test plugin: always advances, ignoring the map and the LiDAR, until it hits
// something. The script tests use it to check that one crashing algorithm does
// not affect the others.
#include <Common/IMappingAlgorithm.h>
#include <Common/MappingAlgorithmRegistration.h>

namespace algorithm_faulty {

class FaultyAlgorithm final : public common::IMappingAlgorithm {
public:
    using IMappingAlgorithm::IMappingAlgorithm;

    [[nodiscard]] common::types::MappingStepCommand nextStep(
        const common::types::DroneState& /*state*/,
        const common::types::LidarScanResult* /*latest_scan*/) override {
        common::types::MappingStepCommand command;
        command.movement = common::types::MovementCommand{
            common::types::MovementCommandType::Advance,
            common::types::RotationDirection::Right,
            common::HorizontalAngle(0 * common::deg),
            drone_config_.max_advance
        };
        return command;
    }
};

REGISTER_MAPPING_ALGORITHM(FaultyAlgorithm);

} // namespace algorithm_faulty
