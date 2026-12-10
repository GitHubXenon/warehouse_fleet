#pragma once

#include "fleet/common/types.h"
#include "fleet/planning/astar_planner.h"

#include <optional>

namespace fleet {

struct RobotIntent {
    RobotId robot_id{0};
    std::optional<Position> next_position;
};

class BehaviorController {
public:
    RobotIntent decide(const RobotState& robot, const PathResult& path) const;
};

}  // namespace fleet
