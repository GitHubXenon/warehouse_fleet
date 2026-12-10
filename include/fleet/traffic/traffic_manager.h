#pragma once

#include "fleet/common/types.h"
#include "fleet/core/grid_map.h"

#include <unordered_map>
#include <vector>

namespace fleet {

class TrafficManager {
public:
    std::unordered_map<RobotId, Position> resolve_moves(
        const std::vector<RobotState>& robots,
        const std::unordered_map<RobotId, Position>& proposed_moves,
        const GridMap& map);

private:
    std::size_t round_robin_cursor_{0};
};

}  // namespace fleet
