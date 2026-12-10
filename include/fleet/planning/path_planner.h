#pragma once

#include "fleet/common/types.h"
#include "fleet/core/grid_map.h"

#include <unordered_set>
#include <vector>

namespace fleet {

struct PathResult {
    std::vector<Position> path;
    double total_cost{0.0};
    bool reachable{false};
};

class IPathPlanner {
public:
    virtual ~IPathPlanner() = default;
    virtual PathResult find_path(
        const GridMap& map,
        const Position& start,
        const Position& goal,
        const std::unordered_set<Position, PositionHash>& occupied_cells = {}) const = 0;
};

}  // namespace fleet
