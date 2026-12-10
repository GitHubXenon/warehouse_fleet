#pragma once

#include "fleet/planning/path_planner.h"

namespace fleet {

class BestFirstPlanner : public IPathPlanner {
public:
    PathResult find_path(
        const GridMap& map,
        const Position& start,
        const Position& goal,
        const std::unordered_set<Position, PositionHash>& occupied_cells = {}) const final;

protected:
    virtual double heuristic(const Position& position, const Position& goal) const noexcept = 0;
};

}  // namespace fleet
