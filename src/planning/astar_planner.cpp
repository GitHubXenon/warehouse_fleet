#include "fleet/planning/astar_planner.h"

namespace fleet {

double AStarPlanner::heuristic(const Position& position, const Position& goal) const noexcept {
    return static_cast<double>(manhattan_distance(position, goal));
}

}  // namespace fleet
