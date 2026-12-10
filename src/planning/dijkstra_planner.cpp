#include "fleet/planning/dijkstra_planner.h"

namespace fleet {

double DijkstraPlanner::heuristic(const Position&, const Position&) const noexcept {
    return 0.0;
}

}  // namespace fleet
