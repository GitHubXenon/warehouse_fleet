#include "fleet/planning/path_planner_factory.h"

#include "fleet/planning/astar_planner.h"
#include "fleet/planning/dijkstra_planner.h"

#include <stdexcept>

namespace fleet {

std::unique_ptr<IPathPlanner> PathPlannerFactory::create(const std::string& planner_type) {
    if (planner_type == "astar") {
        return std::make_unique<AStarPlanner>();
    }
    if (planner_type == "dijkstra") {
        return std::make_unique<DijkstraPlanner>();
    }
    throw std::invalid_argument("Unsupported path planner: " + planner_type);
}

}  // namespace fleet
