#pragma once

#include "fleet/planning/path_planner.h"

#include <memory>
#include <string>

namespace fleet {

class PathPlannerFactory {
public:
    static std::unique_ptr<IPathPlanner> create(const std::string& planner_type);
};

}  // namespace fleet
