#pragma once

#include "fleet/common/types.h"
#include "fleet/core/grid_map.h"

#include <string>
#include <vector>

namespace fleet {

class WarehouseRenderer {
public:
    std::string render(const GridMap& map,
                       const std::vector<RobotState>& robots,
                       int cycle,
                       std::size_t completed_tasks) const;
};

}  // namespace fleet
