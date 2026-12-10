#pragma once

#include "fleet/common/types.h"

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace fleet {

struct RobotTelemetry {
    RobotState state;
    std::vector<Position> planned_path;
};

// Immutable, copyable view of the scheduler state for dashboards and monitoring.
// The snapshot contains no references to manager-owned data.
struct FleetSnapshot {
    int cycle{0};
    int map_width{0};
    int map_height{0};
    std::vector<std::string> map_rows;
    std::vector<RobotTelemetry> robots;
    std::vector<Task> tasks;
    std::size_t completed_tasks{0};
    std::size_t unfinished_tasks{0};
    std::size_t pending_tasks{0};
    std::uint64_t travelled_cells{0};
    int planner_threads{0};
    std::string planner_type;
    bool paused{false};
    bool finished{false};
    double speed_multiplier{1.0};
};

}  // namespace fleet
