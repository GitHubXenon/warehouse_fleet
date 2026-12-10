#pragma once

#include "fleet/common/types.h"

#include <mutex>
#include <unordered_map>
#include <vector>

namespace fleet {

class RobotManager {
public:
    void add_robot(const RobotConfig& config);
    std::vector<RobotState> snapshot() const;
    std::optional<RobotState> get_robot(RobotId id) const;
    std::vector<RobotState> idle_robots() const;

    bool assign_task(RobotId robot_id, const Task& task);
    void mark_pickup_complete(RobotId robot_id, const Task& task);
    void complete_task(RobotId robot_id);
    void finish_parking(RobotId robot_id);
    void apply_tick(const std::unordered_map<RobotId, Position>& approved_moves,
                    const std::vector<RobotId>& robots_with_work,
                    double movement_battery_cost);

    std::size_t active_robot_count() const;
    std::uint64_t completed_task_count() const;

private:
    mutable std::mutex mutex_;
    std::unordered_map<RobotId, RobotState> robots_;
};

}  // namespace fleet
