#include "fleet/robot/robot_manager.h"

#include <stdexcept>

namespace fleet {

void RobotManager::add_robot(const RobotConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (robots_.find(config.id) != robots_.end()) {
        throw std::runtime_error("Duplicate robot id: " + std::to_string(config.id));
    }
    RobotState state;
    state.id = config.id;
    state.position = config.start;
    state.parking_position = config.start;
    state.battery = config.initial_battery;
    robots_.emplace(config.id, state);
}

std::vector<RobotState> RobotManager::snapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<RobotState> result;
    result.reserve(robots_.size());
    for (const auto& entry : robots_) {
        result.push_back(entry.second);
    }
    return result;
}

std::optional<RobotState> RobotManager::get_robot(RobotId id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = robots_.find(id);
    if (it == robots_.end()) {
        return std::nullopt;
    }
    return it->second;
}

std::vector<RobotState> RobotManager::idle_robots() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<RobotState> result;
    for (const auto& entry : robots_) {
        if (entry.second.status == RobotStatus::Idle && !entry.second.task_id && entry.second.battery > 5.0) {
            result.push_back(entry.second);
        }
    }
    return result;
}

bool RobotManager::assign_task(RobotId robot_id, const Task& task) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = robots_.find(robot_id);
    if (it == robots_.end() || it->second.task_id || it->second.returning_to_park ||
        it->second.status != RobotStatus::Idle) {
        return false;
    }
    RobotState& robot = it->second;
    robot.task_id = task.id;
    robot.task_phase = TaskPhase::ToPickup;
    robot.target = task.pickup;
    robot.has_target = true;
    robot.carrying = false;
    robot.status = RobotStatus::Assigned;
    robot.wait_cycles = 0;
    return true;
}

void RobotManager::mark_pickup_complete(RobotId robot_id, const Task& task) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = robots_.find(robot_id);
    if (it == robots_.end() || !it->second.task_id || *it->second.task_id != task.id) {
        return;
    }
    RobotState& robot = it->second;
    robot.carrying = true;
    robot.task_phase = TaskPhase::ToDropoff;
    robot.target = task.dropoff;
    robot.has_target = true;
    robot.status = RobotStatus::Assigned;
    robot.wait_cycles = 0;
}

void RobotManager::complete_task(RobotId robot_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = robots_.find(robot_id);
    if (it == robots_.end()) {
        return;
    }
    RobotState& robot = it->second;
    if (robot.task_id) {
        ++robot.completed_tasks;
    }
    robot.task_id.reset();
    robot.has_target = false;
    robot.carrying = false;
    robot.wait_cycles = 0;
    robot.returning_to_park = robot.position != robot.parking_position;
    if (robot.returning_to_park) {
        robot.target = robot.parking_position;
        robot.has_target = true;
        robot.status = RobotStatus::Parking;
    } else {
        robot.has_target = false;
        robot.status = RobotStatus::Idle;
    }
}

void RobotManager::finish_parking(RobotId robot_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = robots_.find(robot_id);
    if (it == robots_.end()) {
        return;
    }
    RobotState& robot = it->second;
    robot.returning_to_park = false;
    robot.has_target = false;
    robot.status = RobotStatus::Idle;
    robot.wait_cycles = 0;
}

void RobotManager::apply_tick(const std::unordered_map<RobotId, Position>& approved_moves,
                              const std::vector<RobotId>& robots_with_work,
                              double movement_battery_cost) {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const RobotId id : robots_with_work) {
        const auto robot_it = robots_.find(id);
        if (robot_it == robots_.end()) {
            continue;
        }
        RobotState& robot = robot_it->second;
        const auto move_it = approved_moves.find(id);
        if (move_it != approved_moves.end() && move_it->second != robot.position) {
            robot.position = move_it->second;
            robot.battery = robot.battery > movement_battery_cost
                                ? robot.battery - movement_battery_cost
                                : 0.0;
            ++robot.travelled_cells;
            robot.wait_cycles = 0;
            robot.status = robot.returning_to_park ? RobotStatus::Parking : RobotStatus::Moving;
        } else if ((robot.task_id || robot.returning_to_park) && robot.has_target && robot.position != robot.target) {
            ++robot.wait_cycles;
            robot.status = robot.returning_to_park ? RobotStatus::Parking : RobotStatus::Waiting;
        }
    }
}

std::size_t RobotManager::active_robot_count() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::size_t count = 0;
    for (const auto& entry : robots_) {
        if (entry.second.task_id || entry.second.returning_to_park) {
            ++count;
        }
    }
    return count;
}

std::uint64_t RobotManager::completed_task_count() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::uint64_t count = 0;
    for (const auto& entry : robots_) {
        count += entry.second.completed_tasks;
    }
    return count;
}

}  // namespace fleet
