#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace fleet {

using RobotId = std::uint32_t;
using TaskId = std::uint64_t;

struct Position {
    int x{0};
    int y{0};

    bool operator==(const Position& other) const noexcept {
        return x == other.x && y == other.y;
    }

    bool operator!=(const Position& other) const noexcept {
        return !(*this == other);
    }

    bool operator<(const Position& other) const noexcept {
        return y == other.y ? x < other.x : y < other.y;
    }
};

struct PositionHash {
    std::size_t operator()(const Position& p) const noexcept {
        const auto x = static_cast<std::uint32_t>(p.x);
        const auto y = static_cast<std::uint32_t>(p.y);
        return (static_cast<std::size_t>(x) << 32U) ^ static_cast<std::size_t>(y);
    }
};

enum class RobotStatus {
    Idle,
    Assigned,
    Moving,
    Waiting,
    Faulted,
    Parking,
    Stopped
};

enum class TaskStatus {
    Pending,
    Assigned,
    InProgress,
    Completed,
    Failed
};

enum class TaskPhase {
    ToPickup,
    ToDropoff
};

struct Task {
    TaskId id{0};
    Position pickup;
    Position dropoff;
    int priority{1};
    TaskStatus status{TaskStatus::Pending};
    std::optional<RobotId> assigned_robot;
};

struct RobotState {
    RobotId id{0};
    Position position;
    Position parking_position;
    Position target;
    bool has_target{false};
    double battery{100.0};
    RobotStatus status{RobotStatus::Idle};
    std::optional<TaskId> task_id;
    TaskPhase task_phase{TaskPhase::ToPickup};
    bool carrying{false};
    bool returning_to_park{false};
    int wait_cycles{0};
    std::uint64_t completed_tasks{0};
    std::uint64_t travelled_cells{0};
};

struct RobotConfig {
    RobotId id{0};
    Position start;
    double initial_battery{100.0};
};

struct TaskConfig {
    TaskId id{0};
    Position pickup;
    Position dropoff;
    int priority{1};
};

struct RuntimeConfig {
    int control_period_ms{100};
    int planner_threads{4};
    std::string planner_type{"astar"};
    int max_cycles{1500};
    int render_interval{10};
    double movement_battery_cost{0.15};
    std::string map_file{"maps/warehouse.map"};
    std::string log_file{"logs/fleet.log"};
    std::vector<RobotConfig> robots;
    std::vector<TaskConfig> tasks;
};

inline std::string to_string(RobotStatus status) {
    switch (status) {
        case RobotStatus::Idle: return "IDLE";
        case RobotStatus::Assigned: return "ASSIGNED";
        case RobotStatus::Moving: return "MOVING";
        case RobotStatus::Waiting: return "WAITING";
        case RobotStatus::Faulted: return "FAULTED";
        case RobotStatus::Parking: return "PARKING";
        case RobotStatus::Stopped: return "STOPPED";
    }
    return "UNKNOWN";
}

inline std::string to_string(TaskStatus status) {
    switch (status) {
        case TaskStatus::Pending: return "PENDING";
        case TaskStatus::Assigned: return "ASSIGNED";
        case TaskStatus::InProgress: return "IN_PROGRESS";
        case TaskStatus::Completed: return "COMPLETED";
        case TaskStatus::Failed: return "FAILED";
    }
    return "UNKNOWN";
}

inline int manhattan_distance(const Position& a, const Position& b) noexcept {
    const int dx = a.x > b.x ? a.x - b.x : b.x - a.x;
    const int dy = a.y > b.y ? a.y - b.y : b.y - a.y;
    return dx + dy;
}

}  // namespace fleet
