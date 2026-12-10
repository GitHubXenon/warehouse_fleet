#include "fleet/task/task_allocator.h"

#include <limits>
#include <sstream>

namespace fleet {

TaskAllocator::TaskAllocator(RobotManager& robot_manager, TaskManager& task_manager, AsyncLogger& logger)
    : robot_manager_(robot_manager), task_manager_(task_manager), logger_(logger) {}

double TaskAllocator::assignment_cost(const RobotState& robot, const Task& task) const {
    const int approach = manhattan_distance(robot.position, task.pickup);
    const int transport = manhattan_distance(task.pickup, task.dropoff);
    const double battery_penalty = robot.battery < 30.0 ? (30.0 - robot.battery) * 2.0 : 0.0;
    const double priority_bonus = static_cast<double>(task.priority) * 4.0;
    return static_cast<double>(approach) + 0.55 * static_cast<double>(transport) + battery_penalty - priority_bonus;
}

void TaskAllocator::allocate_pending_tasks() {
    auto idle_robots = robot_manager_.idle_robots();
    for (const RobotState& robot : idle_robots) {
        const auto pending = task_manager_.pending_tasks();
        if (pending.empty()) {
            return;
        }
        const Task* selected = nullptr;
        double best_cost = std::numeric_limits<double>::infinity();
        for (const Task& task : pending) {
            const double cost = assignment_cost(robot, task);
            if (cost < best_cost) {
                best_cost = cost;
                selected = &task;
            }
        }
        if (selected == nullptr || !task_manager_.claim_task(selected->id, robot.id)) {
            continue;
        }
        const auto claimed_task = task_manager_.get_task(selected->id);
        if (!claimed_task || !robot_manager_.assign_task(robot.id, *claimed_task)) {
            task_manager_.release_task(selected->id);
            logger_.warn("Task allocation rolled back for task " + std::to_string(selected->id));
            continue;
        }
        std::ostringstream message;
        message << "Task " << claimed_task->id << " assigned to robot " << robot.id
                << " (assignment_cost=" << best_cost << ")";
        logger_.info(message.str());
    }
}

}  // namespace fleet
