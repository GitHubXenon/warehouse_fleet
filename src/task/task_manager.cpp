#include "fleet/task/task_manager.h"

#include <algorithm>
#include <stdexcept>

namespace fleet {

void TaskManager::add_task(const TaskConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (tasks_.find(config.id) != tasks_.end()) {
        throw std::runtime_error("Duplicate task id: " + std::to_string(config.id));
    }
    Task task;
    task.id = config.id;
    task.pickup = config.pickup;
    task.dropoff = config.dropoff;
    task.priority = config.priority;
    tasks_.emplace(task.id, task);
}

std::vector<Task> TaskManager::pending_tasks() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<Task> result;
    for (const auto& entry : tasks_) {
        if (entry.second.status == TaskStatus::Pending) {
            result.push_back(entry.second);
        }
    }
    std::sort(result.begin(), result.end(), [](const Task& lhs, const Task& rhs) {
        if (lhs.priority != rhs.priority) {
            return lhs.priority > rhs.priority;
        }
        return lhs.id < rhs.id;
    });
    return result;
}

std::vector<Task> TaskManager::snapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<Task> result;
    result.reserve(tasks_.size());
    for (const auto& entry : tasks_) {
        result.push_back(entry.second);
    }
    std::sort(result.begin(), result.end(), [](const Task& lhs, const Task& rhs) {
        if (lhs.status != rhs.status) {
            return static_cast<int>(lhs.status) < static_cast<int>(rhs.status);
        }
        if (lhs.priority != rhs.priority) {
            return lhs.priority > rhs.priority;
        }
        return lhs.id < rhs.id;
    });
    return result;
}

std::optional<Task> TaskManager::get_task(TaskId id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = tasks_.find(id);
    if (it == tasks_.end()) {
        return std::nullopt;
    }
    return it->second;
}

bool TaskManager::claim_task(TaskId id, RobotId robot_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = tasks_.find(id);
    if (it == tasks_.end() || it->second.status != TaskStatus::Pending) {
        return false;
    }
    it->second.status = TaskStatus::Assigned;
    it->second.assigned_robot = robot_id;
    return true;
}

void TaskManager::release_task(TaskId id) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = tasks_.find(id);
    if (it != tasks_.end() && it->second.status == TaskStatus::Assigned) {
        it->second.status = TaskStatus::Pending;
        it->second.assigned_robot.reset();
    }
}

void TaskManager::mark_in_progress(TaskId id) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = tasks_.find(id);
    if (it != tasks_.end() && it->second.status == TaskStatus::Assigned) {
        it->second.status = TaskStatus::InProgress;
    }
}

void TaskManager::complete_task(TaskId id) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = tasks_.find(id);
    if (it != tasks_.end()) {
        it->second.status = TaskStatus::Completed;
    }
}

std::size_t TaskManager::pending_count() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::size_t count = 0;
    for (const auto& entry : tasks_) {
        if (entry.second.status == TaskStatus::Pending) {
            ++count;
        }
    }
    return count;
}

std::size_t TaskManager::unfinished_count() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::size_t count = 0;
    for (const auto& entry : tasks_) {
        if (entry.second.status != TaskStatus::Completed && entry.second.status != TaskStatus::Failed) {
            ++count;
        }
    }
    return count;
}

std::size_t TaskManager::completed_count() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::size_t count = 0;
    for (const auto& entry : tasks_) {
        if (entry.second.status == TaskStatus::Completed) {
            ++count;
        }
    }
    return count;
}

}  // namespace fleet
