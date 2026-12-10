#pragma once

#include "fleet/common/types.h"

#include <mutex>
#include <optional>
#include <unordered_map>
#include <vector>

namespace fleet {

class TaskManager {
public:
    void add_task(const TaskConfig& config);
    std::vector<Task> pending_tasks() const;
    std::vector<Task> snapshot() const;
    std::optional<Task> get_task(TaskId id) const;
    bool claim_task(TaskId id, RobotId robot_id);
    void release_task(TaskId id);
    void mark_in_progress(TaskId id);
    void complete_task(TaskId id);
    std::size_t pending_count() const;
    std::size_t unfinished_count() const;
    std::size_t completed_count() const;

private:
    mutable std::mutex mutex_;
    std::unordered_map<TaskId, Task> tasks_;
};

}  // namespace fleet
