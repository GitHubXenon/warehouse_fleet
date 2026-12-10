#pragma once

#include "fleet/common/async_logger.h"
#include "fleet/robot/robot_manager.h"
#include "fleet/task/task_manager.h"

namespace fleet {

class TaskAllocator {
public:
    TaskAllocator(RobotManager& robot_manager, TaskManager& task_manager, AsyncLogger& logger);
    void allocate_pending_tasks();

private:
    double assignment_cost(const RobotState& robot, const Task& task) const;

    RobotManager& robot_manager_;
    TaskManager& task_manager_;
    AsyncLogger& logger_;
};

}  // namespace fleet
