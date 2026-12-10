#include "fleet/robot/behavior_controller.h"

namespace fleet {

RobotIntent BehaviorController::decide(const RobotState& robot, const PathResult& path) const {
    RobotIntent intent;
    intent.robot_id = robot.id;
    if (robot.status == RobotStatus::Faulted || robot.status == RobotStatus::Stopped ||
        (!robot.task_id && !robot.returning_to_park) || !robot.has_target || !path.reachable || path.path.size() < 2) {
        return intent;
    }
    intent.next_position = path.path[1];
    return intent;
}

}  // namespace fleet
