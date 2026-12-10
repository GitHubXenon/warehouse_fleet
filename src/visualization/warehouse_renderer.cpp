#include "fleet/visualization/warehouse_renderer.h"

#include <iomanip>
#include <sstream>
#include <unordered_map>

namespace fleet {

std::string WarehouseRenderer::render(const GridMap& map,
                                      const std::vector<RobotState>& robots,
                                      int cycle,
                                      std::size_t completed_tasks) const {
    std::vector<std::string> canvas = map.rows();
    std::unordered_map<Position, RobotId, PositionHash> robot_cells;
    for (const RobotState& robot : robots) {
        robot_cells.emplace(robot.position, robot.id);
    }

    std::ostringstream output;
    output << "\n========== WAREHOUSE FLEET / CYCLE " << cycle << " ==========" << '\n';
    output << "Completed tasks: " << completed_tasks << "\n\n";
    for (int y = 0; y < map.height(); ++y) {
        for (int x = 0; x < map.width(); ++x) {
            const Position position{x, y};
            const auto robot_it = robot_cells.find(position);
            if (robot_it == robot_cells.end()) {
                output << canvas[static_cast<std::size_t>(y)][static_cast<std::size_t>(x)];
            } else {
                const RobotId id = robot_it->second;
                const char symbol = id < 10U ? static_cast<char>('0' + id)
                                             : static_cast<char>('A' + ((id - 10U) % 26U));
                output << symbol;
            }
        }
        output << '\n';
    }

    output << "\nROBOT STATUS\n";
    output << std::left << std::setw(8) << "Robot" << std::setw(12) << "Position"
           << std::setw(12) << "Status" << std::setw(10) << "Battery"
           << std::setw(10) << "Task" << "Wait\n";
    for (const RobotState& robot : robots) {
        std::ostringstream position;
        position << '(' << robot.position.x << ',' << robot.position.y << ')';
        output << std::left << std::setw(8) << robot.id << std::setw(12) << position.str()
               << std::setw(12) << to_string(robot.status);
        std::ostringstream battery;
        battery << std::fixed << std::setprecision(1) << robot.battery << '%';
        output << std::setw(10) << battery.str();
        output << std::setw(10) << (robot.task_id ? std::to_string(*robot.task_id) : "-")
               << robot.wait_cycles << '\n';
    }
    output << "==================================================\n";
    return output.str();
}

}  // namespace fleet
