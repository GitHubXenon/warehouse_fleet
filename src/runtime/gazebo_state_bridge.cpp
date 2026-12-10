#include <gazebo/common/Plugin.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/transport/transport.hh>

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

namespace gazebo {
namespace {

struct RobotCellState {
    int id{0};
    double x{0.0};
    double y{0.0};
    double battery{100.0};
    std::string status;
    std::string task;
    int wait{0};
    int carrying{0};
};

bool starts_with(const std::string& value, const std::string& prefix) {
    return value.rfind(prefix, 0) == 0;
}

std::vector<std::string> split(const std::string& value, char delimiter) {
    std::vector<std::string> out;
    std::stringstream ss(value);
    std::string item;
    while (std::getline(ss, item, delimiter)) {
        out.push_back(item);
    }
    return out;
}

class WarehouseStateBridge : public WorldPlugin {
public:
    void Load(physics::WorldPtr _world, sdf::ElementPtr _sdf) override {
        world_ = std::move(_world);
        if (_sdf && _sdf->HasElement("state_file")) {
            state_file_ = _sdf->Get<std::string>("state_file");
        }
        if (_sdf && _sdf->HasElement("cell_size")) {
            cell_size_ = _sdf->Get<double>("cell_size");
        }
        if (_sdf && _sdf->HasElement("origin_x")) {
            origin_x_ = _sdf->Get<double>("origin_x");
        }
        if (_sdf && _sdf->HasElement("origin_y")) {
            origin_y_ = _sdf->Get<double>("origin_y");
        }
        update_connection_ = event::Events::ConnectWorldUpdateBegin(
            std::bind(&WarehouseStateBridge::OnUpdate, this));
    }

private:
    void OnUpdate() {
        if (world_ == nullptr || state_file_.empty()) {
            return;
        }
        std::ifstream in(state_file_);
        if (!in.is_open()) {
            return;
        }

        std::map<int, RobotCellState> robots;
        std::string line;
        while (std::getline(in, line)) {
            if (!starts_with(line, "robot=")) {
                continue;
            }
            const auto fields = split(line.substr(6), ',');
            if (fields.size() < 8) {
                continue;
            }
            RobotCellState robot;
            robot.id = std::stoi(fields[0]);
            robot.x = std::stod(fields[1]);
            robot.y = std::stod(fields[2]);
            robot.battery = std::stod(fields[3]);
            robot.status = fields[4];
            robot.task = fields[5];
            robot.wait = std::stoi(fields[6]);
            robot.carrying = std::stoi(fields[7]);
            robots.emplace(robot.id, std::move(robot));
        }

        for (const auto& [id, robot] : robots) {
            const std::string model_name = "robot_" + std::to_string(id);
            auto model = world_->ModelByName(model_name);
            if (!model) {
                continue;
            }
            ignition::math::Pose3d pose(
                origin_x_ + robot.x * cell_size_,
                origin_y_ + robot.y * cell_size_,
                0.12,
                0.0,
                0.0,
                0.0);
            model->SetWorldPose(pose);
        }
    }

    physics::WorldPtr world_;
    event::ConnectionPtr update_connection_;
    std::string state_file_{"logs/gazebo_state.txt"};
    double cell_size_{1.0};
    double origin_x_{0.0};
    double origin_y_{0.0};
};

GZ_REGISTER_WORLD_PLUGIN(WarehouseStateBridge)

}  // namespace
}  // namespace gazebo
