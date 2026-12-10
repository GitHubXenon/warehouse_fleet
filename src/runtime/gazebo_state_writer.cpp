#include "fleet/runtime/gazebo_state_writer.h"

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace fleet {
namespace {

std::string sanitize_text(std::string value) {
    for (char& c : value) {
        if (c == '\n' || c == '\r' || c == ',') {
            c = '_';
        }
    }
    return value;
}

}  // namespace

GazeboStateWriter::GazeboStateWriter(std::string file_path)
    : file_path_(std::move(file_path)) {}

void GazeboStateWriter::write(const FleetSnapshot& snapshot) const {
    const std::filesystem::path path(file_path_);
    if (!path.parent_path().empty()) {
        std::filesystem::create_directories(path.parent_path());
    }

    const std::filesystem::path temp_path = path.string() + ".tmp";
    std::ofstream out(temp_path, std::ios::trunc);
    if (!out.is_open()) {
        throw std::runtime_error("Unable to open Gazebo state file: " + temp_path.string());
    }

    out << "cycle=" << snapshot.cycle << '\n';
    out << "map=" << snapshot.map_width << 'x' << snapshot.map_height << '\n';
    out << "completed_tasks=" << snapshot.completed_tasks << '\n';
    out << "unfinished_tasks=" << snapshot.unfinished_tasks << '\n';
    out << "travelled_cells=" << snapshot.travelled_cells << '\n';
    out << std::fixed << std::setprecision(2);
    for (const auto& robot : snapshot.robots) {
        out << "robot="
            << robot.state.id << ','
            << robot.state.position.x << ','
            << robot.state.position.y << ','
            << robot.state.battery << ','
            << sanitize_text(to_string(robot.state.status)) << ','
            << (robot.state.task_id ? std::to_string(*robot.state.task_id) : std::string{"-"}) << ','
            << robot.state.wait_cycles << ','
            << (robot.state.carrying ? 1 : 0) << '\n';
    }

    out.close();
    std::filesystem::rename(temp_path, path);
}

}  // namespace fleet
