#include "fleet/runtime/gazebo_trace_writer.h"

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace fleet {
namespace {

std::string task_id_to_string(const std::optional<TaskId>& task_id) {
    return task_id ? std::to_string(*task_id) : std::string{"-"};
}

}  // namespace

GazeboTraceWriter::GazeboTraceWriter(std::string file_path, int frame_duration_ms)
    : file_path_(std::move(file_path)), frame_duration_ms_(frame_duration_ms) {}

std::string GazeboTraceWriter::sanitize_text(std::string value) {
    for (char& c : value) {
        if (c == '\n' || c == '\r' || c == '|' || c == ',') {
            c = '_';
        }
    }
    return value;
}

std::string GazeboTraceWriter::encode_path(const std::vector<Position>& path) {
    std::ostringstream out;
    for (std::size_t index = 0; index < path.size(); ++index) {
        if (index != 0) {
            out << ';';
        }
        out << path[index].x << ':' << path[index].y;
    }
    return out.str();
}

void GazeboTraceWriter::write(const FleetSnapshot& snapshot) const {
    std::lock_guard<std::mutex> lock(mutex_);

    const std::filesystem::path path(file_path_);
    if (!path.parent_path().empty()) {
        std::filesystem::create_directories(path.parent_path());
    }

    const bool need_header = !initialized_ || !std::filesystem::exists(path) || std::filesystem::file_size(path) == 0;
    std::ofstream out(path, std::ios::app);
    if (!out.is_open()) {
        throw std::runtime_error("Unable to open Gazebo trace file: " + path.string());
    }

    if (need_header) {
        out << "trace_version=1\n"
            << "frame_duration_ms=" << frame_duration_ms_ << '\n'
            << "map=" << snapshot.map_width << 'x' << snapshot.map_height << '\n';
        initialized_ = true;
    }

    out << "frame=" << snapshot.cycle
        << "|completed=" << snapshot.completed_tasks
        << "|unfinished=" << snapshot.unfinished_tasks
        << "|travelled=" << snapshot.travelled_cells << '\n';

    out << std::fixed << std::setprecision(2);
    for (const auto& robot : snapshot.robots) {
        out << "robot=" << robot.state.id
            << "|x=" << robot.state.position.x
            << "|y=" << robot.state.position.y
            << "|battery=" << robot.state.battery
            << "|status=" << sanitize_text(to_string(robot.state.status))
            << "|task=" << task_id_to_string(robot.state.task_id)
            << "|wait=" << robot.state.wait_cycles
            << "|carrying=" << (robot.state.carrying ? 1 : 0)
            << "|path=" << encode_path(robot.planned_path)
            << '\n';
    }
    out << "endframe\n";
}

}  // namespace fleet
