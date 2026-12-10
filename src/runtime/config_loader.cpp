#include "fleet/runtime/config_loader.h"

#include <algorithm>
#include <cctype>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace fleet {
namespace {

std::string trim(std::string value) {
    const auto first = std::find_if_not(value.begin(), value.end(), [](unsigned char c) {
        return std::isspace(c) != 0;
    });
    const auto last = std::find_if_not(value.rbegin(), value.rend(), [](unsigned char c) {
        return std::isspace(c) != 0;
    }).base();
    if (first >= last) {
        return {};
    }
    return std::string(first, last);
}

std::vector<std::string> split(const std::string& value, char delimiter) {
    std::vector<std::string> result;
    std::stringstream stream(value);
    std::string item;
    while (std::getline(stream, item, delimiter)) {
        result.push_back(trim(item));
    }
    return result;
}

int parse_int(const std::string& value, const std::string& key) {
    try {
        std::size_t parsed = 0;
        const int number = std::stoi(value, &parsed);
        if (parsed != value.size()) {
            throw std::invalid_argument("trailing characters");
        }
        return number;
    } catch (const std::exception&) {
        throw std::runtime_error("Invalid integer for configuration key '" + key + "': " + value);
    }
}

std::uint64_t parse_uint64(const std::string& value, const std::string& key) {
    try {
        if (value.empty() || value.front() == '-') {
            throw std::invalid_argument("negative or empty identifier");
        }
        std::size_t parsed = 0;
        const auto number = std::stoull(value, &parsed);
        if (parsed != value.size()) {
            throw std::invalid_argument("trailing characters");
        }
        return static_cast<std::uint64_t>(number);
    } catch (const std::exception&) {
        throw std::runtime_error("Invalid unsigned identifier for configuration key '" + key + "': " + value);
    }
}

double parse_double(const std::string& value, const std::string& key) {
    try {
        std::size_t parsed = 0;
        const double number = std::stod(value, &parsed);
        if (parsed != value.size()) {
            throw std::invalid_argument("trailing characters");
        }
        return number;
    } catch (const std::exception&) {
        throw std::runtime_error("Invalid number for configuration key '" + key + "': " + value);
    }
}

}  // namespace

RuntimeConfig ConfigLoader::load(const std::string& file_path) {
    std::ifstream input(file_path);
    if (!input.is_open()) {
        throw std::runtime_error("Unable to open runtime configuration: " + file_path);
    }

    RuntimeConfig config;
    std::string line;
    std::size_t line_number = 0;
    while (std::getline(input, line)) {
        ++line_number;
        const auto comment = line.find('#');
        if (comment != std::string::npos) {
            line = line.substr(0, comment);
        }
        line = trim(line);
        if (line.empty()) {
            continue;
        }
        const auto separator = line.find('=');
        if (separator == std::string::npos) {
            throw std::runtime_error("Expected key=value at " + file_path + ":" + std::to_string(line_number));
        }
        const std::string key = trim(line.substr(0, separator));
        const std::string value = trim(line.substr(separator + 1));

        if (key == "control_period_ms") {
            config.control_period_ms = parse_int(value, key);
        } else if (key == "planner_threads") {
            config.planner_threads = parse_int(value, key);
        } else if (key == "planner_type") {
            config.planner_type = value;
        } else if (key == "max_cycles") {
            config.max_cycles = parse_int(value, key);
        } else if (key == "render_interval") {
            config.render_interval = parse_int(value, key);
        } else if (key == "movement_battery_cost") {
            config.movement_battery_cost = parse_double(value, key);
        } else if (key == "map_file") {
            config.map_file = value;
        } else if (key == "log_file") {
            config.log_file = value;
        } else if (key == "robot") {
            const auto fields = split(value, ',');
            if (fields.size() != 3 && fields.size() != 4) {
                throw std::runtime_error("robot expects id,x,y[,battery] at line " + std::to_string(line_number));
            }
            RobotConfig robot;
            const auto robot_id = parse_uint64(fields[0], "robot.id");
            if (robot_id > std::numeric_limits<RobotId>::max()) {
                throw std::runtime_error("robot.id exceeds the supported range");
            }
            robot.id = static_cast<RobotId>(robot_id);
            robot.start = {parse_int(fields[1], "robot.x"), parse_int(fields[2], "robot.y")};
            if (fields.size() == 4) {
                robot.initial_battery = parse_double(fields[3], "robot.battery");
            }
            config.robots.push_back(robot);
        } else if (key == "task") {
            const auto fields = split(value, ',');
            if (fields.size() != 6) {
                throw std::runtime_error("task expects id,pickup_x,pickup_y,dropoff_x,dropoff_y,priority at line " +
                                         std::to_string(line_number));
            }
            TaskConfig task;
            task.id = parse_uint64(fields[0], "task.id");
            task.pickup = {parse_int(fields[1], "task.pickup_x"), parse_int(fields[2], "task.pickup_y")};
            task.dropoff = {parse_int(fields[3], "task.dropoff_x"), parse_int(fields[4], "task.dropoff_y")};
            task.priority = parse_int(fields[5], "task.priority");
            config.tasks.push_back(task);
        } else {
            throw std::runtime_error("Unknown configuration key '" + key + "' at line " + std::to_string(line_number));
        }
    }

    if (config.robots.empty()) {
        throw std::runtime_error("At least one robot must be configured");
    }
    if (config.control_period_ms <= 0 || config.planner_threads <= 0 || config.max_cycles <= 0 ||
        config.render_interval <= 0 || config.movement_battery_cost < 0.0) {
        throw std::runtime_error("Runtime configuration contains a non-positive or invalid setting");
    }
    return config;
}

}  // namespace fleet
