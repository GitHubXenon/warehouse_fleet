#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <functional>
#include <iomanip>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace gazebo {
namespace {

struct ReplayRobot {
    int id{0};
    double x{0.0};
    double y{0.0};
    double battery{100.0};
    std::string status;
    std::string task;
    int wait{0};
    int carrying{0};
    std::vector<ignition::math::Vector2d> path;
};

struct ReplayFrame {
    std::size_t index{0};
    double time{0.0};
    std::size_t completed{0};
    std::size_t unfinished{0};
    std::uint64_t travelled{0};
    std::vector<ReplayRobot> robots;
};

struct TaskInfo {
    int id{0};
    ignition::math::Vector2d pickup;
    ignition::math::Vector2d dropoff;
    int priority{1};
};

struct CargoSlot {
    std::string shelf_name;
    double local_x{0.0};
    double local_y{-0.48};
    int level{1};
};

struct ShelfBox {
    std::string name;
    ignition::math::Pose3d pose;
    double local_half_x{0.60};
    double local_half_y{0.90};
};

enum class CargoState {
    AtPickup,
    Carried,
    AtDropoff
};

std::string trim(const std::string& value) {
    std::size_t first = 0;
    while (first < value.size() &&
           std::isspace(static_cast<unsigned char>(value[first]))) {
        ++first;
    }
    std::size_t last = value.size();
    while (last > first &&
           std::isspace(static_cast<unsigned char>(value[last - 1]))) {
        --last;
    }
    return value.substr(first, last - first);
}

bool starts_with(const std::string& value, const std::string& prefix) {
    return value.rfind(prefix, 0) == 0;
}

std::vector<std::string> split(const std::string& value, char delimiter) {
    std::vector<std::string> out;
    std::stringstream stream(value);
    std::string item;
    while (std::getline(stream, item, delimiter)) {
        out.push_back(trim(item));
    }
    return out;
}

std::map<std::string, std::string> parse_key_values(const std::string& line,
                                                     char item_delimiter = '|') {
    std::map<std::string, std::string> fields;
    for (const auto& item : split(line, item_delimiter)) {
        const auto equals = item.find('=');
        if (equals == std::string::npos) {
            continue;
        }
        const std::string key = trim(item.substr(0, equals));
        const std::string value = trim(item.substr(equals + 1));
        if (!key.empty()) {
            fields[key] = value;
        }
    }
    return fields;
}

std::string get_string(const std::map<std::string, std::string>& fields,
                       const std::string& key,
                       const std::string& fallback = {}) {
    const auto found = fields.find(key);
    return found == fields.end() ? fallback : found->second;
}

double get_double(const std::map<std::string, std::string>& fields,
                  const std::string& key,
                  double fallback = 0.0) {
    const auto found = fields.find(key);
    if (found == fields.end()) {
        return fallback;
    }
    try {
        return std::stod(found->second);
    } catch (...) {
        return fallback;
    }
}

int get_int(const std::map<std::string, std::string>& fields,
            const std::string& key,
            int fallback = 0) {
    const auto found = fields.find(key);
    if (found == fields.end()) {
        return fallback;
    }
    try {
        return std::stoi(found->second);
    } catch (...) {
        return fallback;
    }
}

std::vector<ignition::math::Vector2d> parse_path(const std::string& text) {
    std::vector<ignition::math::Vector2d> path;
    if (text.empty() || text == "-") {
        return path;
    }

    for (const auto& point : split(text, ';')) {
        const auto colon = point.find(':');
        if (colon == std::string::npos) {
            continue;
        }
        try {
            const double x = std::stod(point.substr(0, colon));
            const double y = std::stod(point.substr(colon + 1));
            path.emplace_back(x, y);
        } catch (...) {
            // Ignore malformed path points, but keep the rest of the trace usable.
        }
    }
    return path;
}

ignition::math::Pose3d pose_for_cell(double origin_x,
                                     double origin_y,
                                     double cell_size,
                                     double x,
                                     double y,
                                     double z,
                                     double yaw = 0.0) {
    return ignition::math::Pose3d(origin_x + x * cell_size,
                                  origin_y + y * cell_size,
                                  z, 0.0, 0.0, yaw);
}

std::string marker_name(int robot_id, std::size_t index) {
    return "path_marker_" + std::to_string(robot_id) + "_" + std::to_string(index);
}

std::string cargo_name(int task_id) {
    return "cargo_task_" + std::to_string(task_id);
}

std::array<double, 3> robot_color(int robot_id) {
    switch ((robot_id - 1) % 4) {
        case 0: return {0.15, 0.75, 0.95};
        case 1: return {0.95, 0.55, 0.15};
        case 2: return {0.40, 0.90, 0.30};
        default: return {0.95, 0.25, 0.55};
    }
}

std::string make_marker_sdf(const std::string& name,
                            double r,
                            double g,
                            double b,
                            double radius) {
    std::ostringstream out;
    out << std::fixed << std::setprecision(4)
        << "<?xml version='1.0'?>\n"
        << "<sdf version='1.6'>\n"
        << "  <model name='" << name << "'>\n"
        << "    <static>true</static>\n"
        << "    <pose>9999 9999 -9999 0 0 0</pose>\n"
        << "    <link name='link'>\n"
        << "      <visual name='visual'>\n"
        << "        <geometry><sphere><radius>" << radius << "</radius></sphere></geometry>\n"
        << "        <material><ambient>" << r << ' ' << g << ' ' << b
        << " 0.86</ambient><diffuse>" << r << ' ' << g << ' ' << b
        << " 0.86</diffuse></material>\n"
        << "      </visual>\n"
        << "    </link>\n"
        << "  </model>\n"
        << "</sdf>\n";
    return out.str();
}

std::string make_box_visual_sdf(const std::string& name,
                                const ignition::math::Pose3d& pose,
                                double sx,
                                double sy,
                                double sz,
                                double r,
                                double g,
                                double b) {
    std::ostringstream out;
    out << std::fixed << std::setprecision(5)
        << "<?xml version='1.0'?>\n"
        << "<sdf version='1.6'>\n"
        << "  <model name='" << name << "'>\n"
        << "    <static>true</static>\n"
        << "    <pose>" << pose.Pos().X() << ' ' << pose.Pos().Y() << ' '
        << pose.Pos().Z() << " 0 0 " << pose.Rot().Yaw() << "</pose>\n"
        << "    <link name='link'>\n"
        << "      <visual name='visual'>\n"
        << "        <geometry><box><size>" << sx << ' ' << sy << ' ' << sz
        << "</size></box></geometry>\n"
        << "        <material><ambient>" << r << ' ' << g << ' ' << b
        << " 1</ambient><diffuse>" << r << ' ' << g << ' ' << b
        << " 1</diffuse></material>\n"
        << "      </visual>\n"
        << "    </link>\n"
        << "  </model>\n"
        << "</sdf>\n";
    return out.str();
}

}  // namespace

class WarehouseReplayBridge : public WorldPlugin {
public:
    void Load(physics::WorldPtr world, sdf::ElementPtr sdf) override {
        world_ = std::move(world);
        if (!world_) {
            gzerr << "[warehouse_replay_bridge] World pointer is null\n";
            return;
        }

        read_sdf_parameter(sdf, "trace_file", trace_file_);
        read_sdf_parameter(sdf, "config_file", config_file_);
        read_sdf_parameter(sdf, "cargo_layout_file", cargo_layout_file_);
        read_sdf_parameter(sdf, "model_prefix", model_prefix_);
        read_sdf_parameter(sdf, "cell_size", cell_size_);
        read_sdf_parameter(sdf, "origin_x", origin_x_);
        read_sdf_parameter(sdf, "origin_y", origin_y_);
        read_sdf_parameter(sdf, "playback_speed", playback_speed_);
        read_sdf_parameter(sdf, "granularity", granularity_);
        read_sdf_parameter(sdf, "robot_radius", robot_radius_);
        read_sdf_parameter(sdf, "safety_margin", safety_margin_);
        read_sdf_parameter(sdf, "cargo_robot_height", cargo_robot_height_);
        read_sdf_parameter(sdf, "route_radius", route_radius_);
        read_sdf_parameter(sdf, "route_height", route_height_);

        granularity_ = std::max(1, granularity_);
        playback_speed_ = std::max(0.01, playback_speed_);
        frame_duration_ms_ = 100.0;

        load_tasks_from_config();
        load_cargo_layout();
        load_trace();
        reset_replay_state();

        // Gazebo can invoke WorldPlugin::Load before every <include> has become
        // queryable through ModelByName(). Scene assets are therefore created
        // lazily from OnUpdate, and robot motion is held until all 16 racks exist.

        update_connection_ = event::Events::ConnectWorldUpdateBegin(
            std::bind(&WarehouseReplayBridge::OnUpdate, this));

        gzlog << "[warehouse_replay_bridge] trace ready: " << frames_.size()
              << " expanded frames, " << tasks_.size() << " configured tasks, "
              << "waiting for " << expected_shelf_count_ << " rack models before replay. "
              << "Interpolation x" << granularity_ << ", playback speed "
              << playback_speed_ << "\n";
    }

private:
    template <typename T>
    void read_sdf_parameter(const sdf::ElementPtr& sdf,
                            const std::string& name,
                            T& destination) {
        if (sdf && sdf->HasElement(name)) {
            destination = sdf->Get<T>(name);
        }
    }

    void load_tasks_from_config() {
        tasks_.clear();
        std::ifstream input(config_file_);
        if (!input.is_open()) {
            gzerr << "[warehouse_replay_bridge] Cannot open task config: "
                  << config_file_ << "\n";
            return;
        }

        std::string line;
        while (std::getline(input, line)) {
            line = trim(line);
            if (!starts_with(line, "task=")) {
                continue;
            }
            const auto fields = split(line.substr(5), ',');
            if (fields.size() != 6) {
                gzerr << "[warehouse_replay_bridge] Ignoring malformed task record: "
                      << line << "\n";
                continue;
            }
            try {
                TaskInfo task;
                task.id = std::stoi(fields[0]);
                task.pickup = ignition::math::Vector2d(std::stod(fields[1]), std::stod(fields[2]));
                task.dropoff = ignition::math::Vector2d(std::stod(fields[3]), std::stod(fields[4]));
                task.priority = std::stoi(fields[5]);
                tasks_[task.id] = task;
            } catch (...) {
                gzerr << "[warehouse_replay_bridge] Invalid task record: " << line << "\n";
            }
        }
    }

    void load_cargo_layout() {
        cargo_slots_.clear();
        std::ifstream input(cargo_layout_file_);
        if (!input.is_open()) {
            gzerr << "[warehouse_replay_bridge] Cannot open cargo layout: "
                  << cargo_layout_file_ << "\n";
            return;
        }

        std::string line;
        while (std::getline(input, line)) {
            line = trim(line);
            if (!starts_with(line, "cargo=")) {
                continue;
            }
            const auto fields = split(line.substr(6), ',');
            if (fields.size() != 5) {
                gzerr << "[warehouse_replay_bridge] Ignoring malformed cargo record: "
                      << line << "\n";
                continue;
            }
            try {
                const int task_id = std::stoi(fields[0]);
                CargoSlot slot;
                slot.shelf_name = fields[1];
                slot.local_x = std::stod(fields[2]);
                slot.local_y = std::stod(fields[3]);
                slot.level = std::clamp(std::stoi(fields[4]), 0, 2);
                cargo_slots_[task_id] = slot;
            } catch (...) {
                gzerr << "[warehouse_replay_bridge] Invalid cargo record: " << line << "\n";
            }
        }
    }

    void load_trace() {
        raw_frames_.clear();
        frames_.clear();

        std::ifstream input(trace_file_);
        if (!input.is_open()) {
            gzerr << "[warehouse_replay_bridge] Cannot open trace: " << trace_file_ << "\n";
            return;
        }

        ReplayFrame current;
        bool inside_frame = false;
        std::string line;

        auto commit_frame = [&]() {
            if (!inside_frame) {
                return;
            }
            current.index = raw_frames_.size();
            raw_frames_.push_back(current);
            current = ReplayFrame{};
            inside_frame = false;
        };

        while (std::getline(input, line)) {
            line = trim(line);
            if (line.empty() || line[0] == '#') {
                continue;
            }

            if (starts_with(line, "frame_duration_ms=")) {
                try {
                    frame_duration_ms_ = std::max(1.0, std::stod(line.substr(18)));
                } catch (...) {
                    frame_duration_ms_ = 100.0;
                }
                continue;
            }

            if (starts_with(line, "frame=")) {
                commit_frame();
                inside_frame = true;
                const auto fields = parse_key_values(line);
                current.index = static_cast<std::size_t>(std::max(0, get_int(fields, "frame", 0)));
                current.completed = static_cast<std::size_t>(std::max(0, get_int(fields, "completed", 0)));
                current.unfinished = static_cast<std::size_t>(std::max(0, get_int(fields, "unfinished", 0)));
                const auto travelled_it = fields.find("travelled");
                if (travelled_it != fields.end()) {
                    try {
                        current.travelled = static_cast<std::uint64_t>(std::stoull(travelled_it->second));
                    } catch (...) {
                        current.travelled = 0;
                    }
                }
                continue;
            }

            if (starts_with(line, "robot=")) {
                const auto fields = parse_key_values(line);
                ReplayRobot robot;
                robot.id = get_int(fields, "robot", 0);
                if (robot.id <= 0) {
                    continue;
                }
                robot.x = get_double(fields, "x", 0.0);
                robot.y = get_double(fields, "y", 0.0);
                robot.battery = get_double(fields, "battery", 100.0);
                robot.status = get_string(fields, "status");
                robot.task = get_string(fields, "task");
                robot.wait = get_int(fields, "wait", 0);
                robot.carrying = get_int(fields, "carrying", 0);
                robot.path = parse_path(get_string(fields, "path"));
                current.robots.push_back(std::move(robot));
                inside_frame = true;
                continue;
            }

            if (line == "endframe") {
                commit_frame();
            }
        }
        commit_frame();

        if (raw_frames_.empty()) {
            gzerr << "[warehouse_replay_bridge] Trace contains no frames: " << trace_file_ << "\n";
            return;
        }
        expand_frames();
        gzlog << "[warehouse_replay_bridge] loaded " << raw_frames_.size()
              << " source frames; expanded to " << frames_.size() << " frames\n";
    }

    void expand_frames() {
        frames_.clear();
        if (raw_frames_.empty()) {
            return;
        }

        const int subdivisions = std::max(1, granularity_);
        const double micro_dt = (frame_duration_ms_ / 1000.0) /
                                static_cast<double>(subdivisions);

        for (std::size_t frame_index = 0; frame_index + 1 < raw_frames_.size(); ++frame_index) {
            const ReplayFrame& a = raw_frames_[frame_index];
            const ReplayFrame& b = raw_frames_[frame_index + 1];
            for (int substep = 0; substep < subdivisions; ++substep) {
                const double alpha = static_cast<double>(substep) /
                                     static_cast<double>(subdivisions);
                ReplayFrame frame = interpolate_frame(a, b, alpha);
                frame.index = frames_.size();
                frame.time = static_cast<double>(frames_.size()) * micro_dt;
                frames_.push_back(std::move(frame));
            }
        }

        ReplayFrame last = raw_frames_.back();
        last.index = frames_.size();
        last.time = static_cast<double>(frames_.size()) * micro_dt;
        frames_.push_back(std::move(last));
    }

    ReplayFrame interpolate_frame(const ReplayFrame& a,
                                  const ReplayFrame& b,
                                  double alpha) const {
        ReplayFrame output;
        output.completed = alpha < 0.5 ? a.completed : b.completed;
        output.unfinished = alpha < 0.5 ? a.unfinished : b.unfinished;
        output.travelled = static_cast<std::uint64_t>(std::llround(
            static_cast<double>(a.travelled) +
            (static_cast<double>(b.travelled) - static_cast<double>(a.travelled)) * alpha));

        std::map<int, const ReplayRobot*> first;
        std::map<int, const ReplayRobot*> second;
        for (const auto& robot : a.robots) first[robot.id] = &robot;
        for (const auto& robot : b.robots) second[robot.id] = &robot;

        std::set<int> ids;
        for (const auto& item : first) ids.insert(item.first);
        for (const auto& item : second) ids.insert(item.first);

        for (const int id : ids) {
            const auto first_it = first.find(id);
            const auto second_it = second.find(id);
            const ReplayRobot* ra = first_it == first.end() ? nullptr : first_it->second;
            const ReplayRobot* rb = second_it == second.end() ? nullptr : second_it->second;
            if (!ra && !rb) continue;

            ReplayRobot robot = ra ? *ra : *rb;
            if (ra && rb) {
                robot.x = ra->x + (rb->x - ra->x) * alpha;
                robot.y = ra->y + (rb->y - ra->y) * alpha;
                robot.battery = ra->battery + (rb->battery - ra->battery) * alpha;
                robot.wait = alpha < 0.5 ? ra->wait : rb->wait;
                robot.carrying = alpha < 0.5 ? ra->carrying : rb->carrying;
                robot.status = alpha < 0.5 ? ra->status : rb->status;
                robot.task = alpha < 0.5 ? ra->task : rb->task;
                robot.path = alpha < 0.5 ? ra->path : rb->path;
            }
            output.robots.push_back(std::move(robot));
        }
        return output;
    }

    void cache_shelves() {
        shelf_boxes_.clear();
        shelf_index_.clear();

        for (int index = 1; index <= 16; ++index) {
            std::ostringstream name;
            name << "shelf_" << std::setw(2) << std::setfill('0') << index;
            const std::string shelf_name = name.str();
            const auto model = world_->ModelByName(shelf_name);
            if (!model) {
                continue;  // World loading may still be resolving this include.
            }

            ShelfBox shelf;
            shelf.name = shelf_name;
            shelf.pose = model->WorldPose();
            shelf_index_[shelf_name] = shelf_boxes_.size();
            shelf_boxes_.push_back(shelf);
        }
    }

    bool ensure_scene_assets() {
        if (scene_assets_initialized_) {
            return true;
        }

        cache_shelves();
        if (shelf_boxes_.size() != expected_shelf_count_) {
            if (!warned_waiting_for_shelves_) {
                gzerr << "[warehouse_replay_bridge] waiting for all rack models before starting replay; found "
                      << shelf_boxes_.size() << " / " << expected_shelf_count_ << "\n";
                warned_waiting_for_shelves_ = true;
            }
            return false;
        }

        // These models are inserted only after every rack has been resolved.
        // This prevents a race where cargo is created at the fallback origin
        // because a shelf model was not yet available during plugin Load().
        insert_shelf_stock();
        insert_route_markers();
        insert_task_cargo();
        scene_assets_initialized_ = true;
        replay_start_sim_time_ = world_->SimTime().Double();
        current_index_ = 0;
        last_sim_time_ = 0.0;

        gzlog << "[warehouse_replay_bridge] scene assets initialized: "
              << shelf_boxes_.size() << " racks, " << tasks_.size()
              << " task cartons and " << marker_budget_.size()
              << " route marker tracks\n";
        return true;
    }

    const ShelfBox* find_shelf(const std::string& name) const {
        const auto found = shelf_index_.find(name);
        if (found == shelf_index_.end() || found->second >= shelf_boxes_.size()) {
            return nullptr;
        }
        return &shelf_boxes_[found->second];
    }

    ignition::math::Pose3d pose_on_shelf(const CargoSlot& slot) const {
        const ShelfBox* shelf = find_shelf(slot.shelf_name);
        if (!shelf) {
            return ignition::math::Pose3d(0.0, 0.0, 0.20, 0.0, 0.0, 0.0);
        }

        // Each shelf board is 0.06 m thick; boxes sit directly on its upper face.
        static const double board_centres[3] = {0.15, 0.63, 1.10};
        constexpr double board_thickness = 0.06;
        constexpr double cargo_height = 0.20;
        const int level = std::clamp(slot.level, 0, 2);
        const double local_z = board_centres[level] + board_thickness * 0.5 + cargo_height * 0.5;

        const ignition::math::Vector3d local_offset(slot.local_x, slot.local_y, local_z);
        const ignition::math::Vector3d world_offset = shelf->pose.Rot().RotateVector(local_offset);
        const ignition::math::Vector3d world_position = shelf->pose.Pos() + world_offset;
        return ignition::math::Pose3d(world_position, shelf->pose.Rot());
    }

    void insert_shelf_stock() {
        if (!world_) return;

        const std::array<std::array<double, 3>, 3> stock_colors{{
            {{0.70, 0.42, 0.20}},
            {{0.82, 0.62, 0.30}},
            {{0.42, 0.55, 0.72}}
        }};
        static const double board_centres[3] = {0.15, 0.63, 1.10};
        constexpr double box_height = 0.22;
        constexpr double box_x = 0.28;
        constexpr double box_y = 0.30;

        for (const auto& shelf : shelf_boxes_) {
            for (int level = 0; level < 3; ++level) {
                // Two visible stock cartons on each level, placed toward the back
                // of the shelf. The task-specific carton occupies the front slot.
                for (int column = 0; column < 2; ++column) {
                    const double local_x = -0.18;
                    const double local_y = column == 0 ? -0.48 : 0.48;
                    const ignition::math::Vector3d local_offset(
                        local_x, local_y,
                        board_centres[level] + 0.03 + box_height * 0.5);
                    const ignition::math::Vector3d world_offset = shelf.pose.Rot().RotateVector(local_offset);
                    const ignition::math::Vector3d world_position = shelf.pose.Pos() + world_offset;
                    const ignition::math::Pose3d pose(world_position, shelf.pose.Rot());

                    const std::string model_name = "stock_" + shelf.name + "_L" +
                        std::to_string(level) + "_C" + std::to_string(column);
                    const auto& color = stock_colors[(level + column) % stock_colors.size()];
                    world_->InsertModelString(make_box_visual_sdf(
                        model_name, pose, box_x, box_y, box_height,
                        color[0], color[1], color[2]));
                }
            }
        }
    }

    void insert_route_markers() {
        if (!world_ || raw_frames_.empty()) return;

        std::map<int, std::size_t> max_path_length;
        for (const auto& frame : raw_frames_) {
            for (const auto& robot : frame.robots) {
                max_path_length[robot.id] = std::max(
                    max_path_length[robot.id], robot.path.size());
            }
        }

        for (const auto& item : max_path_length) {
            const int robot_id = item.first;
            const std::size_t count = std::max<std::size_t>(1, item.second);
            marker_budget_[robot_id] = count;
            const auto color = robot_color(robot_id);
            for (std::size_t i = 0; i < count; ++i) {
                world_->InsertModelString(make_marker_sdf(
                    marker_name(robot_id, i), color[0], color[1], color[2], route_radius_));
            }
        }
    }

    void insert_task_cargo() {
        if (!world_) return;

        for (const auto& item : tasks_) {
            const int task_id = item.first;
            auto slot_it = cargo_slots_.find(task_id);
            if (slot_it == cargo_slots_.end()) {
                gzerr << "[warehouse_replay_bridge] no shelf slot configured for task "
                      << task_id << "; cargo will be hidden at the fallback position\n";
                continue;
            }
            if (!find_shelf(slot_it->second.shelf_name)) {
                gzerr << "[warehouse_replay_bridge] task " << task_id
                      << " refers to missing shelf " << slot_it->second.shelf_name << "\n";
                continue;
            }

            const auto color = robot_color(task_id);
            const auto pose = pose_on_shelf(slot_it->second);
            world_->InsertModelString(make_box_visual_sdf(
                cargo_name(task_id), pose, 0.34, 0.34, 0.20,
                color[0], color[1], color[2]));
            cargo_states_[task_id] = CargoState::AtPickup;
        }
    }

    bool collides_with_shelf(const ignition::math::Vector3d& world_position) const {
        const double inflated = robot_radius_ + safety_margin_;
        for (const auto& shelf : shelf_boxes_) {
            const double dx = world_position.X() - shelf.pose.Pos().X();
            const double dy = world_position.Y() - shelf.pose.Pos().Y();
            const double yaw = shelf.pose.Rot().Yaw();
            const double c = std::cos(yaw);
            const double s = std::sin(yaw);

            // Rotate the point into the rack's local coordinate frame.
            const double local_x = c * dx + s * dy;
            const double local_y = -s * dx + c * dy;
            if (std::abs(local_x) <= shelf.local_half_x + inflated &&
                std::abs(local_y) <= shelf.local_half_y + inflated) {
                return true;
            }
        }
        return false;
    }

    ignition::math::Pose3d interpolate_pose(const ignition::math::Pose3d& a,
                                            const ignition::math::Pose3d& b,
                                            double alpha) const {
        const auto pa = a.Pos();
        const auto pb = b.Pos();
        const double x = pa.X() + (pb.X() - pa.X()) * alpha;
        const double y = pa.Y() + (pb.Y() - pa.Y()) * alpha;
        const double z = pa.Z() + (pb.Z() - pa.Z()) * alpha;
        const double yaw_a = a.Rot().Yaw();
        const double yaw_b = b.Rot().Yaw();
        const double yaw_delta = std::atan2(std::sin(yaw_b - yaw_a),
                                            std::cos(yaw_b - yaw_a));
        const double yaw = yaw_a + yaw_delta * alpha;
        return ignition::math::Pose3d(x, y, z, 0.0, 0.0, yaw);
    }

    ignition::math::Pose3d resolve_collision_swept(const ignition::math::Pose3d& start,
                                                   const ignition::math::Pose3d& target,
                                                   int robot_id) {
        const auto a = start.Pos();
        const auto b = target.Pos();
        const double dx = b.X() - a.X();
        const double dy = b.Y() - a.Y();
        const double distance = std::hypot(dx, dy);

        if (collides_with_shelf(a)) {
            if (warned_collision_robots_.insert(robot_id).second) {
                gzerr << "[warehouse_replay_bridge] robot " << robot_id
                      << " begins a replay update inside the rack clearance envelope; "
                      << "holding position instead of driving through the rack.\n";
            }
            return start;
        }
        if (distance < 1e-8) {
            return collides_with_shelf(b) ? start : target;
        }

        // Check the entire swept segment, not just the destination. This prevents
        // high-speed trace frames from teleporting an AMR through a rack.
        constexpr double sweep_resolution = 0.025;
        const int samples = std::max(1, static_cast<int>(std::ceil(distance / sweep_resolution)));
        double last_safe_alpha = 0.0;
        for (int sample = 1; sample <= samples; ++sample) {
            const double alpha = static_cast<double>(sample) / static_cast<double>(samples);
            const auto candidate = interpolate_pose(start, target, alpha);
            if (!collides_with_shelf(candidate.Pos())) {
                last_safe_alpha = alpha;
                continue;
            }

            // Refine the first collision boundary to sub-centimetre precision.
            double low = last_safe_alpha;
            double high = alpha;
            for (int iteration = 0; iteration < 18; ++iteration) {
                const double middle = 0.5 * (low + high);
                const auto probe = interpolate_pose(start, target, middle);
                if (collides_with_shelf(probe.Pos())) {
                    high = middle;
                } else {
                    low = middle;
                }
            }

            // Leave a small additional gap before the inflated collision boundary.
            const double retreat = std::min(0.02 / distance, low);
            const double safe_alpha = std::max(0.0, low - retreat);
            const auto safe_pose = interpolate_pose(start, target, safe_alpha);
            if (warned_collision_robots_.insert(robot_id).second) {
                gzerr << "[warehouse_replay_bridge] robot " << robot_id
                      << " replay segment intersects a rack; stopping at the first safe point. "
                      << "Check the trace/map alignment if this repeats.\n";
            }
            return safe_pose;
        }
        return target;
    }

    double robot_yaw(const ReplayRobot& robot) const {
        if (robot.path.size() >= 2) {
            return std::atan2(robot.path[1].Y() - robot.path[0].Y(),
                              robot.path[1].X() - robot.path[0].X());
        }
        return 0.0;
    }

    void update_route_markers(const ReplayRobot& robot) {
        const auto budget_it = marker_budget_.find(robot.id);
        if (budget_it == marker_budget_.end()) return;

        for (std::size_t index = 0; index < budget_it->second; ++index) {
            auto marker = world_->ModelByName(marker_name(robot.id, index));
            if (!marker) continue;

            if (index < robot.path.size()) {
                const auto& cell = robot.path[index];
                const auto pose = pose_for_cell(origin_x_, origin_y_, cell_size_,
                                                cell.X(), cell.Y(), route_height_);
                marker->SetWorldPose(pose);
            } else {
                marker->SetWorldPose(ignition::math::Pose3d(9999.0, 9999.0, -9999.0,
                                                            0.0, 0.0, 0.0));
            }
        }
    }

    void update_cargo_models(const ReplayFrame& frame) {
        std::map<int, const ReplayRobot*> robot_by_task;
        std::set<int> currently_carried;

        for (const auto& robot : frame.robots) {
            if (robot.task.empty() || robot.task == "-") {
                continue;
            }
            try {
                const int task_id = std::stoi(robot.task);
                robot_by_task[task_id] = &robot;
                if (robot.carrying != 0) {
                    currently_carried.insert(task_id);
                }
            } catch (...) {
                // A non-numeric task label is ignored by the visual cargo layer.
            }
        }

        for (const auto& item : tasks_) {
            const int task_id = item.first;
            const TaskInfo& task = item.second;
            auto cargo = world_->ModelByName(cargo_name(task_id));
            if (!cargo) continue;

            ignition::math::Pose3d pose;
            const auto active_robot = robot_by_task.find(task_id);
            if (currently_carried.count(task_id) > 0 && active_robot != robot_by_task.end()) {
                const ReplayRobot& robot = *active_robot->second;
                pose = pose_for_cell(origin_x_, origin_y_, cell_size_,
                                     robot.x, robot.y, cargo_robot_height_, robot_yaw(robot));
                if (cargo_states_[task_id] != CargoState::Carried) {
                    gzlog << "[cargo] task " << task_id << " picked by robot " << robot.id << "\n";
                }
                cargo_states_[task_id] = CargoState::Carried;
            } else if (cargo_states_[task_id] == CargoState::Carried) {
                // The task has left the robot and is now at its delivery station.
                pose = pose_for_cell(origin_x_, origin_y_, cell_size_,
                                     task.dropoff.X(), task.dropoff.Y(), 0.16);
                gzlog << "[cargo] task " << task_id << " delivered\n";
                cargo_states_[task_id] = CargoState::AtDropoff;
            } else if (cargo_states_[task_id] == CargoState::AtDropoff) {
                pose = pose_for_cell(origin_x_, origin_y_, cell_size_,
                                     task.dropoff.X(), task.dropoff.Y(), 0.16);
            } else {
                const auto slot_it = cargo_slots_.find(task_id);
                if (slot_it == cargo_slots_.end()) continue;
                pose = pose_on_shelf(slot_it->second);
            }
            cargo->SetWorldPose(pose);
        }
    }

    void apply_frame(const ReplayFrame& frame) {
        if (!world_) return;

        for (const auto& robot : frame.robots) {
            const std::string model_name = model_prefix_ + std::to_string(robot.id);
            auto model = world_->ModelByName(model_name);
            if (model) {
                const auto target = pose_for_cell(origin_x_, origin_y_, cell_size_,
                                                  robot.x, robot.y, 0.14, robot_yaw(robot));
                auto previous = last_pose_by_robot_.find(robot.id);
                const ignition::math::Pose3d start = previous == last_pose_by_robot_.end()
                    ? model->WorldPose() : previous->second;

                const auto safe_pose = resolve_collision_swept(start, target, robot.id);
                model->SetWorldPose(safe_pose);
                model->SetLinearVel(ignition::math::Vector3d::Zero);
                model->SetAngularVel(ignition::math::Vector3d::Zero);
                last_pose_by_robot_[robot.id] = safe_pose;
            }
            update_route_markers(robot);
        }

        update_cargo_models(frame);
    }

    void reset_replay_state() {
        current_index_ = 0;
        last_sim_time_ = 0.0;
        last_pose_by_robot_.clear();
        warned_collision_robots_.clear();
        for (const auto& task : tasks_) {
            cargo_states_[task.first] = CargoState::AtPickup;
        }
    }

    void OnUpdate() {
        if (!world_ || frames_.empty()) return;
        if (!ensure_scene_assets()) return;

        const double sim_time = world_->SimTime().Double();
        if (sim_time + 1e-9 < replay_start_sim_time_) {
            // Gazebo Reset moved simulation time backwards. Replay from frame zero.
            replay_start_sim_time_ = sim_time;
            reset_replay_state();
        }
        const double trace_time = (sim_time - replay_start_sim_time_) * playback_speed_;
        if (trace_time + 1e-9 < last_sim_time_) {
            reset_replay_state();
        }
        last_sim_time_ = trace_time;

        while (current_index_ + 1 < frames_.size() &&
               frames_[current_index_ + 1].time <= trace_time + 1e-9) {
            ++current_index_;
        }
        apply_frame(frames_[current_index_]);
    }

private:
    physics::WorldPtr world_;
    event::ConnectionPtr update_connection_;

    std::string trace_file_{"logs/gazebo_trace.txt"};
    std::string config_file_{"config/fleet.conf"};
    std::string cargo_layout_file_{"config/cargo_layout.conf"};
    std::string model_prefix_{"robot_"};

    double cell_size_{1.0};
    double origin_x_{-10.5};
    double origin_y_{-6.5};
    double playback_speed_{0.25};
    int granularity_{10};
    double frame_duration_ms_{100.0};
    double robot_radius_{0.42};
    double safety_margin_{0.06};
    double cargo_robot_height_{0.64};
    double route_radius_{0.055};
    double route_height_{0.075};

    std::vector<ReplayFrame> raw_frames_;
    std::vector<ReplayFrame> frames_;
    std::map<int, TaskInfo> tasks_;
    std::map<int, CargoSlot> cargo_slots_;
    std::vector<ShelfBox> shelf_boxes_;
    std::map<std::string, std::size_t> shelf_index_;
    std::map<int, std::size_t> marker_budget_;
    std::map<int, CargoState> cargo_states_;
    std::map<int, ignition::math::Pose3d> last_pose_by_robot_;
    std::set<int> warned_collision_robots_;
    static constexpr std::size_t expected_shelf_count_{16};
    bool scene_assets_initialized_{false};
    bool warned_waiting_for_shelves_{false};

    std::size_t current_index_{0};
    double last_sim_time_{0.0};
    double replay_start_sim_time_{0.0};
};

GZ_REGISTER_WORLD_PLUGIN(WarehouseReplayBridge)

}  // namespace gazebo
