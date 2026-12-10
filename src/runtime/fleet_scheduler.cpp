#include "fleet/runtime/fleet_scheduler.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <sstream>
#include <stdexcept>
#include <unordered_set>
#include <utility>

namespace fleet {

FleetScheduler::FleetScheduler(RuntimeConfig config,
                               GridMap map,
                               RobotManager& robot_manager,
                               TaskManager& task_manager,
                               AsyncLogger& logger,
                               std::unique_ptr<IPathPlanner> planner)
    : config_(std::move(config)),
      map_(std::move(map)),
      robot_manager_(robot_manager),
      task_manager_(task_manager),
      logger_(logger),
      task_allocator_(robot_manager_, task_manager_, logger_),
      planner_(std::move(planner)),
      planner_pool_(static_cast<std::size_t>(config_.planner_threads)),
      gazebo_trace_writer_("logs/gazebo_trace.txt", config_.control_period_ms) {
    if (!planner_) {
        throw std::invalid_argument("FleetScheduler requires a path planner");
    }
    publish_snapshot(0, {});
}

FleetScheduler::~FleetScheduler() {
    stop();
    wait();
}

void FleetScheduler::start() {
    if (scheduler_thread_.joinable()) {
        throw std::runtime_error("FleetScheduler is already running");
    }
    stop_requested_.store(false);
    paused_.store(false);
    finished_.store(false);
    {
        std::lock_guard<std::mutex> lock(control_mutex_);
        step_budget_ = 0;
    }
    scheduler_thread_ = std::thread([this] { run_loop(); });
}

void FleetScheduler::stop() {
    stop_requested_.store(true);
    control_cv_.notify_all();
}

void FleetScheduler::wait() {
    if (scheduler_thread_.joinable()) {
        scheduler_thread_.join();
    }
}

void FleetScheduler::pause() {
    if (!finished_.load()) {
        paused_.store(true);
        control_cv_.notify_all();
    }
}

void FleetScheduler::resume() {
    paused_.store(false);
    {
        std::lock_guard<std::mutex> lock(control_mutex_);
        step_budget_ = 0;
    }
    control_cv_.notify_all();
}

void FleetScheduler::step_once() {
    if (paused_.load() && !finished_.load()) {
        {
            std::lock_guard<std::mutex> lock(control_mutex_);
            ++step_budget_;
        }
        control_cv_.notify_all();
    }
}

void FleetScheduler::set_speed_multiplier(double multiplier) {
    if (!std::isfinite(multiplier)) {
        return;
    }
    speed_multiplier_.store(std::clamp(multiplier, 0.25, 4.0));
    control_cv_.notify_all();
}

FleetSnapshot FleetScheduler::snapshot() const {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    FleetSnapshot result = latest_snapshot_;
    result.paused = paused_.load();
    result.finished = finished_.load();
    result.speed_multiplier = speed_multiplier_.load();
    return result;
}

void FleetScheduler::process_arrivals() {
    const auto robots = robot_manager_.snapshot();
    for (const RobotState& robot : robots) {
        if (robot.returning_to_park && !robot.task_id && robot.has_target && robot.position == robot.target) {
            robot_manager_.finish_parking(robot.id);
            logger_.info("Robot " + std::to_string(robot.id) + " returned to its parking position");
            continue;
        }
        if (!robot.task_id || !robot.has_target || robot.position != robot.target) {
            continue;
        }
        const auto task = task_manager_.get_task(*robot.task_id);
        if (!task) {
            logger_.error("Robot " + std::to_string(robot.id) + " references an unknown task");
            continue;
        }
        if (robot.task_phase == TaskPhase::ToPickup) {
            task_manager_.mark_in_progress(task->id);
            robot_manager_.mark_pickup_complete(robot.id, *task);
            logger_.info("Robot " + std::to_string(robot.id) + " picked up task " + std::to_string(task->id));
        } else {
            task_manager_.complete_task(task->id);
            robot_manager_.complete_task(robot.id);
            logger_.info("Robot " + std::to_string(robot.id) + " completed task " + std::to_string(task->id));
        }
    }
}

void FleetScheduler::render_status(int cycle) {
    logger_.info(renderer_.render(map_, robot_manager_.snapshot(), cycle, task_manager_.completed_count()));
}

void FleetScheduler::publish_snapshot(
    int cycle,
    std::unordered_map<RobotId, std::vector<Position>> paths) {
    FleetSnapshot next;
    next.cycle = cycle;
    next.map_width = map_.width();
    next.map_height = map_.height();
    next.map_rows = map_.rows();
    next.planner_threads = config_.planner_threads;
    next.planner_type = config_.planner_type;
    next.paused = paused_.load();
    next.finished = finished_.load();
    next.speed_multiplier = speed_multiplier_.load();

    const auto robot_states = robot_manager_.snapshot();
    next.robots.reserve(robot_states.size());
    for (const RobotState& state : robot_states) {
        RobotTelemetry telemetry;
        telemetry.state = state;
        const auto path_it = paths.find(state.id);
        if (path_it != paths.end()) {
            telemetry.planned_path = path_it->second;
        }
        next.travelled_cells += state.travelled_cells;
        next.robots.push_back(std::move(telemetry));
    }
    std::sort(next.robots.begin(), next.robots.end(), [](const RobotTelemetry& a, const RobotTelemetry& b) {
        return a.state.id < b.state.id;
    });

    next.tasks = task_manager_.snapshot();
    next.completed_tasks = task_manager_.completed_count();
    next.unfinished_tasks = task_manager_.unfinished_count();
    next.pending_tasks = task_manager_.pending_count();

    // Publish a self-contained, cycle-consistent snapshot for the dashboard thread.
    {
        std::lock_guard<std::mutex> lock(snapshot_mutex_);
        latest_snapshot_ = next;
    }
    gazebo_state_writer_.write(next);
    gazebo_trace_writer_.write(next);
}

void FleetScheduler::run_loop() {
    logger_.info("Fleet scheduler started; planner=" + config_.planner_type +
                 ", planner_workers=" + std::to_string(planner_pool_.size()));

    for (int cycle = 1; cycle <= config_.max_cycles && !stop_requested_.load(); ++cycle) {
        {
            std::unique_lock<std::mutex> lock(control_mutex_);
            control_cv_.wait(lock, [this] {
                return stop_requested_.load() || !paused_.load() || step_budget_ > 0;
            });
            if (stop_requested_.load()) {
                break;
            }
            if (paused_.load() && step_budget_ > 0) {
                --step_budget_;
            }
        }

        task_allocator_.allocate_pending_tasks();
        process_arrivals();

        const auto robot_snapshot = robot_manager_.snapshot();
        std::unordered_set<Position, PositionHash> occupied_cells;
        for (const RobotState& robot : robot_snapshot) {
            occupied_cells.insert(robot.position);
        }

        struct PendingPlan {
            RobotId robot_id;
            std::future<PathResult> future;
        };
        std::vector<PendingPlan> pending_plans;
        std::vector<RobotId> robots_with_work;
        pending_plans.reserve(robot_snapshot.size());
        robots_with_work.reserve(robot_snapshot.size());

        for (const RobotState& robot : robot_snapshot) {
            if ((!robot.task_id && !robot.returning_to_park) || !robot.has_target ||
                robot.position == robot.target || robot.status == RobotStatus::Faulted) {
                continue;
            }
            robots_with_work.push_back(robot.id);
            auto robot_occupied = occupied_cells;
            robot_occupied.erase(robot.position);
            pending_plans.push_back(PendingPlan{
                robot.id,
                planner_pool_.submit([this, start = robot.position, goal = robot.target,
                                      occupied = std::move(robot_occupied)]() {
                    return planner_->find_path(map_, start, goal, occupied);
                })});
        }

        std::unordered_map<RobotId, Position> proposed_moves;
        std::unordered_map<RobotId, std::vector<Position>> planned_paths;
        for (auto& pending : pending_plans) {
            try {
                const PathResult path = pending.future.get();
                const auto state = robot_manager_.get_robot(pending.robot_id);
                if (!state) {
                    continue;
                }
                if (path.reachable) {
                    planned_paths.emplace(pending.robot_id, path.path);
                }
                const RobotIntent intent = behavior_controller_.decide(*state, path);
                if (intent.next_position) {
                    proposed_moves.emplace(intent.robot_id, *intent.next_position);
                } else if (!path.reachable) {
                    logger_.warn("No route found for robot " + std::to_string(pending.robot_id));
                }
            } catch (const std::exception& exception) {
                logger_.error("Path planning failed for robot " + std::to_string(pending.robot_id) + ": " + exception.what());
            }
        }

        const auto approved_moves = traffic_manager_.resolve_moves(robot_snapshot, proposed_moves, map_);
        robot_manager_.apply_tick(approved_moves, robots_with_work, config_.movement_battery_cost);

        // Paths are computed from the pre-tick positions. Drop the segment just traversed
        // so the dashboard route begins at each robot's current cell.
        for (auto& entry : planned_paths) {
            const auto move_it = approved_moves.find(entry.first);
            if (move_it != approved_moves.end() && entry.second.size() > 1 &&
                entry.second[1] == move_it->second) {
                entry.second.erase(entry.second.begin());
            }
        }

        process_arrivals();
        cycles_executed_.store(cycle);
        publish_snapshot(cycle, std::move(planned_paths));

        if (cycle == 1 || cycle % config_.render_interval == 0) {
            render_status(cycle);
        }

        if (task_manager_.unfinished_count() == 0 && robot_manager_.active_robot_count() == 0) {
            break;
        }

        const double speed = std::max(0.25, speed_multiplier_.load());
        const auto delay = std::chrono::milliseconds(
            std::max(1, static_cast<int>(std::round(config_.control_period_ms / speed))));
        std::unique_lock<std::mutex> lock(control_mutex_);
        control_cv_.wait_for(lock, delay, [this] {
            return stop_requested_.load() || paused_.load();
        });
    }

    const std::size_t completed = task_manager_.completed_count();
    const std::size_t unfinished = task_manager_.unfinished_count();
    std::ostringstream summary;
    summary << "Fleet scheduler stopped after " << cycles_executed_.load()
            << " cycles; completed_tasks=" << completed
            << ", unfinished_tasks=" << unfinished
            << ", travelled_cells=";
    std::uint64_t travelled = 0;
    for (const RobotState& robot : robot_manager_.snapshot()) {
        travelled += robot.travelled_cells;
    }
    summary << travelled;
    logger_.info(summary.str());
    render_status(cycles_executed_.load());
    finished_.store(true);
    control_cv_.notify_all();
}

}  // namespace fleet
