#pragma once

#include "fleet/common/async_logger.h"
#include "fleet/common/thread_pool.h"
#include "fleet/common/types.h"
#include "fleet/core/grid_map.h"
#include "fleet/planning/path_planner.h"
#include "fleet/robot/behavior_controller.h"
#include "fleet/robot/robot_manager.h"
#include "fleet/runtime/fleet_snapshot.h"
#include "fleet/runtime/gazebo_state_writer.h"
#include "fleet/runtime/gazebo_trace_writer.h"
#include "fleet/task/task_allocator.h"
#include "fleet/task/task_manager.h"
#include "fleet/traffic/traffic_manager.h"
#include "fleet/visualization/warehouse_renderer.h"

#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <thread>
#include <unordered_map>

namespace fleet {

class FleetScheduler {
public:
    FleetScheduler(RuntimeConfig config,
                   GridMap map,
                   RobotManager& robot_manager,
                   TaskManager& task_manager,
                   AsyncLogger& logger,
                   std::unique_ptr<IPathPlanner> planner);
    ~FleetScheduler();

    FleetScheduler(const FleetScheduler&) = delete;
    FleetScheduler& operator=(const FleetScheduler&) = delete;

    void start();
    void stop();
    void wait();
    void pause();
    void resume();
    void step_once();
    void set_speed_multiplier(double multiplier);

    bool is_paused() const noexcept { return paused_.load(); }
    bool is_finished() const noexcept { return finished_.load(); }
    double speed_multiplier() const noexcept { return speed_multiplier_.load(); }
    int cycles_executed() const noexcept { return cycles_executed_.load(); }
    FleetSnapshot snapshot() const;

private:
    void run_loop();
    void process_arrivals();
    void render_status(int cycle);
    void publish_snapshot(int cycle,
                          std::unordered_map<RobotId, std::vector<Position>> paths);

    RuntimeConfig config_;
    GridMap map_;
    RobotManager& robot_manager_;
    TaskManager& task_manager_;
    AsyncLogger& logger_;
    TaskAllocator task_allocator_;
    std::unique_ptr<IPathPlanner> planner_;
    ThreadPool planner_pool_;
    BehaviorController behavior_controller_;
    TrafficManager traffic_manager_;
    WarehouseRenderer renderer_;
    GazeboStateWriter gazebo_state_writer_{"logs/gazebo_state.txt"};
    GazeboTraceWriter gazebo_trace_writer_;

    std::atomic<bool> stop_requested_{false};
    std::atomic<bool> paused_{false};
    std::atomic<bool> finished_{false};
    std::atomic<int> cycles_executed_{0};
    std::atomic<double> speed_multiplier_{1.0};
    std::thread scheduler_thread_;

    mutable std::mutex control_mutex_;
    std::condition_variable control_cv_;
    int step_budget_{0};

    mutable std::mutex snapshot_mutex_;
    FleetSnapshot latest_snapshot_;
};

}  // namespace fleet
