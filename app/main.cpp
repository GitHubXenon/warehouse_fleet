#include "fleet/common/async_logger.h"
#include "fleet/core/grid_map.h"
#include "fleet/robot/robot_manager.h"
#include "fleet/runtime/config_loader.h"
#include "fleet/runtime/dashboard_server.h"
#include "fleet/runtime/fleet_scheduler.h"
#include "fleet/planning/path_planner_factory.h"
#include "fleet/task/task_manager.h"

#include <csignal>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <set>
#include <sstream>
#include <thread>
#include <chrono>

#ifndef WAREHOUSE_UI_FILE
#define WAREHOUSE_UI_FILE "ui/index.html"
#endif

namespace {

volatile std::sig_atomic_t interrupt_requested = 0;

void handle_signal(int) {
    interrupt_requested = 1;
}

void validate_configuration(const fleet::RuntimeConfig& config, const fleet::GridMap& map) {
    std::set<fleet::RobotId> robot_ids;
    std::set<fleet::TaskId> task_ids;
    std::set<fleet::Position> start_positions;

    for (const auto& robot : config.robots) {
        if (!robot_ids.insert(robot.id).second) {
            throw std::runtime_error("Robot identifiers must be unique");
        }
        if (!map.is_walkable(robot.start)) {
            throw std::runtime_error("Robot " + std::to_string(robot.id) + " has an invalid start position");
        }
        if (!start_positions.insert(robot.start).second) {
            throw std::runtime_error("Multiple robots share the same initial position");
        }
        if (robot.initial_battery < 0.0 || robot.initial_battery > 100.0) {
            throw std::runtime_error("Robot battery must be within [0, 100]");
        }
    }

    for (const auto& task : config.tasks) {
        if (!task_ids.insert(task.id).second) {
            throw std::runtime_error("Task identifiers must be unique");
        }
        if (!map.is_walkable(task.pickup)) {
            throw std::runtime_error(
                "Task " + std::to_string(task.id) + " pickup cell (" +
                std::to_string(task.pickup.x) + "," + std::to_string(task.pickup.y) +
                ") is blocked or outside the map");
        }
        if (!map.is_walkable(task.dropoff)) {
            throw std::runtime_error(
                "Task " + std::to_string(task.id) + " dropoff cell (" +
                std::to_string(task.dropoff.x) + "," + std::to_string(task.dropoff.y) +
                ") is blocked or outside the map");
        }
        if (task.priority < 0) {
            throw std::runtime_error("Task priority cannot be negative");
        }
    }
}

unsigned short parse_port(int argc, char** argv, bool headless) {
    if (headless || argc < 3) return 8765;
    const int port = std::stoi(argv[2]);
    if (port < 1024 || port > 65535) {
        throw std::runtime_error("Dashboard port must be between 1024 and 65535");
    }
    return static_cast<unsigned short>(port);
}

void try_open_browser(unsigned short port) {
    if (std::getenv("DISPLAY") == nullptr && std::getenv("WAYLAND_DISPLAY") == nullptr) {
        return;  // Headless Linux: print the URL and let the operator open it elsewhere.
    }
    const std::string command = "xdg-open http://127.0.0.1:" + std::to_string(port) +
                                " >/dev/null 2>&1 &";
    (void)std::system(command.c_str());
}

}  // namespace

int main(int argc, char** argv) {
    const std::string config_path = argc > 1 ? argv[1] : "config/fleet.conf";
    try {
        std::signal(SIGINT, handle_signal);
        std::signal(SIGTERM, handle_signal);
        const bool headless = argc > 2 && std::string(argv[2]) == "--headless";
        const unsigned short dashboard_port = parse_port(argc, argv, headless);

        fleet::RuntimeConfig config = fleet::ConfigLoader::load(config_path);
        fleet::GridMap map = fleet::GridMap::load_from_file(config.map_file);
        validate_configuration(config, map);

        fleet::AsyncLogger logger(config.log_file);
        fleet::RobotManager robot_manager;
        fleet::TaskManager task_manager;

        for (const auto& robot : config.robots) {
            robot_manager.add_robot(robot);
        }
        for (const auto& task : config.tasks) {
            task_manager.add_task(task);
        }

        std::ostringstream startup;
        startup << "Warehouse Fleet Management System started"
                << " | map=" << map.width() << 'x' << map.height()
                << " | robots=" << config.robots.size()
                << " | tasks=" << config.tasks.size()
                << " | planner=" << config.planner_type
                << " | planner_threads=" << config.planner_threads;
        logger.info(startup.str());

        auto planner = fleet::PathPlannerFactory::create(config.planner_type);
        fleet::FleetScheduler scheduler(config, map, robot_manager, task_manager, logger, std::move(planner));
        if (headless) {
            // CTest and server-only environments can run the scheduler without a browser.
            scheduler.start();
            scheduler.wait();
        } else {
            fleet::DashboardServer dashboard(scheduler, WAREHOUSE_UI_FILE);
            std::string dashboard_error;
            if (!dashboard.start(dashboard_port, dashboard_error)) {
                throw std::runtime_error(dashboard_error);
            }

            scheduler.start();
            const std::string dashboard_url = "http://127.0.0.1:" + std::to_string(dashboard.port());
            std::cout << "\nWarehouse Fleet Operations is available at:\n  " << dashboard_url
                      << "\nPress Ctrl+C here or use 'End session' in the dashboard to stop.\n\n";
            try_open_browser(dashboard.port());

            // Keep telemetry available after the transport queue completes so the
            // operator can inspect the final facility state before ending the session.
            while (dashboard.is_running() && interrupt_requested == 0) {
                std::this_thread::sleep_for(std::chrono::milliseconds(150));
            }
            dashboard.stop();
            scheduler.stop();
            scheduler.wait();
        }

        const auto final_snapshot = scheduler.snapshot();
        logger.info("Final report: completed_tasks=" + std::to_string(final_snapshot.completed_tasks) +
                    ", unfinished_tasks=" + std::to_string(final_snapshot.unfinished_tasks) +
                    ", travelled_cells=" + std::to_string(final_snapshot.travelled_cells));
        logger.flush();

        return final_snapshot.unfinished_tasks == 0 ? 0 : 2;
    } catch (const std::exception& exception) {
        std::cerr << "Fatal: " << exception.what() << '\n';
        return 1;
    }
}
