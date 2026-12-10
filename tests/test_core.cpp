#include "fleet/common/concurrent_queue.h"
#include "fleet/common/thread_pool.h"
#include "fleet/core/grid_map.h"
#include "fleet/planning/astar_planner.h"
#include "fleet/planning/dijkstra_planner.h"
#include "fleet/planning/path_planner_factory.h"
#include "fleet/traffic/traffic_manager.h"

#include <cstdlib>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <unordered_map>

namespace {

void require(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void test_astar_finds_valid_path(const fleet::GridMap& map) {
    fleet::AStarPlanner planner;
    const auto result = planner.find_path(map, {1, 1}, {17, 1});
    require(result.reachable, "A* should find a route between connected floor cells");
    require(result.path.size() >= 2, "A* path should contain start and goal");
    require(result.path.front() == fleet::Position{1, 1}, "A* path should start at the requested cell");
    require(result.path.back() == fleet::Position{17, 1}, "A* path should end at the requested cell");
    for (std::size_t index = 1; index < result.path.size(); ++index) {
        require(map.is_walkable(result.path[index]), "A* path must not cross an obstacle");
        require(fleet::manhattan_distance(result.path[index - 1], result.path[index]) == 1,
                "A* path must use four-connected motion");
    }
    fleet::DijkstraPlanner dijkstra;
    const auto baseline = dijkstra.find_path(map, {1, 1}, {17, 1});
    require(baseline.reachable, "Dijkstra should find a route on a connected map");
    require(std::abs(result.total_cost - baseline.total_cost) < 1e-9,
            "A* and Dijkstra should agree on the shortest route cost with no occupied cells");
    auto selected = fleet::PathPlannerFactory::create("astar");
    require(selected->find_path(map, {1, 1}, {17, 1}).reachable,
            "Planner factory should construct the configured strategy");
}

void test_traffic_manager_resolves_destination_conflicts(const fleet::GridMap& map) {
    fleet::TrafficManager traffic;
    fleet::RobotState first;
    first.id = 1;
    first.position = {1, 3};
    fleet::RobotState second;
    second.id = 2;
    second.position = {3, 3};
    const std::vector<fleet::RobotState> robots{first, second};
    const std::unordered_map<fleet::RobotId, fleet::Position> proposals{
        {1, {2, 3}}, {2, {2, 3}}};
    const auto approved = traffic.resolve_moves(robots, proposals, map);
    require(approved.size() == 1, "Only one robot may reserve a destination in a control cycle");
}

void test_traffic_manager_blocks_head_on_swap(const fleet::GridMap& map) {
    fleet::TrafficManager traffic;
    fleet::RobotState first;
    first.id = 1;
    first.position = {1, 3};
    fleet::RobotState second;
    second.id = 2;
    second.position = {2, 3};
    const std::vector<fleet::RobotState> robots{first, second};
    const std::unordered_map<fleet::RobotId, fleet::Position> proposals{
        {1, {2, 3}}, {2, {1, 3}}};
    const auto approved = traffic.resolve_moves(robots, proposals, map);
    require(approved.empty(), "Head-on edge swaps must be rejected");
}

void test_traffic_manager_allows_convoy_motion(const fleet::GridMap& map) {
    fleet::TrafficManager traffic;
    fleet::RobotState first;
    first.id = 1;
    first.position = {1, 3};
    fleet::RobotState second;
    second.id = 2;
    second.position = {2, 3};
    const std::vector<fleet::RobotState> robots{first, second};
    const std::unordered_map<fleet::RobotId, fleet::Position> proposals{
        {1, {2, 3}}, {2, {3, 3}}};
    const auto approved = traffic.resolve_moves(robots, proposals, map);
    require(approved.size() == 2, "A convoy may advance when the leading robot vacates its cell");
}

void test_concurrent_queue() {
    fleet::ConcurrentQueue<int> queue;
    queue.push(42);
    int value = 0;
    require(queue.wait_pop(value), "Queue should return an item that was pushed");
    require(value == 42, "Queue should preserve the pushed value");
    queue.close();
    require(!queue.wait_pop(value), "Closed empty queue should return false");
}

void test_thread_pool() {
    fleet::ThreadPool pool(2);
    auto first = pool.submit([] { return 20; });
    auto second = pool.submit([] { return 22; });
    require(first.get() + second.get() == 42, "Thread pool should execute submitted work");
}

}  // namespace

int main() {
    try {
        const std::string map_path = std::string(WAREHOUSE_SOURCE_DIR) + "/maps/warehouse.map";
        const auto map = fleet::GridMap::load_from_file(map_path);
        test_astar_finds_valid_path(map);
        test_traffic_manager_resolves_destination_conflicts(map);
        test_traffic_manager_blocks_head_on_swap(map);
        test_traffic_manager_allows_convoy_motion(map);
        test_concurrent_queue();
        test_thread_pool();
        std::cout << "All fleet core tests passed.\n";
        return EXIT_SUCCESS;
    } catch (const std::exception& exception) {
        std::cerr << "Test failure: " << exception.what() << '\n';
        return EXIT_FAILURE;
    }
}
