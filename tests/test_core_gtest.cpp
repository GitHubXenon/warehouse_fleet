#include "fleet/common/concurrent_queue.h"
#include "fleet/common/thread_pool.h"
#include "fleet/core/grid_map.h"
#include "fleet/planning/astar_planner.h"
#include "fleet/planning/dijkstra_planner.h"
#include "fleet/planning/path_planner_factory.h"
#include "fleet/traffic/traffic_manager.h"

#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <string>
#include <unordered_map>

namespace {

fleet::GridMap load_map() {
    const std::string map_path = std::string(WAREHOUSE_SOURCE_DIR) + "/maps/warehouse.map";
    return fleet::GridMap::load_from_file(map_path);
}

TEST(PathPlanningTest, AStarAndDijkstraReturnValidShortestPaths) {
    const auto map = load_map();
    fleet::AStarPlanner astar;
    fleet::DijkstraPlanner dijkstra;

    const auto astar_result = astar.find_path(map, {1, 1}, {17, 1});
    const auto dijkstra_result = dijkstra.find_path(map, {1, 1}, {17, 1});

    ASSERT_TRUE(astar_result.reachable);
    ASSERT_TRUE(dijkstra_result.reachable);
    ASSERT_GE(astar_result.path.size(), 2U);
    EXPECT_EQ(astar_result.path.front(), (fleet::Position{1, 1}));
    EXPECT_EQ(astar_result.path.back(), (fleet::Position{17, 1}));
    EXPECT_NEAR(astar_result.total_cost, dijkstra_result.total_cost, 1e-9);

    for (std::size_t index = 1; index < astar_result.path.size(); ++index) {
        EXPECT_TRUE(map.is_walkable(astar_result.path[index]));
        EXPECT_EQ(fleet::manhattan_distance(astar_result.path[index - 1], astar_result.path[index]), 1);
    }
}

TEST(PathPlanningTest, FactoryCreatesConfiguredStrategy) {
    const auto map = load_map();
    auto planner = fleet::PathPlannerFactory::create("astar");
    EXPECT_TRUE(planner->find_path(map, {1, 1}, {17, 1}).reachable);
    EXPECT_THROW(fleet::PathPlannerFactory::create("unknown"), std::invalid_argument);
}

TEST(TrafficManagerTest, ResolvesTwoRobotsRequestingTheSameCell) {
    const auto map = load_map();
    fleet::TrafficManager traffic;
    fleet::RobotState first;
    first.id = 1;
    // Use the clear aisle row. The newer dense-rack map blocks cell (3, 1).
    first.position = {1, 3};
    fleet::RobotState second;
    second.id = 2;
    second.position = {3, 3};

    const fleet::Position shared_target{2, 3};
    ASSERT_TRUE(map.is_walkable(first.position));
    ASSERT_TRUE(map.is_walkable(second.position));
    ASSERT_TRUE(map.is_walkable(shared_target));

    const std::unordered_map<fleet::RobotId, fleet::Position> proposals{{1, shared_target}, {2, shared_target}};
    const auto approved = traffic.resolve_moves({first, second}, proposals, map);
    EXPECT_EQ(approved.size(), 1U);
}

TEST(TrafficManagerTest, RejectsHeadOnSwapAndAllowsConvoyMotion) {
    const auto map = load_map();
    fleet::TrafficManager traffic;
    fleet::RobotState first;
    first.id = 1;
    // All three cells are on the unobstructed aisle row in the revised map.
    first.position = {1, 3};
    fleet::RobotState second;
    second.id = 2;
    second.position = {2, 3};

    const fleet::Position third_cell{3, 3};
    ASSERT_TRUE(map.is_walkable(first.position));
    ASSERT_TRUE(map.is_walkable(second.position));
    ASSERT_TRUE(map.is_walkable(third_cell));

    const auto swap = traffic.resolve_moves(
        {first, second}, {{1, {2, 3}}, {2, {1, 3}}}, map);
    EXPECT_TRUE(swap.empty());

    const auto convoy = traffic.resolve_moves(
        {first, second}, {{1, {2, 3}}, {2, third_cell}}, map);
    EXPECT_EQ(convoy.size(), 2U);
}

TEST(ConcurrencyTest, ConcurrentQueueAndThreadPoolExchangeResults) {
    fleet::ConcurrentQueue<int> queue;
    queue.push(42);
    int value = 0;
    ASSERT_TRUE(queue.wait_pop(value));
    EXPECT_EQ(value, 42);
    queue.close();
    EXPECT_FALSE(queue.wait_pop(value));

    fleet::ThreadPool pool(2);
    auto first = pool.submit([] { return 20; });
    auto second = pool.submit([] { return 22; });
    EXPECT_EQ(first.get() + second.get(), 42);
}

}  // namespace
