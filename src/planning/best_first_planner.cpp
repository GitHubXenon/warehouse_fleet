#include "fleet/planning/best_first_planner.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace fleet {
namespace {

struct OpenNode {
    Position position;
    double g{0.0};
    double f{0.0};
};

struct OpenNodeCompare {
    bool operator()(const OpenNode& lhs, const OpenNode& rhs) const noexcept {
        if (std::abs(lhs.f - rhs.f) > 1e-9) {
            return lhs.f > rhs.f;
        }
        return lhs.g < rhs.g;
    }
};

int linear_index(const Position& position, int width) {
    return position.y * width + position.x;
}

}  // namespace

PathResult BestFirstPlanner::find_path(
    const GridMap& map,
    const Position& start,
    const Position& goal,
    const std::unordered_set<Position, PositionHash>& occupied_cells) const {
    PathResult result;
    if (!map.is_walkable(start) || !map.is_walkable(goal)) {
        return result;
    }
    if (start == goal) {
        result.path.push_back(start);
        result.reachable = true;
        return result;
    }

    const int cell_count = map.width() * map.height();
    const double infinity = std::numeric_limits<double>::infinity();
    std::vector<double> g_score(static_cast<std::size_t>(cell_count), infinity);
    std::vector<int> parent(static_cast<std::size_t>(cell_count), -1);
    std::priority_queue<OpenNode, std::vector<OpenNode>, OpenNodeCompare> open;

    const int start_index = linear_index(start, map.width());
    const int goal_index = linear_index(goal, map.width());
    g_score[static_cast<std::size_t>(start_index)] = 0.0;
    open.push(OpenNode{start, 0.0, heuristic(start, goal)});

    bool found = false;
    while (!open.empty()) {
        const OpenNode current = open.top();
        open.pop();
        const int current_index = linear_index(current.position, map.width());
        if (current.g > g_score[static_cast<std::size_t>(current_index)] + 1e-9) {
            continue;
        }
        if (current_index == goal_index) {
            found = true;
            break;
        }

        for (const Position& next : map.neighbors(current.position)) {
            double step_cost = 1.0;
            if (occupied_cells.find(next) != occupied_cells.end() && next != goal) {
                // Occupied cells remain traversable in the route estimate, but are strongly discouraged.
                step_cost += 8.0;
            }
            const int next_index = linear_index(next, map.width());
            const double tentative_g = current.g + step_cost;
            if (tentative_g + 1e-9 < g_score[static_cast<std::size_t>(next_index)]) {
                g_score[static_cast<std::size_t>(next_index)] = tentative_g;
                parent[static_cast<std::size_t>(next_index)] = current_index;
                open.push(OpenNode{next, tentative_g, tentative_g + heuristic(next, goal)});
            }
        }
    }

    if (!found) {
        return result;
    }

    std::vector<Position> reversed_path;
    int current_index = goal_index;
    while (current_index != -1) {
        const int x = current_index % map.width();
        const int y = current_index / map.width();
        reversed_path.push_back(Position{x, y});
        if (current_index == start_index) {
            break;
        }
        current_index = parent[static_cast<std::size_t>(current_index)];
    }
    if (reversed_path.empty() || reversed_path.back() != start) {
        return result;
    }
    std::reverse(reversed_path.begin(), reversed_path.end());
    result.path = std::move(reversed_path);
    result.total_cost = g_score[static_cast<std::size_t>(goal_index)];
    result.reachable = true;
    return result;
}

}  // namespace fleet
