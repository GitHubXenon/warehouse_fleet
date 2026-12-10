#include "fleet/traffic/traffic_manager.h"

#include <algorithm>
#include <unordered_set>

namespace fleet {
namespace {

struct Candidate {
    RobotId id{0};
    Position from;
    Position to;
    int wait_cycles{0};
};

bool adjacent(const Position& a, const Position& b) {
    return manhattan_distance(a, b) == 1;
}

}  // namespace

std::unordered_map<RobotId, Position> TrafficManager::resolve_moves(
    const std::vector<RobotState>& robots,
    const std::unordered_map<RobotId, Position>& proposed_moves,
    const GridMap& map) {
    std::unordered_map<RobotId, RobotState> robot_by_id;
    std::unordered_map<Position, RobotId, PositionHash> occupant_by_cell;
    std::vector<RobotId> robot_order;
    robot_by_id.reserve(robots.size());
    occupant_by_cell.reserve(robots.size());

    for (const RobotState& robot : robots) {
        robot_by_id.emplace(robot.id, robot);
        occupant_by_cell.emplace(robot.position, robot.id);
        robot_order.push_back(robot.id);
    }
    std::sort(robot_order.begin(), robot_order.end());
    if (!robot_order.empty()) {
        const std::size_t offset = round_robin_cursor_ % robot_order.size();
        std::rotate(robot_order.begin(), robot_order.begin() + static_cast<std::ptrdiff_t>(offset), robot_order.end());
        ++round_robin_cursor_;
    }
    std::unordered_map<RobotId, std::size_t> tie_rank;
    for (std::size_t index = 0; index < robot_order.size(); ++index) {
        tie_rank[robot_order[index]] = index;
    }

    std::vector<Candidate> candidates;
    for (const auto& proposal : proposed_moves) {
        const auto robot_it = robot_by_id.find(proposal.first);
        if (robot_it == robot_by_id.end()) {
            continue;
        }
        const RobotState& robot = robot_it->second;
        if (proposal.second == robot.position || !map.is_walkable(proposal.second) ||
            !adjacent(robot.position, proposal.second)) {
            continue;
        }
        candidates.push_back(Candidate{robot.id, robot.position, proposal.second, robot.wait_cycles});
    }

    std::sort(candidates.begin(), candidates.end(), [&tie_rank](const Candidate& lhs, const Candidate& rhs) {
        if (lhs.wait_cycles != rhs.wait_cycles) {
            return lhs.wait_cycles > rhs.wait_cycles;
        }
        return tie_rank[lhs.id] < tie_rank[rhs.id];
    });

    // Reserve each destination for at most one robot in this control cycle.
    std::unordered_map<RobotId, Candidate> accepted;
    std::unordered_set<Position, PositionHash> reserved_destinations;
    for (const Candidate& candidate : candidates) {
        if (reserved_destinations.insert(candidate.to).second) {
            accepted.emplace(candidate.id, candidate);
        }
    }

    // Head-on edge swaps are prohibited even though both destination cells are distinct.
    std::vector<RobotId> swap_conflicts;
    for (const auto& entry : accepted) {
        const Candidate& candidate = entry.second;
        const auto occupant_it = occupant_by_cell.find(candidate.to);
        if (occupant_it == occupant_by_cell.end() || occupant_it->second == candidate.id) {
            continue;
        }
        const auto other_it = accepted.find(occupant_it->second);
        if (other_it != accepted.end() && other_it->second.to == candidate.from) {
            swap_conflicts.push_back(candidate.id);
            swap_conflicts.push_back(occupant_it->second);
        }
    }
    for (const RobotId id : swap_conflicts) {
        accepted.erase(id);
    }

    // A robot may enter an occupied cell only when its current occupant also has
    // an accepted move. Repeating this check propagates a rejected move through a convoy.
    bool changed = true;
    while (changed) {
        changed = false;
        std::vector<RobotId> blocked;
        for (const auto& entry : accepted) {
            const Candidate& candidate = entry.second;
            const auto occupant_it = occupant_by_cell.find(candidate.to);
            if (occupant_it == occupant_by_cell.end() || occupant_it->second == candidate.id) {
                continue;
            }
            const auto occupant_move = accepted.find(occupant_it->second);
            if (occupant_move == accepted.end() || occupant_move->second.to == candidate.to) {
                blocked.push_back(candidate.id);
            }
        }
        for (const RobotId id : blocked) {
            changed = accepted.erase(id) > 0 || changed;
        }
    }

    std::unordered_map<RobotId, Position> approved;
    approved.reserve(accepted.size());
    for (const auto& entry : accepted) {
        approved.emplace(entry.first, entry.second.to);
    }
    return approved;
}

}  // namespace fleet
