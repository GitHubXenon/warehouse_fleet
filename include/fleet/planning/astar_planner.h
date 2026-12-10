#pragma once

#include "fleet/planning/best_first_planner.h"

namespace fleet {

class AStarPlanner final : public BestFirstPlanner {
protected:
    double heuristic(const Position& position, const Position& goal) const noexcept override;
};

}  // namespace fleet
