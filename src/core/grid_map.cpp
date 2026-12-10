#include "fleet/core/grid_map.h"

#include <fstream>
#include <stdexcept>

namespace fleet {

GridMap::GridMap(std::vector<std::string> rows) : rows_(std::move(rows)) {
    if (rows_.empty()) {
        throw std::invalid_argument("Warehouse map is empty");
    }
    width_ = static_cast<int>(rows_.front().size());
    height_ = static_cast<int>(rows_.size());
    if (width_ == 0) {
        throw std::invalid_argument("Warehouse map has an empty row");
    }
    for (const auto& row : rows_) {
        if (static_cast<int>(row.size()) != width_) {
            throw std::invalid_argument("Warehouse map rows must have equal width");
        }
        for (const char cell : row) {
            if (cell != '#' && cell != '.') {
                throw std::invalid_argument("Warehouse map supports only '#' and '.' cells");
            }
        }
    }
}

GridMap GridMap::load_from_file(const std::string& file_path) {
    std::ifstream input(file_path);
    if (!input.is_open()) {
        throw std::runtime_error("Unable to open warehouse map: " + file_path);
    }
    std::vector<std::string> rows;
    std::string line;
    while (std::getline(input, line)) {
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        if (!line.empty()) {
            rows.push_back(line);
        }
    }
    return GridMap(std::move(rows));
}

bool GridMap::is_walkable(const Position& position) const noexcept {
    if (position.x < 0 || position.y < 0 || position.x >= width_ || position.y >= height_) {
        return false;
    }
    return rows_[static_cast<std::size_t>(position.y)][static_cast<std::size_t>(position.x)] == '.';
}

std::vector<Position> GridMap::neighbors(const Position& position) const {
    static constexpr int directions[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    std::vector<Position> result;
    result.reserve(4);
    for (const auto& direction : directions) {
        Position candidate{position.x + direction[0], position.y + direction[1]};
        if (is_walkable(candidate)) {
            result.push_back(candidate);
        }
    }
    return result;
}

}  // namespace fleet
