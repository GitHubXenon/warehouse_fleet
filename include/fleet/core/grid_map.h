#pragma once

#include "fleet/common/types.h"

#include <string>
#include <vector>

namespace fleet {

class GridMap {
public:
    static GridMap load_from_file(const std::string& file_path);

    bool is_walkable(const Position& position) const noexcept;
    std::vector<Position> neighbors(const Position& position) const;
    int width() const noexcept { return width_; }
    int height() const noexcept { return height_; }
    const std::vector<std::string>& rows() const noexcept { return rows_; }

private:
    explicit GridMap(std::vector<std::string> rows);

    int width_{0};
    int height_{0};
    std::vector<std::string> rows_;
};

}  // namespace fleet
