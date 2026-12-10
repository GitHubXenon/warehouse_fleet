#pragma once

#include "fleet/runtime/fleet_snapshot.h"

#include <string>

namespace fleet {

class GazeboStateWriter {
public:
    explicit GazeboStateWriter(std::string file_path);

    void write(const FleetSnapshot& snapshot) const;

private:
    std::string file_path_;
};

}  // namespace fleet
