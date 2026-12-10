#pragma once

#include "fleet/runtime/fleet_snapshot.h"

#include <mutex>
#include <string>

namespace fleet {

class GazeboTraceWriter {
public:
    GazeboTraceWriter(std::string file_path, int frame_duration_ms);

    void write(const FleetSnapshot& snapshot) const;

private:
    std::string file_path_;
    int frame_duration_ms_{80};
    mutable bool initialized_{false};
    mutable std::mutex mutex_;

    static std::string encode_path(const std::vector<Position>& path);
    static std::string sanitize_text(std::string value);
};

}  // namespace fleet
