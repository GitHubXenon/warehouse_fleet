#pragma once

#include "fleet/common/types.h"

#include <string>

namespace fleet {

class ConfigLoader {
public:
    static RuntimeConfig load(const std::string& file_path);
};

}  // namespace fleet
