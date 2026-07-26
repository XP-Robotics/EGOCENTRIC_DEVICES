#pragma once

#include <string>
#include <unordered_map>

#include "config.h"

namespace CyberCap {

struct McapFileMetadata {
    std::string name;
    std::unordered_map<std::string, std::string> kv;
};

// Build file-level MCAP metadata for the current segment.
// Returns false when strict completeness is required (missing_policy="fail" or
// require_user_profile_before_start=true) and required fields cannot be resolved.
bool build_mcap_file_metadata(const DeviceConfig& config,
                              McapFileMetadata* out,
                              std::string* warn);

}  // namespace CyberCap
