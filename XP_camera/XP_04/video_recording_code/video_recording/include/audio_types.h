#pragma once

#include <cstdint>
#include <vector>

namespace CyberCap {

struct AudioChunk {
    uint64_t monotonic_timestamp_ns = 0;
    uint32_t sample_rate = 0;
    uint16_t channels = 0;
    std::vector<uint8_t> data;
};

}  // namespace CyberCap
