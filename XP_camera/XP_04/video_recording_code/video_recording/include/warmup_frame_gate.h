#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "config.h"

namespace CyberCap {

struct WarmupDecision {
    bool drop = false;
    int remaining = 0;
    bool just_completed = false;
    int target_drop_frames = 0;
};

struct WarmupStats {
    uint64_t total_dropped = 0;
    std::map<int, uint64_t> dropped_per_camera;
};

class WarmupFrameGate {
public:
    void reset(const std::string& session_id,
               const std::vector<int>& camera_ids,
               const WarmupConfig& config);

    WarmupDecision on_frame(int camera_id);
    WarmupStats stats() const;
    int target_drop_frames(int camera_id) const;
    bool enabled() const { return enabled_; }

private:
    struct CameraState {
        int target_drop_frames = 0;
        int remaining = 0;
        uint64_t dropped = 0;
        bool completed = false;
    };

    WarmupConfig config_;
    std::string session_id_;
    bool enabled_ = false;
    std::map<int, CameraState> states_;
};

}
