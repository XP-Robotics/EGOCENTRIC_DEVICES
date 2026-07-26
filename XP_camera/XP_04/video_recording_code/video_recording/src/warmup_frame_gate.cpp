#include "warmup_frame_gate.h"

#include <algorithm>

namespace CyberCap {

void WarmupFrameGate::reset(const std::string& session_id,
                            const std::vector<int>& camera_ids,
                            const WarmupConfig& config) {
    config_ = config;
    session_id_ = session_id;
    enabled_ = config_.enabled;
    states_.clear();

    for (int camera_id : camera_ids) {
        CameraState state;
        int target = config_.drop_frames;
        auto it = config_.per_camera_drop_frames.find(camera_id);
        if (it != config_.per_camera_drop_frames.end()) {
            target = it->second;
        }
        target = std::max(0, target);
        if (!enabled_) {
            target = 0;
        }
        state.target_drop_frames = target;
        state.remaining = target;
        states_.emplace(camera_id, state);
    }
}

WarmupDecision WarmupFrameGate::on_frame(int camera_id) {
    WarmupDecision decision;
    auto it = states_.find(camera_id);
    if (it == states_.end()) {
        return decision;
    }

    CameraState& state = it->second;
    decision.target_drop_frames = state.target_drop_frames;

    if (!enabled_ || state.remaining <= 0) {
        decision.drop = false;
        decision.remaining = state.remaining;
        return decision;
    }

    state.remaining -= 1;
    state.dropped += 1;
    decision.drop = true;
    decision.remaining = state.remaining;
    if (state.remaining == 0 && !state.completed) {
        state.completed = true;
        decision.just_completed = true;
    }

    return decision;
}

WarmupStats WarmupFrameGate::stats() const {
    WarmupStats stats;
    for (const auto& entry : states_) {
        stats.dropped_per_camera[entry.first] = entry.second.dropped;
        stats.total_dropped += entry.second.dropped;
    }
    return stats;
}

int WarmupFrameGate::target_drop_frames(int camera_id) const {
    auto it = states_.find(camera_id);
    if (it == states_.end()) {
        return 0;
    }
    return it->second.target_drop_frames;
}

}
