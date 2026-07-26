#pragma once

#include <cstdint>
#include <unordered_map>
#include <vector>
#include <mutex>
#include <condition_variable>
#include <chrono>

namespace CyberCap {

// Gate the first frame of each camera so their embedded publishTime aligns to camera0.
class PublishTimeFirstFrameAligner {
public:
    enum class Decision {
        DROP,
        PASS
    };

    PublishTimeFirstFrameAligner() = default;

    void reset(const std::vector<int>& camera_ids,
               int master_id,
               uint64_t tolerance_us,
               uint64_t timeout_ms,
               bool enabled,
               bool log_enabled);

    // Blocking: returns DROP to discard this frame, or PASS to continue encoding.
    Decision on_frame(int camera_id, bool embedded_valid, uint64_t embedded_ts_us);

    bool enabled() const;
    bool locked() const;
    bool bypassed() const;

private:
    enum class State {
        DISABLED,
        SEARCH,
        LOCKED,
        BYPASS
    };

    struct CamState {
        bool has_candidate = false;
        bool waiting = false;
        uint64_t token = 0;
        uint64_t ts_us = 0;
        uint64_t decision_token = 0;
        Decision decision = Decision::DROP;
        uint64_t dropped = 0;
    };

    static int64_t signed_diff_us32(uint64_t a, uint64_t b);
    bool is_timed_out(std::chrono::steady_clock::time_point now) const;
    void evaluate_locked();
    void drop_candidate(size_t idx, const char* reason, int64_t diff_us);
    void lock_and_accept();
    bool has_master_candidate() const;
    bool all_non_master_candidates() const;

    mutable std::mutex mutex_;
    std::condition_variable cv_;

    State state_ = State::DISABLED;
    bool enabled_ = false;
    bool log_enabled_ = false;

    int master_id_ = 0;
    size_t master_index_ = 0;
    uint64_t tolerance_us_ = 0;
    uint64_t timeout_ms_ = 0;

    bool start_time_set_ = false;
    std::chrono::steady_clock::time_point start_time_{};

    std::vector<int> camera_ids_;
    std::unordered_map<int, size_t> cam_index_;
    std::vector<CamState> cams_;
};

}  // namespace CyberCap
