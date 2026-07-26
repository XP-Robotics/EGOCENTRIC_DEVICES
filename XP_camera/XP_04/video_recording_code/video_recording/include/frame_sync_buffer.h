#pragma once

#include <vector>
#include <queue>
#include <mutex>
#include <condition_variable>
#include <cstdint>
#include <atomic>
#include <string>

#include "camera_capture.h"
#include "config.h"

namespace CyberCap {

struct SyncedFrame {
    std::vector<CameraFrame> frames;
    uint64_t sync_timestamp_ns;
    uint64_t max_timestamp_delta_ns;
    int dropped_frames_count;
};

struct SyncStats {
    uint64_t total_synced_frames;
    uint64_t out_of_sync_frames;
    uint64_t total_skipped_frames;
    double average_sync_delay_ms;
    double sync_success_rate;
};

class FrameSyncBuffer {
public:
    FrameSyncBuffer(int num_cameras, const SynchronizationConfig& sync_config);
    ~FrameSyncBuffer();

    void push_frame(int camera_id, const CameraFrame& frame);
    bool get_synced_frames(SyncedFrame& synced);
    void clear();
    SyncStats get_sync_stats() const;

    bool is_enabled() const;

private:
    int num_cameras_;
    SynchronizationConfig sync_config_;
    std::atomic<bool> sync_enabled_;
    uint64_t sync_tolerance_ns_;
    std::vector<std::queue<CameraFrame>> frame_queues_;
    std::mutex mutex_;
    std::condition_variable cv_;
    SyncStats stats_;

    // Fallback tracking - pass frames through if sync keeps failing
    int consecutive_sync_failures_;
    static constexpr int MAX_SYNC_FAILURES_BEFORE_FALLBACK = 200;
    static constexpr int MASTER_CAMERA_ID = 0;  // Camera 0 is always the master for sync

    // First match tracking - once first sync is found, match frames in order
    bool first_match_found_;
    uint64_t frames_processed_;  // Count frames processed while looking for first match

    // Frame drop detection - track last timestamp per camera to detect gaps
    std::vector<uint64_t> last_frame_timestamps_;  // Last timestamp per camera (us)
    uint64_t expected_frame_interval_us_;  // Expected interval based on framerate (e.g., 33333us for 30fps)

    bool are_frames_syncable();
    void release_old_frames();
    void update_stats(const SyncedFrame& synced);
    void update_stats_skipped(int camera_id);
    uint64_t find_sync_timestamp();
    std::vector<int> find_syncable_frames(uint64_t reference_timestamp);
};

}

