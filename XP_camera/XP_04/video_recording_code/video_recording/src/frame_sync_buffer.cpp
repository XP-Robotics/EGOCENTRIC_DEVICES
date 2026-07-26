#include "frame_sync_buffer.h"
#include "logging.h"

namespace CyberCap {

FrameSyncBuffer::FrameSyncBuffer(int num_cameras, const SynchronizationConfig& sync_config)
    : num_cameras_(num_cameras), sync_config_(sync_config) {
    sync_enabled_ = sync_config.enabled;
    sync_tolerance_ns_ = sync_config.tolerance_ms * 1000000ULL;  // Convert ms to ns
    frame_queues_.resize(num_cameras);

    stats_ = {0, 0, 0, 0.0, 0.0};
    consecutive_sync_failures_ = 0;
    first_match_found_ = false;
    frames_processed_ = 0;

    // Frame drop detection - default to 30fps (33333us interval)
    // TODO: Make configurable based on camera framerate
    expected_frame_interval_us_ = 33333;  // 30fps
    last_frame_timestamps_.resize(num_cameras, 0);

    std::string sync_mode_str;
    switch (sync_config.mode) {
        case SYNC_MODE_DISABLED:
            sync_mode_str = "disabled";
            sync_enabled_ = false;
            break;
        case SYNC_MODE_LOOSE:
            sync_mode_str = "loose (V4L2 timestamps)";
            break;
        case SYNC_MODE_TIGHT:
            sync_mode_str = "tight (embedded timestamps)";
            break;
    }

    LOG_INFO("FrameSyncBuffer initialized: " + std::to_string(num_cameras) + " cameras, " +
             "sync=" + (sync_enabled_ ? "enabled" : "disabled") + ", " +
             "mode=" + sync_mode_str + ", " +
             "tolerance=" + std::to_string(sync_config.tolerance_ms) + "ms");
}

FrameSyncBuffer::~FrameSyncBuffer() {
}

void FrameSyncBuffer::push_frame(int camera_id, const CameraFrame& frame) {
    std::lock_guard<std::mutex> lock(mutex_);
    frame_queues_[camera_id].push(frame);

    // Check if queues are getting too full (memory pressure)
    size_t total_frames = 0;
    for (const auto& queue : frame_queues_) {
        total_frames += queue.size();
    }

    if (total_frames > num_cameras_ * 10) {
        LOG_WARN("Frame queues getting full: " + std::to_string(total_frames) + " frames");
    }

    cv_.notify_one();
}

bool FrameSyncBuffer::get_synced_frames(SyncedFrame& synced) {
    std::unique_lock<std::mutex> lock(mutex_);

    // If sync is disabled, just return the oldest frame from any available camera
    if (!sync_enabled_) {
        for (int i = 0; i < num_cameras_; ++i) {
            if (!frame_queues_[i].empty()) {
                synced.frames.push_back(frame_queues_[i].front());
                frame_queues_[i].pop();
            }
        }

        if (!synced.frames.empty()) {
            synced.sync_timestamp_ns = synced.frames[0].timestamp_ns;
            synced.max_timestamp_delta_ns = 0;
            synced.dropped_frames_count = 0;
        } else {
            return false;
        }

        return true;
    }

    // ========================================
    // LOCKED SYNC MODE (after first match)
    // ========================================
    // Once first match is found, all cameras are hardware-synced and run at the same framerate.
    // Frame N from camera 0 corresponds to frame N from all other cameras.
    // We trust frame index correspondence - timestamps may vary due to processing delays,
    // clock drift, or timestamp extraction timing, but the frames still correspond.
    //
    // Frame drop detection: If a camera's timestamp gap is ~2x the expected interval,
    // it means a frame was dropped. We detect this and skip frames from other cameras
    // to maintain sync alignment.
    if (first_match_found_) {
        // Check if all queues have at least one frame
        bool all_have_frames = true;
        for (const auto& queue : frame_queues_) {
            if (queue.empty()) {
                all_have_frames = false;
                break;
            }
        }

        if (!all_have_frames) {
            // Wait for frames with timeout
            bool ready = cv_.wait_for(lock, std::chrono::milliseconds(10), [this] {
                for (const auto& queue : frame_queues_) {
                    if (queue.empty()) return false;
                }
                return true;
            });

            if (!ready) {
                // Check for queue imbalance - indicates potential frame drops
                size_t max_depth = 0, min_depth = SIZE_MAX;
                for (const auto& queue : frame_queues_) {
                    if (queue.size() > max_depth) max_depth = queue.size();
                    if (queue.size() < min_depth) min_depth = queue.size();
                }

                // If one queue is very behind (empty while others have many frames),
                // we may have lost sync due to dropped frames
                if (max_depth > 5 && min_depth == 0) {
                    LOG_WARN("Locked sync: queue imbalance detected (max=" + std::to_string(max_depth) +
                             ", min=0), possible frame drops - exiting locked mode");
                    first_match_found_ = false;
                    frames_processed_ = 0;
                    // Reset last timestamps
                    for (auto& ts : last_frame_timestamps_) ts = 0;
                }
                return false;
            }
        }

        // ========================================
        // Frame drop detection based on timestamp gaps
        // ========================================
        // Calculate how many frames each camera has "advanced" since last sync.
        // At 30fps, expected interval is ~33333us. If gap is ~66666us, 1 frame dropped.
        // Use absolute time difference to handle any timing anomalies.
        std::vector<int> frames_advanced(num_cameras_, 1);  // Default: 1 frame advanced
        int max_frames_advanced = 1;
        bool drop_detected = false;

        for (int i = 0; i < num_cameras_; ++i) {
            if (frame_queues_[i].empty()) continue;

            const auto& front_frame = frame_queues_[i].front();
            uint64_t current_ts_us;
            if (sync_config_.mode == SYNC_MODE_TIGHT && front_frame.has_embedded_timestamp) {
                current_ts_us = front_frame.embedded_timestamp_us;
            } else {
                current_ts_us = front_frame.timestamp_ns / 1000;
            }

            // Log each frame's info for debugging
            LOG_DEBUG("Camera " + std::to_string(i) + ", Frame " +
                      std::to_string(front_frame.frame_index) + ", exp end time: " +
                      std::to_string(current_ts_us) + "us");

            if (last_frame_timestamps_[i] > 0) {
                // Use absolute time difference (handles any timing anomalies)
                uint64_t gap_us = (current_ts_us > last_frame_timestamps_[i]) ?
                                  (current_ts_us - last_frame_timestamps_[i]) :
                                  (last_frame_timestamps_[i] - current_ts_us);

                // Calculate frames advanced: gap / expected_interval, rounded
                // Use 0.5 * expected as threshold for rounding
                frames_advanced[i] = (gap_us + expected_frame_interval_us_ / 2) / expected_frame_interval_us_;
                if (frames_advanced[i] < 1) frames_advanced[i] = 1;

                if (frames_advanced[i] > max_frames_advanced) {
                    max_frames_advanced = frames_advanced[i];
                }

                if (frames_advanced[i] > 1) {
                    drop_detected = true;
                    LOG_WARN("Locked sync: camera " + std::to_string(i) +
                             " frame#" + std::to_string(front_frame.frame_index) +
                             " dropped " + std::to_string(frames_advanced[i] - 1) +
                             " frame(s) (gap=" + std::to_string(gap_us) +
                             "us, expected=" + std::to_string(expected_frame_interval_us_) +
                             "us, last_ts=" + std::to_string(last_frame_timestamps_[i]) +
                             "us, curr_ts=" + std::to_string(current_ts_us) + "us)");
                }
            }
        }

        // If drop detected, skip frames from cameras that advanced less to realign
        if (drop_detected) {
            int total_skipped = 0;
            for (int i = 0; i < num_cameras_; ++i) {
                int skip_count = max_frames_advanced - frames_advanced[i];
                while (skip_count > 0 && frame_queues_[i].size() > 1) {
                    // Update last timestamp before skipping
                    const auto& skip_frame = frame_queues_[i].front();
                    if (sync_config_.mode == SYNC_MODE_TIGHT && skip_frame.has_embedded_timestamp) {
                        last_frame_timestamps_[i] = skip_frame.embedded_timestamp_us;
                    } else {
                        last_frame_timestamps_[i] = skip_frame.timestamp_ns / 1000;
                    }
                    frame_queues_[i].pop();
                    update_stats_skipped(i);
                    skip_count--;
                    total_skipped++;
                }
            }
            if (total_skipped > 0) {
                LOG_INFO("Locked sync: skipped " + std::to_string(total_skipped) +
                         " frame(s) to realign after drop");
            }
        }

        // Now pop frames - they should correspond to the same sync pulse
        uint64_t reference_timestamp = 0;
        synced.dropped_frames_count = drop_detected ? (max_frames_advanced - 1) : 0;

        for (int i = 0; i < num_cameras_; ++i) {
            if (!frame_queues_[i].empty()) {
                const auto& front_frame = frame_queues_[i].front();
                synced.frames.push_back(front_frame);

                // Update last timestamp for this camera
                if (sync_config_.mode == SYNC_MODE_TIGHT && front_frame.has_embedded_timestamp) {
                    last_frame_timestamps_[i] = front_frame.embedded_timestamp_us;
                    if (i == MASTER_CAMERA_ID) {
                        reference_timestamp = front_frame.embedded_timestamp_us * 1000ULL;
                    }
                } else {
                    last_frame_timestamps_[i] = front_frame.timestamp_ns / 1000;
                    if (i == MASTER_CAMERA_ID) {
                        reference_timestamp = front_frame.timestamp_ns;
                    }
                }

                frame_queues_[i].pop();
            }
        }

        synced.sync_timestamp_ns = reference_timestamp;
        synced.max_timestamp_delta_ns = 0;

        // Calculate actual delta for stats and build log string
        std::string sync_log = "SYNC: ";
        for (const auto& frame : synced.frames) {
            uint64_t frame_ts = frame.timestamp_ns;
            if (sync_config_.mode == SYNC_MODE_TIGHT && frame.has_embedded_timestamp) {
                frame_ts = frame.embedded_timestamp_us * 1000ULL;
            }
            uint64_t delta = (frame_ts > reference_timestamp) ?
                             (frame_ts - reference_timestamp) :
                             (reference_timestamp - frame_ts);
            if (delta > synced.max_timestamp_delta_ns) {
                synced.max_timestamp_delta_ns = delta;
            }

            if (sync_config_.mode == SYNC_MODE_TIGHT && frame.has_embedded_timestamp) {
                sync_log += "cam" + std::to_string(frame.camera_id) +
                            "#" + std::to_string(frame.frame_index) +
                            "=" + std::to_string(frame.embedded_timestamp_us) + "us ";
            } else {
                sync_log += "cam" + std::to_string(frame.camera_id) +
                            "#" + std::to_string(frame.frame_index) +
                            "=" + std::to_string(frame.timestamp_ns / 1000) + "us ";
            }
        }
        sync_log += "(delta=" + std::to_string(synced.max_timestamp_delta_ns / 1000) + "us)";

        // Log sync pair periodically (every 30 frames to avoid spam)
        static uint64_t locked_sync_log_count = 0;
        if (++locked_sync_log_count % 30 == 1) {
            LOG_DEBUG(sync_log);
        }

        update_stats(synced);
        return true;
    }

    // ========================================
    // INITIAL SYNC MODE (looking for first match)
    // ========================================
    // Algorithm:
    // 1. Get master (camera 0) frame timestamp
    // 2. For each other camera: drop frames earlier than master, find matching frame
    // 3. If all cameras have matching frames -> enter locked sync mode
    // 4. If any camera has no matching frame (all frames too late) -> drop master, retry
    // 5. After MAX_SYNC_FAILURES_BEFORE_FALLBACK attempts -> fall back to passthrough

    // Wait for all cameras to have at least one frame
    bool frames_available = cv_.wait_for(lock, std::chrono::milliseconds(5), [this] {
        for (const auto& queue : frame_queues_) {
            if (queue.empty()) return false;
        }
        return true;
    });

    if (!frames_available) {
        return false;
    }

    frames_processed_++;

    // Step 1: Get master camera timestamp
    uint64_t master_ts = frame_queues_[MASTER_CAMERA_ID].front().timestamp_ns;
    if (sync_config_.mode == SYNC_MODE_TIGHT) {
        const auto& master_frame = frame_queues_[MASTER_CAMERA_ID].front();
        if (master_frame.has_embedded_timestamp) {
            master_ts = master_frame.embedded_timestamp_us * 1000ULL;
        }
    }

    uint64_t tolerance_ns = sync_tolerance_ns_;

    // Step 2: For each other camera, find matching frame within tolerance
    // Use absolute time difference - frames can be slightly earlier OR later than master
    bool all_match = true;
    bool master_too_old = false;

    for (int i = 0; i < num_cameras_; ++i) {
        if (i == MASTER_CAMERA_ID) continue;

        // Drop frames that are TOO EARLY (earlier than master by more than tolerance)
        // Keep frames that are within tolerance, even if slightly earlier than master
        while (!frame_queues_[i].empty()) {
            const auto& frame = frame_queues_[i].front();
            uint64_t frame_ts = frame.timestamp_ns;
            if (sync_config_.mode == SYNC_MODE_TIGHT && frame.has_embedded_timestamp) {
                frame_ts = frame.embedded_timestamp_us * 1000ULL;
            }

            if (frame_ts < master_ts) {
                uint64_t diff = master_ts - frame_ts;
                if (diff > tolerance_ns) {
                    // Frame is too early (outside tolerance) - drop it
                    update_stats_skipped(i);
                    frame_queues_[i].pop();
                    LOG_DEBUG("Camera " + std::to_string(i) + ": dropped frame " +
                              std::to_string(diff / 1000) + "us earlier than master (outside tolerance)");
                } else {
                    // Frame is earlier but within tolerance - keep it as a match
                    break;
                }
            } else {
                break;  // Found a frame >= master timestamp
            }
        }

        // Check if we have a frame and if it's within tolerance
        if (frame_queues_[i].empty()) {
            // No frames left after dropping - need to wait for more
            all_match = false;
            LOG_DEBUG("Camera " + std::to_string(i) + ": no frames after dropping earlier ones");
            break;
        }

        const auto& frame = frame_queues_[i].front();
        uint64_t frame_ts = frame.timestamp_ns;
        if (sync_config_.mode == SYNC_MODE_TIGHT && frame.has_embedded_timestamp) {
            frame_ts = frame.embedded_timestamp_us * 1000ULL;
        }

        // Use absolute time difference for tolerance check
        uint64_t delta = (frame_ts > master_ts) ? (frame_ts - master_ts) : (master_ts - frame_ts);
        if (delta > tolerance_ns) {
            // Frame is too far from master (either too early or too late)
            all_match = false;
            if (frame_ts > master_ts) {
                master_too_old = true;
                LOG_DEBUG("Camera " + std::to_string(i) + ": frame is " +
                          std::to_string(delta / 1000) + "us later than master (tolerance: " +
                          std::to_string(tolerance_ns / 1000) + "us) - master too old");
            }
        }
    }

    // Step 3: If all match, enter locked sync mode
    if (all_match) {
        first_match_found_ = true;
        LOG_INFO("SYNC: First match found after " + std::to_string(frames_processed_) +
                 " frames processed. Entering locked sync mode.");

        // Pop matched frames from all cameras and initialize last timestamps for drop detection
        uint64_t reference_timestamp = 0;
        std::string sync_log = "SYNC (first match): ";

        for (int i = 0; i < num_cameras_; ++i) {
            const auto& front_frame = frame_queues_[i].front();
            synced.frames.push_back(front_frame);

            uint64_t frame_ts = front_frame.timestamp_ns;
            if (sync_config_.mode == SYNC_MODE_TIGHT && front_frame.has_embedded_timestamp) {
                frame_ts = front_frame.embedded_timestamp_us * 1000ULL;
                // Initialize last timestamp for frame drop detection (in us)
                last_frame_timestamps_[i] = front_frame.embedded_timestamp_us;
                sync_log += "cam" + std::to_string(front_frame.camera_id) +
                            "#" + std::to_string(front_frame.frame_index) +
                            "=" + std::to_string(front_frame.embedded_timestamp_us) + "us ";
            } else {
                // Initialize last timestamp for frame drop detection (in us)
                last_frame_timestamps_[i] = front_frame.timestamp_ns / 1000;
                sync_log += "cam" + std::to_string(front_frame.camera_id) +
                            "#" + std::to_string(front_frame.frame_index) +
                            "=" + std::to_string(front_frame.timestamp_ns / 1000) + "us ";
            }

            if (i == MASTER_CAMERA_ID) {
                reference_timestamp = frame_ts;
            }

            frame_queues_[i].pop();
        }

        synced.sync_timestamp_ns = reference_timestamp;
        synced.max_timestamp_delta_ns = 0;
        synced.dropped_frames_count = 0;

        // Calculate max delta
        for (const auto& frame : synced.frames) {
            uint64_t frame_ts = frame.timestamp_ns;
            if (sync_config_.mode == SYNC_MODE_TIGHT && frame.has_embedded_timestamp) {
                frame_ts = frame.embedded_timestamp_us * 1000ULL;
            }
            uint64_t delta = (frame_ts > reference_timestamp) ?
                             (frame_ts - reference_timestamp) :
                             (reference_timestamp - frame_ts);
            if (delta > synced.max_timestamp_delta_ns) {
                synced.max_timestamp_delta_ns = delta;
            }
        }

        sync_log += "(delta=" + std::to_string(synced.max_timestamp_delta_ns / 1000) + "us)";
        LOG_INFO(sync_log);

        update_stats(synced);
        return true;
    }

    // Step 4: No match - if master is too old, drop it and retry
    if (master_too_old && !frame_queues_[MASTER_CAMERA_ID].empty()) {
        update_stats_skipped(MASTER_CAMERA_ID);
        frame_queues_[MASTER_CAMERA_ID].pop();
        LOG_DEBUG("Master camera: dropped old frame, will retry with next");
    }

    // Step 5: Check for fallback after too many failures
    if (frames_processed_ >= MAX_SYNC_FAILURES_BEFORE_FALLBACK) {
        LOG_WARN("SYNC: Could not find first match after " +
                 std::to_string(MAX_SYNC_FAILURES_BEFORE_FALLBACK) +
                 " frames. Falling back to passthrough mode.");
        sync_enabled_ = false;

        // Return whatever frames we have
        for (int i = 0; i < num_cameras_; ++i) {
            if (!frame_queues_[i].empty()) {
                synced.frames.push_back(frame_queues_[i].front());
                frame_queues_[i].pop();
            }
        }

        if (!synced.frames.empty()) {
            synced.sync_timestamp_ns = synced.frames[0].timestamp_ns;
            synced.max_timestamp_delta_ns = 0;
            synced.dropped_frames_count = 0;
            return true;
        }
    }

    // Check if buffer is getting too full - pass frames through to prevent backup
    size_t total_queued = 0;
    for (const auto& queue : frame_queues_) {
        total_queued += queue.size();
    }

    if (total_queued > (size_t)num_cameras_ * 10) {
        LOG_WARN("Initial sync: buffer backing up (" + std::to_string(total_queued) +
                 " frames), passing through to prevent overflow");

        for (int i = 0; i < num_cameras_; ++i) {
            if (!frame_queues_[i].empty()) {
                synced.frames.push_back(frame_queues_[i].front());
                frame_queues_[i].pop();
            }
        }

        if (!synced.frames.empty()) {
            synced.sync_timestamp_ns = synced.frames[0].timestamp_ns;
            synced.max_timestamp_delta_ns = 0;
            synced.dropped_frames_count = 0;
            stats_.out_of_sync_frames += synced.frames.size();
            return true;
        }
    }

    return false;
}

void FrameSyncBuffer::clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto& queue : frame_queues_) {
        while (!queue.empty()) {
            // TODO: Return frame to camera capture for reuse
            queue.pop();
        }
    }

    // Reset sync state for new recording session
    first_match_found_ = false;
    frames_processed_ = 0;
    consecutive_sync_failures_ = 0;
    // Reset frame drop detection timestamps
    for (auto& ts : last_frame_timestamps_) ts = 0;
    // Re-enable sync based on config (may have been disabled by fallback)
    sync_enabled_ = sync_config_.enabled && (sync_config_.mode != SYNC_MODE_DISABLED);

    LOG_INFO("FrameSyncBuffer cleared - sync state reset, sync_enabled=" +
             std::string(sync_enabled_ ? "true" : "false"));
}

SyncStats FrameSyncBuffer::get_sync_stats() const {
    return stats_;
}

bool FrameSyncBuffer::is_enabled() const {
    return sync_enabled_;
}

bool FrameSyncBuffer::are_frames_syncable() {
    // If sync is disabled, always return true if we have at least one frame
    if (!sync_enabled_) {
        for (const auto& queue : frame_queues_) {
            if (!queue.empty()) {
                return true;
            }
        }
        return false;
    }

    // Check if all queues have at least one frame
    for (const auto& queue : frame_queues_) {
        if (queue.empty()) {
            return false;
        }
    }

    // For TIGHT sync mode, use embedded timestamps (microseconds)
    // For LOOSE mode, use V4L2 timestamps (nanoseconds)
    if (sync_config_.mode == SYNC_MODE_TIGHT) {
        // TIGHT mode: use embedded timestamps for precise synchronization
        // Embedded timestamps are in microseconds from camera's internal clock
        uint64_t min_ts = UINT64_MAX;
        uint64_t max_ts = 0;
        bool all_have_embedded = true;

        for (int i = 0; i < num_cameras_; ++i) {
            if (frame_queues_[i].empty()) {
                continue;
            }

            const auto& frame = frame_queues_[i].front();
            if (!frame.has_embedded_timestamp) {
                // Frame doesn't have embedded timestamp yet (not decoded)
                // Fall back to V4L2 timestamp for initial sync
                all_have_embedded = false;
                uint64_t ts_us = frame.timestamp_ns / 1000;  // Convert ns to us
                if (ts_us < min_ts) min_ts = ts_us;
                if (ts_us > max_ts) max_ts = ts_us;
            } else {
                uint64_t ts = frame.embedded_timestamp_us;
                if (ts < min_ts) min_ts = ts;
                if (ts > max_ts) max_ts = ts;
                
                // Log exp_end_time for each camera (debug for tight sync)
                LOG_DEBUG("Camera " + std::to_string(i) + " exp_end_time: " + 
                          std::to_string(frame.embedded_timestamp_us) + "us");
            }
        }

        uint64_t delta = max_ts - min_ts;
        // For TIGHT mode, use tighter tolerance (tolerance in ms, delta in us)
        uint64_t tolerance_us = sync_config_.tolerance_ms * 1000ULL;

        // Log periodically
        static uint64_t tight_log_counter = 0;
        if (++tight_log_counter % 100 == 0) {
            LOG_DEBUG("TIGHT sync check: delta=" + std::to_string(delta) + "us, " +
                      "tolerance=" + std::to_string(tolerance_us) + "us, " +
                      "all_embedded=" + (all_have_embedded ? "yes" : "no"));
        }

        if (delta <= tolerance_us) {
            return true;
        }

        // If delta is too large, release old frames
        if (delta > tolerance_us * 10) {
            LOG_WARN("TIGHT sync: large delta " + std::to_string(delta) + "us, dropping old frames");
            release_old_frames();
        }

        return false;
    }

    // For LOOSE mode, check if frames are within tolerance
    // Uses V4L2 frame timestamps (nanoseconds)
    uint64_t min_ts = UINT64_MAX;
    uint64_t max_ts = 0;

    for (int i = 0; i < num_cameras_; ++i) {
        if (frame_queues_[i].empty()) {
            continue;
        }

        uint64_t ts = frame_queues_[i].front().timestamp_ns;
        if (ts < min_ts) min_ts = ts;
        if (ts > max_ts) max_ts = ts;
    }

    uint64_t delta = max_ts - min_ts;

    // Log timestamp delta periodically for debugging
    static uint64_t log_counter = 0;
    if (++log_counter % 100 == 0) {
        LOG_DEBUG("LOOSE sync check: delta=" + std::to_string(delta / 1000000ULL) + "ms, " +
                  "tolerance=" + std::to_string(sync_tolerance_ns_ / 1000000ULL) + "ms");
    }

    if (delta <= sync_tolerance_ns_) {
        return true;
    }

    // If delta is too large, log warning and skip old frames
    if (delta > sync_tolerance_ns_ * 10) {
        LOG_WARN("Large timestamp delta: " + std::to_string(delta / 1000000ULL) + "ms, " +
                 "dropping old frames");
        // Force release of old frames
        release_old_frames();
    }

    return false;
}

void FrameSyncBuffer::release_old_frames() {
    // Find the oldest timestamp across all enabled cameras
    uint64_t oldest_timestamp = UINT64_MAX;
    for (const auto& queue : frame_queues_) {
        if (!queue.empty()) {
            uint64_t ts = queue.front().timestamp_ns;
            if (ts < oldest_timestamp) {
                oldest_timestamp = ts;
            }
        }
    }

    // Remove frames that are too old to sync
    uint64_t max_age = sync_tolerance_ns_;
    if (sync_config_.mode == SYNC_MODE_LOOSE) {
        max_age = sync_tolerance_ns_ * 2;  // More lenient in loose mode
    }

    for (int i = 0; i < num_cameras_; ++i) {
        while (!frame_queues_[i].empty()) {
            uint64_t frame_ts = frame_queues_[i].front().timestamp_ns;
            if (frame_ts < oldest_timestamp - max_age) {
                // TODO: Return frame to camera capture for reuse
                update_stats_skipped(i);
                frame_queues_[i].pop();
            } else {
                break;
            }
        }
    }
}

void FrameSyncBuffer::update_stats(const SyncedFrame& synced) {
    stats_.total_synced_frames += synced.frames.size();

    if (synced.max_timestamp_delta_ns > sync_tolerance_ns_) {
        stats_.out_of_sync_frames += synced.frames.size();
    }

    // Update average sync delay
    double avg_delay_ms = (double)synced.max_timestamp_delta_ns / 1000000.0;
    stats_.average_sync_delay_ms =
        (stats_.average_sync_delay_ms * (stats_.total_synced_frames - synced.frames.size()) +
         avg_delay_ms * synced.frames.size()) /
        stats_.total_synced_frames;

    stats_.sync_success_rate =
        (double)(stats_.total_synced_frames - stats_.out_of_sync_frames) /
        stats_.total_synced_frames * 100.0;

    if (sync_config_.log_sync_stats && stats_.total_synced_frames % 100 == 0) {
        LOG_INFO("Sync stats: synced=" + std::to_string(stats_.total_synced_frames) +
                 ", out_of_sync=" + std::to_string(stats_.out_of_sync_frames) +
                 ", avg_delay=" + std::to_string(stats_.average_sync_delay_ms) + "ms" +
                 ", success_rate=" + std::to_string(stats_.sync_success_rate) + "%");
    }
}

void FrameSyncBuffer::update_stats_skipped(int camera_id) {
    stats_.total_skipped_frames++;

    if (sync_config_.drop_out_of_sync && stats_.total_skipped_frames % 100 == 0) {
        LOG_WARN("Camera " + std::to_string(camera_id) + ": skipped " +
                 std::to_string(stats_.total_skipped_frames) + " frames");
    }
}

uint64_t FrameSyncBuffer::find_sync_timestamp() {
    // Camera 0 is always the master for sync
    // Use camera 0's front frame timestamp as the reference
    if (!frame_queues_[MASTER_CAMERA_ID].empty()) {
        const auto& frame = frame_queues_[MASTER_CAMERA_ID].front();
        if (frame.has_embedded_timestamp) {
            return frame.embedded_timestamp_us * 1000ULL;  // Convert us to ns
        }
        return frame.timestamp_ns;  // Fall back to V4L2 timestamp
    }

    // If camera 0 has no frames, find oldest timestamp as fallback
    uint64_t reference_timestamp = UINT64_MAX;
    for (const auto& queue : frame_queues_) {
        if (!queue.empty()) {
            uint64_t ts = queue.front().timestamp_ns;
            if (ts < reference_timestamp) {
                reference_timestamp = ts;
            }
        }
    }

    return reference_timestamp;
}

std::vector<int> FrameSyncBuffer::find_syncable_frames(uint64_t reference_timestamp) {
    std::vector<int> syncable_cameras;

    for (int i = 0; i < num_cameras_; ++i) {
        if (frame_queues_[i].empty()) {
            if (sync_config_.drop_out_of_sync) {
                update_stats_skipped(i);
            }
            continue;
        }

        uint64_t frame_ts = frame_queues_[i].front().timestamp_ns;
        uint64_t delta = (frame_ts > reference_timestamp) ?
                         (frame_ts - reference_timestamp) :
                         (reference_timestamp - frame_ts);

        if (delta <= sync_tolerance_ns_) {
            syncable_cameras.push_back(i);
        } else {
            // Frame is out of sync
            if (sync_config_.drop_out_of_sync) {
                update_stats_skipped(i);
            }

            if (sync_config_.log_sync_stats) {
                LOG_DEBUG("Camera " + std::to_string(i) + " frame out of sync: delta=" +
                          std::to_string(delta / 1000000ULL) + "ms, tolerance=" +
                          std::to_string(sync_tolerance_ns_ / 1000000ULL) + "ms");
            }
        }
    }

    return syncable_cameras;
}

}

