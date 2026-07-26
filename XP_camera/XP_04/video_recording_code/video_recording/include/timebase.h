#pragma once

#include <cstdint>

namespace CyberCap {

// MCAP/Foxglove interpret message timestamps (logTime/publishTime and
// foxglove.CompressedVideo.timestamp) as Unix epoch nanoseconds.
//
// For many UVC/V4L2 drivers, v4l2_buffer.timestamp is CLOCK_MONOTONIC "since boot".
// Writing it directly makes Foxglove show the timeline around 1970.
//
// This helper converts V4L2 timestamps to Unix epoch ns using a fixed offset
// captured at session start: epoch = monotonic + (realtime - monotonic).
// The offset is kept constant for the whole session to avoid timeline jumps if
// CLOCK_REALTIME is stepped by NTP during recording.
class McapTimestampConverter {
public:
    // Capture (CLOCK_REALTIME, CLOCK_MONOTONIC) snapshot and compute offset.
    // Returns false if system clocks cannot be queried.
    bool initialize();

    // Disable conversion (pass-through).
    void disable();

    // Convert a V4L2 timestamp (ns) to Unix epoch (ns) for MCAP/Foxglove.
    // v4l2_flags should come from v4l2_buffer.flags (0 if unknown).
    uint64_t to_epoch_ns(uint64_t v4l2_timestamp_ns, uint32_t v4l2_flags) const;

    // Convert a CLOCK_MONOTONIC timestamp (ns) to Unix epoch (ns).
    uint64_t to_epoch_ns_from_monotonic(uint64_t monotonic_ns) const;

    bool enabled() const { return enabled_; }
    bool initialized() const { return initialized_; }
    bool realtime_valid() const { return realtime_valid_; }
    int64_t offset_ns() const { return offset_ns_; }
    uint64_t realtime_at_start_ns() const { return realtime_at_start_ns_; }
    uint64_t monotonic_at_start_ns() const { return monotonic_at_start_ns_; }

private:
    bool is_probably_monotonic(uint64_t v4l2_timestamp_ns, uint32_t v4l2_flags) const;

    bool enabled_ = true;
    bool initialized_ = false;

    int64_t offset_ns_ = 0;
    uint64_t realtime_at_start_ns_ = 0;
    uint64_t monotonic_at_start_ns_ = 0;
    bool realtime_valid_ = true;
};

}  // namespace CyberCap

