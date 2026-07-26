#include "timebase.h"

#include <ctime>
#include <limits>

#include <linux/videodev2.h>
#include <time.h>

namespace CyberCap {
namespace {

static uint64_t timespec_to_ns(const timespec& ts) {
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
}

}  // namespace

bool McapTimestampConverter::initialize() {
    enabled_ = true;
    initialized_ = false;

    timespec rt{};
    timespec mono{};
    if (clock_gettime(CLOCK_REALTIME, &rt) != 0) {
        return false;
    }
    if (clock_gettime(CLOCK_MONOTONIC, &mono) != 0) {
        return false;
    }

    realtime_at_start_ns_ = timespec_to_ns(rt);
    monotonic_at_start_ns_ = timespec_to_ns(mono);

    // Offset might be negative when system clock is not set (e.g., 1970).
    offset_ns_ = static_cast<int64_t>(realtime_at_start_ns_) -
                 static_cast<int64_t>(monotonic_at_start_ns_);

    // Treat times earlier than 2020-01-01 as "not set" for embedded devices.
    constexpr uint64_t kMinSaneRealtimeNs = 1577836800ULL * 1000000000ULL;
    realtime_valid_ = realtime_at_start_ns_ >= kMinSaneRealtimeNs;

    initialized_ = true;
    return true;
}

void McapTimestampConverter::disable() {
    enabled_ = false;
}

bool McapTimestampConverter::is_probably_monotonic(uint64_t v4l2_timestamp_ns, uint32_t v4l2_flags) const {
    if (v4l2_flags & V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC) {
        return true;
    }

    // If the value looks like a modern Unix epoch timestamp, treat it as realtime.
    // 2000-01-01 is a safe lower bound for "valid epoch" in our use case.
    constexpr uint64_t kMinEpochNs = 946684800ULL * 1000000000ULL;
    return v4l2_timestamp_ns < kMinEpochNs;
}

uint64_t McapTimestampConverter::to_epoch_ns(uint64_t v4l2_timestamp_ns, uint32_t v4l2_flags) const {
    if (!enabled_ || !initialized_) {
        return v4l2_timestamp_ns;
    }

    if (!is_probably_monotonic(v4l2_timestamp_ns, v4l2_flags)) {
        return v4l2_timestamp_ns;
    }

    if (v4l2_timestamp_ns > static_cast<uint64_t>(std::numeric_limits<int64_t>::max())) {
        // Extremely unlikely; fall back to pass-through to avoid signed overflow.
        return v4l2_timestamp_ns;
    }

    const int64_t out = static_cast<int64_t>(v4l2_timestamp_ns) + offset_ns_;
    if (out < 0) {
        return 0;
    }
    return static_cast<uint64_t>(out);
}

uint64_t McapTimestampConverter::to_epoch_ns_from_monotonic(uint64_t monotonic_ns) const {
    if (!enabled_ || !initialized_) {
        return monotonic_ns;
    }
    if (monotonic_ns > static_cast<uint64_t>(std::numeric_limits<int64_t>::max())) {
        return monotonic_ns;
    }
    const int64_t out = static_cast<int64_t>(monotonic_ns) + offset_ns_;
    if (out < 0) {
        return 0;
    }
    return static_cast<uint64_t>(out);
}

}  // namespace CyberCap

