#include "publish_time_first_frame_aligner.h"

#include "logging.h"

#include <algorithm>
#include <sstream>

namespace CyberCap {

void PublishTimeFirstFrameAligner::reset(const std::vector<int>& camera_ids,
                                         int master_id,
                                         uint64_t tolerance_us,
                                         uint64_t timeout_ms,
                                         bool enabled,
                                         bool log_enabled) {
    std::lock_guard<std::mutex> lock(mutex_);

    camera_ids_ = camera_ids;
    cam_index_.clear();
    cams_.assign(camera_ids_.size(), CamState{});

    for (size_t i = 0; i < camera_ids_.size(); ++i) {
        cam_index_[camera_ids_[i]] = i;
    }

    master_id_ = master_id;
    tolerance_us_ = tolerance_us;
    timeout_ms_ = timeout_ms;
    log_enabled_ = log_enabled;
    enabled_ = enabled;
    start_time_set_ = false;

    auto it = cam_index_.find(master_id_);
    if (it == cam_index_.end()) {
        enabled_ = false;
        state_ = State::DISABLED;
        LOG_WARN("PublishTime align disabled: master camera " + std::to_string(master_id_) +
                 " not found in enabled camera list");
        return;
    }
    master_index_ = it->second;

    state_ = enabled_ ? State::SEARCH : State::DISABLED;

    if (enabled_) {
        std::stringstream ss;
        ss << "PublishTime align: enabled, master=cam" << master_id_
           << ", tol=" << (tolerance_us_ / 1000ULL) << "ms"
           << ", timeout=" << timeout_ms_ << "ms"
           << ", cameras=";
        for (size_t i = 0; i < camera_ids_.size(); ++i) {
            if (i) ss << ",";
            ss << "cam" << camera_ids_[i];
        }
        LOG_INFO(ss.str());
    } else {
        LOG_INFO("PublishTime align: disabled");
    }
}

bool PublishTimeFirstFrameAligner::enabled() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return enabled_ && state_ != State::DISABLED;
}

bool PublishTimeFirstFrameAligner::locked() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return state_ == State::LOCKED;
}

bool PublishTimeFirstFrameAligner::bypassed() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return state_ == State::BYPASS;
}

PublishTimeFirstFrameAligner::Decision PublishTimeFirstFrameAligner::on_frame(
    int camera_id, bool embedded_valid, uint64_t embedded_ts_us) {
    std::unique_lock<std::mutex> lock(mutex_);

    if (!enabled_ || state_ == State::DISABLED || state_ == State::LOCKED) {
        return Decision::PASS;
    }
    if (state_ == State::BYPASS) {
        return Decision::PASS;
    }

    auto idx_it = cam_index_.find(camera_id);
    if (idx_it == cam_index_.end()) {
        return Decision::PASS;
    }
    const size_t idx = idx_it->second;
    CamState& cs = cams_[idx];

    auto now = std::chrono::steady_clock::now();
    if (!start_time_set_) {
        start_time_ = now;
        start_time_set_ = true;
    }
    if (is_timed_out(now)) {
        state_ = State::BYPASS;
        cv_.notify_all();
        LOG_WARN("PublishTime align: timeout, bypassing first-frame alignment");
        return Decision::PASS;
    }

    if (!embedded_valid) {
        // During SEARCH, only accept frames with valid embedded timestamps.
        return Decision::DROP;
    }

    cs.token++;
    const uint64_t token = cs.token;
    cs.ts_us = embedded_ts_us;
    cs.has_candidate = true;
    cs.waiting = true;
    cs.decision_token = 0;

    evaluate_locked();

    while (true) {
        if (state_ == State::BYPASS) {
            cs.waiting = false;
            cs.has_candidate = false;
            return Decision::PASS;
        }
        if (cs.decision_token == token) {
            return cs.decision;
        }
        now = std::chrono::steady_clock::now();
        if (is_timed_out(now)) {
            state_ = State::BYPASS;
            cv_.notify_all();
            LOG_WARN("PublishTime align: timeout while waiting, bypassing first-frame alignment");
            cs.waiting = false;
            cs.has_candidate = false;
            return Decision::PASS;
        }
        cv_.wait_for(lock, std::chrono::milliseconds(2));
    }
}

int64_t PublishTimeFirstFrameAligner::signed_diff_us32(uint64_t a, uint64_t b) {
    const uint32_t ua = static_cast<uint32_t>(a);
    const uint32_t ub = static_cast<uint32_t>(b);
    const int32_t diff = static_cast<int32_t>(ua - ub);
    return static_cast<int64_t>(diff);
}

bool PublishTimeFirstFrameAligner::is_timed_out(std::chrono::steady_clock::time_point now) const {
    if (!start_time_set_ || timeout_ms_ == 0) {
        return false;
    }
    const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - start_time_);
    return elapsed.count() > static_cast<int64_t>(timeout_ms_);
}

bool PublishTimeFirstFrameAligner::has_master_candidate() const {
    return cams_.size() > master_index_ && cams_[master_index_].has_candidate;
}

bool PublishTimeFirstFrameAligner::all_non_master_candidates() const {
    for (size_t i = 0; i < cams_.size(); ++i) {
        if (i == master_index_) continue;
        if (!cams_[i].has_candidate) {
            return false;
        }
    }
    return true;
}

void PublishTimeFirstFrameAligner::drop_candidate(size_t idx, const char* reason, int64_t diff_us) {
    CamState& cs = cams_[idx];
    if (!cs.waiting || !cs.has_candidate) {
        cs.has_candidate = false;
        return;
    }
    cs.decision = Decision::DROP;
    cs.decision_token = cs.token;
    cs.waiting = false;
    cs.has_candidate = false;
    cs.dropped++;

    if (log_enabled_) {
        std::stringstream ss;
        ss << "PublishTime align: drop cam" << camera_ids_[idx]
           << " (" << reason;
        if (diff_us != 0) {
            ss << ", diff=" << diff_us << "us";
        }
        ss << ")";
        LOG_DEBUG(ss.str());
    }
    cv_.notify_all();
}

void PublishTimeFirstFrameAligner::lock_and_accept() {
    state_ = State::LOCKED;
    uint64_t master_ts = cams_[master_index_].ts_us;
    std::stringstream ss;
    if (log_enabled_) {
        ss << "PublishTime align: locked, master_ts=" << master_ts << "us, deltas=";
    }

    for (size_t i = 0; i < cams_.size(); ++i) {
        CamState& cs = cams_[i];
        if (cs.waiting && cs.has_candidate) {
            cs.decision = Decision::PASS;
            cs.decision_token = cs.token;
            cs.waiting = false;
            cs.has_candidate = false;
        }
        if (log_enabled_) {
            const int64_t diff = signed_diff_us32(cams_[i].ts_us, master_ts);
            if (i) ss << " ";
            ss << "cam" << camera_ids_[i] << "=" << diff << "us";
        }
    }

    if (log_enabled_) {
        std::stringstream drop_ss;
        drop_ss << "PublishTime align: dropped before lock:";
        for (size_t i = 0; i < cams_.size(); ++i) {
            drop_ss << " cam" << camera_ids_[i] << "=" << cams_[i].dropped;
        }
        LOG_INFO(ss.str());
        LOG_INFO(drop_ss.str());
    } else {
        LOG_INFO("PublishTime align: locked");
    }

    cv_.notify_all();
}

void PublishTimeFirstFrameAligner::evaluate_locked() {
    if (!enabled_ || state_ != State::SEARCH) {
        return;
    }
    if (!has_master_candidate()) {
        return;
    }

    const uint64_t master_ts = cams_[master_index_].ts_us;
    const int64_t tol = static_cast<int64_t>(tolerance_us_);

    // Drop non-master candidates that are too early relative to current master.
    for (size_t i = 0; i < cams_.size(); ++i) {
        if (i == master_index_) continue;
        CamState& cs = cams_[i];
        if (!cs.has_candidate) continue;
        const int64_t diff = signed_diff_us32(cs.ts_us, master_ts);
        if (diff < -tol) {
            drop_candidate(i, "too_early", diff);
        }
    }

    if (!all_non_master_candidates()) {
        return;
    }

    bool all_within = true;
    bool master_too_old = false;

    for (size_t i = 0; i < cams_.size(); ++i) {
        if (i == master_index_) continue;
        CamState& cs = cams_[i];
        if (!cs.has_candidate) {
            all_within = false;
            continue;
        }
        const int64_t diff = signed_diff_us32(cs.ts_us, master_ts);
        if (diff > tol) {
            all_within = false;
            master_too_old = true;
        } else if (diff < -tol) {
            all_within = false;
            drop_candidate(i, "too_early", diff);
        }
    }

    if (all_within) {
        lock_and_accept();
        return;
    }

    if (master_too_old) {
        drop_candidate(master_index_, "master_too_old", 0);
        cv_.notify_all();
    }
}

}  // namespace CyberCap
