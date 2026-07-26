#include "audio_capture.h"
#include "logging.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <chrono>
#include <vector>
#include <time.h>
#include <errno.h>

#include <alsa/asoundlib.h>

namespace CyberCap {
namespace {

static uint64_t monotonic_now_ns() {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
}

static float db_to_linear(int db) {
    return std::pow(10.0f, static_cast<float>(db) / 20.0f);
}

static void apply_soft_gain(int16_t* samples, size_t count, float gain) {
    if (gain <= 0.0f || gain == 1.0f) {
        return;
    }
    for (size_t i = 0; i < count; ++i) {
        float v = static_cast<float>(samples[i]) * gain;
        if (v > 32767.0f) v = 32767.0f;
        if (v < -32768.0f) v = -32768.0f;
        samples[i] = static_cast<int16_t>(v);
    }
}

static bool is_fatal_alsa_error(int rc, snd_pcm_t* handle) {
    if (rc == -ENODEV || rc == -ESHUTDOWN) {
        return true;
    }
    if (handle) {
        snd_pcm_state_t st = snd_pcm_state(handle);
        if (st == SND_PCM_STATE_DISCONNECTED) {
            return true;
        }
    }
    return false;
}

}  // namespace

AudioCapture::AudioCapture() = default;

AudioCapture::~AudioCapture() {
    stop();
}

bool AudioCapture::probe(const AudioConfig& cfg, std::string* err) {
    AudioCapture tmp;
    const bool ok = tmp.open_device(cfg, err);
    tmp.close_device();
    return ok;
}

bool AudioCapture::prepare(const AudioConfig& cfg, std::string* err) {
    if (running_.load(std::memory_order_relaxed)) {
        return true;
    }
    return open_device(cfg, err);
}

bool AudioCapture::start(const AudioConfig& cfg, AudioCallback cb, ErrorCallback err_cb, std::string* err) {
    if (running_.load(std::memory_order_relaxed)) {
        return true;
    }
    if (!open_device(cfg, err)) {
        return false;
    }
    callback_ = std::move(cb);
    error_callback_ = std::move(err_cb);
    error_notified_.store(false, std::memory_order_relaxed);
    running_.store(true, std::memory_order_relaxed);
    worker_ = std::thread(&AudioCapture::capture_loop, this);
    return true;
}

void AudioCapture::stop() {
    bool was_running = running_.exchange(false, std::memory_order_relaxed);
    if (was_running && handle_) {
        // Unblock snd_pcm_readi if it's waiting for data.
        snd_pcm_drop(handle_);
    }
    if (worker_.joinable()) {
        worker_.join();
    }
    close_device();
}

bool AudioCapture::open_device(const AudioConfig& cfg, std::string* err) {
    if (handle_) {
        return true;
    }
    cfg_ = cfg;
    if (cfg_.chunk_ms <= 0) {
        cfg_.chunk_ms = 50;
    }
    if (cfg_.sample_rate <= 0) {
        cfg_.sample_rate = 48000;
    }
    if (cfg_.channels <= 0) {
        cfg_.channels = 1;
    }

    int rc = snd_pcm_open(&handle_, cfg_.alsa_device.c_str(), SND_PCM_STREAM_CAPTURE, 0);
    if (rc < 0) {
        if (err) *err = std::string("snd_pcm_open failed: ") + snd_strerror(rc);
        handle_ = nullptr;
        return false;
    }

    snd_pcm_hw_params_t* params = nullptr;
    snd_pcm_hw_params_alloca(&params);
    snd_pcm_hw_params_any(handle_, params);
    snd_pcm_hw_params_set_access(handle_, params, SND_PCM_ACCESS_RW_INTERLEAVED);
    snd_pcm_hw_params_set_format(handle_, params, SND_PCM_FORMAT_S16_LE);
    snd_pcm_hw_params_set_channels(handle_, params, static_cast<unsigned int>(cfg_.channels));

    unsigned int rate = static_cast<unsigned int>(cfg_.sample_rate);
    int dir = 0;
    snd_pcm_hw_params_set_rate_near(handle_, params, &rate, &dir);
    actual_sample_rate_ = rate;
    if (actual_sample_rate_ != static_cast<uint32_t>(cfg_.sample_rate)) {
        LOG_WARN("ALSA adjusted sample_rate: requested=" + std::to_string(cfg_.sample_rate) +
                 " actual=" + std::to_string(actual_sample_rate_));
    }
    actual_channels_ = static_cast<uint16_t>(cfg_.channels);

    frames_per_chunk_ = static_cast<size_t>(actual_sample_rate_ * cfg_.chunk_ms / 1000);
    if (frames_per_chunk_ == 0) {
        frames_per_chunk_ = 1;
    }
    snd_pcm_uframes_t period = static_cast<snd_pcm_uframes_t>(frames_per_chunk_);
    snd_pcm_hw_params_set_period_size_near(handle_, params, &period, &dir);
    frames_per_chunk_ = static_cast<size_t>(period);

    snd_pcm_uframes_t buffer_size = period * 4;
    snd_pcm_hw_params_set_buffer_size_near(handle_, params, &buffer_size);

    rc = snd_pcm_hw_params(handle_, params);
    if (rc < 0) {
        if (err) *err = std::string("snd_pcm_hw_params failed: ") + snd_strerror(rc);
        close_device();
        return false;
    }

    rc = snd_pcm_prepare(handle_);
    if (rc < 0) {
        if (err) *err = std::string("snd_pcm_prepare failed: ") + snd_strerror(rc);
        close_device();
        return false;
    }

    bytes_per_frame_ = static_cast<size_t>(actual_channels_) * sizeof(int16_t);
    soft_gain_ = (cfg_.soft_gain_db != 0) ? db_to_linear(cfg_.soft_gain_db) : 1.0f;

    LOG_INFO("AudioCapture opened: device=" + cfg_.alsa_device +
             " rate=" + std::to_string(actual_sample_rate_) +
             " ch=" + std::to_string(actual_channels_) +
             " chunk_ms=" + std::to_string(cfg_.chunk_ms) +
             " frames=" + std::to_string(frames_per_chunk_));
    return true;
}

void AudioCapture::close_device() {
    if (!handle_) {
        return;
    }
    snd_pcm_close(handle_);
    handle_ = nullptr;
}

void AudioCapture::capture_loop() {
    std::vector<uint8_t> buffer;
    buffer.resize(frames_per_chunk_ * bytes_per_frame_);

    auto notify_error = [&](const std::string& msg) {
        if (!error_callback_) {
            return;
        }
        bool expected = false;
        if (error_notified_.compare_exchange_strong(expected, true, std::memory_order_relaxed)) {
            error_callback_(msg);
        }
    };

    while (running_.load(std::memory_order_relaxed)) {
        const int frames_to_read = static_cast<int>(frames_per_chunk_);
        int rc = snd_pcm_readi(handle_, buffer.data(), frames_to_read);
        if (rc == -EPIPE) {
            xrun_count_.fetch_add(1, std::memory_order_relaxed);
            snd_pcm_prepare(handle_);
            if (!running_.load(std::memory_order_relaxed)) {
                break;
            }
            continue;
        }
        if (rc < 0) {
            if (is_fatal_alsa_error(rc, handle_)) {
                notify_error(std::string("ALSA fatal error: ") + snd_strerror(rc));
                running_.store(false, std::memory_order_relaxed);
                break;
            }
            rc = snd_pcm_recover(handle_, rc, 1);
            if (rc < 0) {
                if (is_fatal_alsa_error(rc, handle_)) {
                    notify_error(std::string("ALSA fatal error: ") + snd_strerror(rc));
                    running_.store(false, std::memory_order_relaxed);
                    break;
                }
                LOG_WARN(std::string("AudioCapture recover failed: ") + snd_strerror(rc));
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
            if (!running_.load(std::memory_order_relaxed)) {
                break;
            }
            continue;
        }
        if (rc == 0) {
            continue;
        }

        const size_t frames_read = static_cast<size_t>(rc);
        const size_t bytes_read = frames_read * bytes_per_frame_;
        const uint64_t now_ns = monotonic_now_ns();
        const uint64_t block_ns = (frames_read * 1000000000ULL) / actual_sample_rate_;
        const uint64_t start_ns = (now_ns > block_ns) ? (now_ns - block_ns) : 0ULL;

        if (soft_gain_ != 1.0f) {
            apply_soft_gain(reinterpret_cast<int16_t*>(buffer.data()), bytes_read / 2, soft_gain_);
        }

        AudioChunk chunk;
        chunk.monotonic_timestamp_ns = start_ns;
        chunk.sample_rate = actual_sample_rate_;
        chunk.channels = actual_channels_;
        chunk.data.assign(buffer.begin(), buffer.begin() + static_cast<long long>(bytes_read));

        if (callback_) {
            callback_(std::move(chunk));
        }
    }
}

}  // namespace CyberCap
