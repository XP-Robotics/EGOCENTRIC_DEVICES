#pragma once

#include <atomic>
#include <functional>
#include <string>
#include <thread>

#include "audio_types.h"
#include "config.h"

// Forward declare ALSA handle type to keep header light.
struct _snd_pcm;
typedef struct _snd_pcm snd_pcm_t;

namespace CyberCap {

class AudioCapture {
public:
    using AudioCallback = std::function<void(AudioChunk&&)>;
    using ErrorCallback = std::function<void(const std::string&)>;

    AudioCapture();
    ~AudioCapture();

    // Probe whether ALSA device can be opened/configured (no capture thread).
    static bool probe(const AudioConfig& cfg, std::string* err);

    // Prepare device (open/configure) without starting capture thread.
    bool prepare(const AudioConfig& cfg, std::string* err);

    // Start capture thread. Returns false if ALSA open/config fails.
    bool start(const AudioConfig& cfg, AudioCallback cb, ErrorCallback err_cb, std::string* err);
    void stop();
    bool running() const { return running_.load(std::memory_order_relaxed); }

private:
    bool open_device(const AudioConfig& cfg, std::string* err);
    void close_device();
    void capture_loop();

    snd_pcm_t* handle_ = nullptr;
    AudioConfig cfg_{};
    AudioCallback callback_{};
    ErrorCallback error_callback_{};
    std::thread worker_;
    std::atomic<bool> running_{false};
    std::atomic<bool> error_notified_{false};
    std::atomic<uint64_t> xrun_count_{0};

    uint32_t actual_sample_rate_ = 0;
    uint16_t actual_channels_ = 0;
    size_t bytes_per_frame_ = 0;
    size_t frames_per_chunk_ = 0;
    float soft_gain_ = 1.0f;
};

}  // namespace CyberCap
