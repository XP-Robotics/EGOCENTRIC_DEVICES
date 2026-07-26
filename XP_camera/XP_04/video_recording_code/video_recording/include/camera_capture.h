#pragma once

#include <string>
#include <memory>
#include <thread>
#include <atomic>
#include <queue>
#include <mutex>
#include <string>

#include <linux/videodev2.h>
#include "config.h"
#include "timestamp_extractor.h"

namespace CyberCap {

struct CameraFrame {
    int camera_id;
    uint64_t frame_index;           // Sequential frame number from this camera (for debugging)
    uint64_t timestamp_ns;          // V4L2 timestamp (kernel/driver timestamp)
    uint32_t v4l2_flags = 0;        // Snapshot of v4l2_buffer.flags (used for timestamp domain detection)
    uint64_t embedded_timestamp_us; // Embedded timestamp from frame (0 if not extracted)
    bool has_embedded_timestamp;    // Whether embedded_timestamp_us is valid
    uint32_t width;
    uint32_t height;
    uint32_t data_size;
    uint8_t* data;
    int buffer_index;  // Index of the buffer this frame came from
};

struct V4L2Buffer {
    void* start;
    size_t length;
};

class CameraCapture {
public:
    CameraCapture(const std::string& device, int camera_id);
    ~CameraCapture();

    bool init();
    void start();
    bool start_and_wait_ready(std::string* err);
    void stop();
    bool get_frame(CameraFrame& frame);
    void return_frame(CameraFrame& frame);

    void configure(const CameraConfig& config);
    int get_camera_id() const { return camera_id_; }
    int get_width() const { return width_; }
    int get_height() const { return height_; }
    bool is_ready() const { return streaming_active_.load(); }
    std::string last_start_error() const;

private:
    std::string device_;
    int camera_id_;
    int fd_;
    std::atomic<bool> running_;
    std::atomic<bool> streaming_active_;
    std::thread capture_thread_;
    std::queue<CameraFrame> frame_queue_;
    std::mutex queue_mutex_;
    mutable std::mutex state_mutex_;
    std::string last_start_error_;

    // Camera configuration
    int width_;
    int height_;
    int framerate_;
    int pixel_format_;
    int bitrate_mbps_;

    // V4L2 buffers
    V4L2Buffer* buffers_;
    int num_buffers_;

    // Frame index counter (for debugging frame drops)
    uint64_t frame_index_counter_;

    // Timestamp extraction for tight sync mode
    std::unique_ptr<TimestampExtractor> timestamp_extractor_;

    void capture_loop();
    bool prepare_for_streaming();
    bool queue_all_buffers();
    void stop_streaming_if_active();
    void release_buffers();
    void hard_reset();
    void clear_last_start_error();
    void set_last_start_error(const std::string& err);
    bool open_device();
    bool init_mmap();
    bool start_streaming();
    bool stop_streaming();
    void uninit_device();
};

}
