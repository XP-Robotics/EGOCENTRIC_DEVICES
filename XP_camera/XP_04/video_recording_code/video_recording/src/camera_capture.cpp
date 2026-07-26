#include "camera_capture.h"
#include "config.h"
#include "logging.h"
#include "timestamp_extractor.h"
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <string.h>
#include <errno.h>
#include <chrono>

namespace CyberCap {

CameraCapture::CameraCapture(const std::string& device, int camera_id)
    : device_(device), camera_id_(camera_id), fd_(-1), running_(false),
      streaming_active_(false), width_(1920), height_(1080), framerate_(30),
      pixel_format_(V4L2_PIX_FMT_MJPEG), buffers_(nullptr), num_buffers_(0),
      frame_index_counter_(0), bitrate_mbps_(8),
      timestamp_extractor_(std::make_unique<TimestampExtractor>()) {
}

CameraCapture::~CameraCapture() {
    stop();
}

void CameraCapture::configure(const CameraConfig& config) {
    LOG_INFO("Configuring camera " + std::to_string(config.id) + ": " +
             std::to_string(config.width) + "x" + std::to_string(config.height) +
             " @ " + std::to_string(config.framerate) + "fps, bitrate=" +
             std::to_string(config.bitrate_mbps) + "Mbps");

    width_ = config.width;
    height_ = config.height;
    framerate_ = config.framerate;
    bitrate_mbps_ = config.bitrate_mbps;
}

bool CameraCapture::init() {
    LOG_INFO("Initializing camera: " + device_);
    clear_last_start_error();

    if (!open_device()) {
        LOG_ERROR("Failed to open camera device");
        return false;
    }

    if (width_ == 0) {
        width_ = 1920;
        height_ = 1080;
        framerate_ = 30;
        pixel_format_ = V4L2_PIX_FMT_MJPEG;
    }

    // Initialize timestamp extractor for tight sync
    if (timestamp_extractor_ && !timestamp_extractor_->init()) {
        LOG_WARN("Failed to initialize timestamp extractor, embedded timestamps not available");
    }

    if (!init_mmap()) {
        LOG_ERROR("Failed to initialize mmap buffers");
        uninit_device();
        return false;
    }

    // Why: init() is only a preflight validation step. Releasing the device here avoids
    // keeping /dev/video* busy while the daemon is idle, and the real recording start path
    // will reopen and STREAMON again under the strict ready gate.
    hard_reset();
    return true;
}

void CameraCapture::start() {
    std::string err;
    if (!start_and_wait_ready(&err)) {
        if (err.empty()) {
            err = "unknown";
        }
        LOG_ERROR("Camera " + std::to_string(camera_id_) + " failed to reach ready state: " + err);
    }
}

bool CameraCapture::start_and_wait_ready(std::string* err) {
    if (running_) {
        if (streaming_active_) {
            if (err) {
                err->clear();
            }
            return true;
        }
        set_last_start_error("camera thread running but streaming is inactive");
        if (err) {
            *err = last_start_error();
        }
        LOG_WARN("Camera " + std::to_string(camera_id_) + " already running but not ready");
        return false;
    }

    clear_last_start_error();
    if (!prepare_for_streaming()) {
        if (last_start_error().empty()) {
            set_last_start_error("prepare_for_streaming failed");
        }
        if (err) {
            *err = last_start_error();
        }
        LOG_ERROR("Camera " + std::to_string(camera_id_) + " failed to prepare for streaming");
        return false;
    }

    // Why: the recorder's strict start policy defines "ready" as STREAMON success, not the
    // arrival of the first frame. Doing STREAMON synchronously here lets the caller decide
    // whether the whole session may start before any user-visible "recording started" signal.
    if (!start_streaming()) {
        if (last_start_error().empty()) {
            set_last_start_error("VIDIOC_STREAMON failed");
        }
        hard_reset();
        if (err) {
            *err = last_start_error();
        }
        return false;
    }

    running_ = true;
    capture_thread_ = std::thread(&CameraCapture::capture_loop, this);
    LOG_INFO("Camera " + std::to_string(camera_id_) + " ready: STREAMON succeeded");
    if (err) {
        err->clear();
    }
    return true;
}

void CameraCapture::stop() {
    running_ = false;

    if (capture_thread_.joinable()) {
        capture_thread_.join();
    }

    hard_reset();

    // 释放尚未被主循环消费的帧：否则重复 start/stop 可能导致内存泄漏，
    // 甚至把旧 session 的帧“串台”到下一次录制。
    size_t cleared = 0;
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        while (!frame_queue_.empty()) {
            CameraFrame f = frame_queue_.front();
            frame_queue_.pop();
            if (f.data) {
                delete[] f.data;
                f.data = nullptr;
            }
            cleared++;
        }
    }
    if (cleared > 0) {
        LOG_INFO("Camera " + std::to_string(camera_id_) + " stop 时清理 " + std::to_string(cleared) +
                 " 帧（释放残留队列内存）");
    }

    LOG_INFO("Camera " + std::to_string(camera_id_) + " capture stopped");
}

bool CameraCapture::get_frame(CameraFrame& frame) {
    std::unique_lock<std::mutex> lock(queue_mutex_);

    if (frame_queue_.empty()) {
        return false;
    }

    frame = frame_queue_.front();
    frame_queue_.pop();

    return true;
}

void CameraCapture::return_frame(CameraFrame& frame) {
    // Buffers are now re-queued immediately in capture_loop after copying
    // This function is kept for API compatibility but does nothing
    (void)frame;
}

std::string CameraCapture::last_start_error() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return last_start_error_;
}

void CameraCapture::capture_loop() {
    // Why: the strict start gate already performs STREAMON synchronously before launching the
    // capture thread. Keep a defensive fallback for legacy call paths, but do not re-STREAMON
    // when the camera is already ready.
    if (!streaming_active_ && !start_streaming()) {
        LOG_ERROR("Failed to start streaming");
        running_ = false;
        hard_reset();
        return;
    }

    fd_set fds;
    struct timeval tv;
    int r;

    uint64_t last_v4l2_timestamp = 0;
    uint32_t last_v4l2_sequence = 0;
    uint64_t frame_count = 0;
    while (running_) {
        FD_ZERO(&fds);
        FD_SET(fd_, &fds);

        tv.tv_sec = 2;
        tv.tv_usec = 0;

        auto select_start = std::chrono::high_resolution_clock::now();
        r = select(fd_ + 1, &fds, nullptr, nullptr, &tv);
        auto select_end = std::chrono::high_resolution_clock::now();

        if (r == -1) {
            if (errno == EINTR) {
                continue;
            }
            LOG_ERROR("select error: " + std::string(strerror(errno)));
            break;
        }

        if (r == 0) {
            LOG_WARN("Camera " + std::to_string(camera_id_) + " select timeout");
            continue;
        }

        struct v4l2_buffer buf{};
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;

        auto dqbuf_start = std::chrono::high_resolution_clock::now();
        if (ioctl(fd_, VIDIOC_DQBUF, &buf) < 0) {
            if (errno == EAGAIN) {
                continue;
            }
            LOG_ERROR("VIDIOC_DQBUF failed: " + std::string(strerror(errno)));
            break;
        }
        auto dqbuf_end = std::chrono::high_resolution_clock::now();

        if (buf.bytesused > 0) {
            auto frame_process_start = std::chrono::high_resolution_clock::now();
            CameraFrame frame;
            frame.camera_id = camera_id_;
            frame.frame_index = frame_index_counter_++;
            frame.width = width_;
            frame.height = height_;
            frame.buffer_index = buf.index;
            frame.data_size = buf.bytesused;
            frame.timestamp_ns = buf.timestamp.tv_sec * 1000000000ULL + buf.timestamp.tv_usec * 1000ULL;
            frame.v4l2_flags = buf.flags;
            frame.embedded_timestamp_us = 0;  // Not extracted in capture thread; encoder thread extracts after decode
            frame.has_embedded_timestamp = false;

            // Copy frame data FIRST so we can re-queue the V4L2 buffer ASAP
            auto memcpy_start = std::chrono::high_resolution_clock::now();
            frame.data = new uint8_t[buf.bytesused];
            memcpy(frame.data, buffers_[buf.index].start, buf.bytesused);
            auto memcpy_end = std::chrono::high_resolution_clock::now();

            // CRITICAL: Re-queue V4L2 buffer immediately after copying.
            // After VIDIOC_QBUF, ownership returns to the driver; do NOT touch mmap buffer anymore.
            auto qbuf_start = std::chrono::high_resolution_clock::now();
            if (ioctl(fd_, VIDIOC_QBUF, &buf) < 0) {
                LOG_ERROR("VIDIOC_QBUF failed in capture loop: " + std::string(strerror(errno)));
            }
            auto qbuf_end = std::chrono::high_resolution_clock::now();

            // NOTE: Embedded timestamp extraction is intentionally NOT done here.
            // It used to run after QBUF and read from the mmap buffer, which is a data race.
            // Timestamp/IMU extraction happens in the encoder thread after decode.

            // Log frame processing timing every 30 frames
            frame_count++;
            if (frame_count == 1) {
                const bool ts_mono = (buf.flags & V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC) != 0;
                LOG_INFO("Camera " + std::to_string(camera_id_) +
                         " first frame: v4l2_flags=" + std::to_string(buf.flags) +
                         (ts_mono ? " (V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC)" : ""));
            }
            uint64_t v4l2_gap_us = 0;
            if (last_v4l2_timestamp > 0) {
                if (frame.timestamp_ns > last_v4l2_timestamp) {
                    v4l2_gap_us = (frame.timestamp_ns - last_v4l2_timestamp) / 1000;
                }
            }
            last_v4l2_timestamp = frame.timestamp_ns;

            if (frame_count % 30 == 0) {
                auto select_us = std::chrono::duration_cast<std::chrono::microseconds>(select_end - select_start).count();
                auto dqbuf_us = std::chrono::duration_cast<std::chrono::microseconds>(dqbuf_end - dqbuf_start).count();
                auto memcpy_us = std::chrono::duration_cast<std::chrono::microseconds>(memcpy_end - memcpy_start).count();
                auto qbuf_us = std::chrono::duration_cast<std::chrono::microseconds>(qbuf_end - qbuf_start).count();

                // Check V4L2 sequence gap (indicates frames dropped at driver level)
                uint32_t seq_gap = 0;
                if (last_v4l2_sequence > 0 && buf.sequence > last_v4l2_sequence) {
                    seq_gap = buf.sequence - last_v4l2_sequence - 1;
                }
                last_v4l2_sequence = buf.sequence;

                std::string seq_str = (seq_gap > 0) ? " seq_gap=" + std::to_string(seq_gap) : "";

                LOG_INFO("Camera " + std::to_string(camera_id_) + " frame#" + std::to_string(frame.frame_index) +
                         " V4L2_gap=" + std::to_string(v4l2_gap_us) + "us" + seq_str + " | " +
                         "select=" + std::to_string(select_us) + "us " +
                         "dqbuf=" + std::to_string(dqbuf_us) + "us " +
                         "memcpy+qbuf=" + std::to_string(memcpy_us + qbuf_us) + "us, " +
                         "queue_size=" + std::to_string(frame_queue_.size()));

                // Warn if V4L2 gap or sequence gap indicates frame drop
                if (v4l2_gap_us > 50000 || seq_gap > 0) {
                    int dropped_frames = seq_gap > 0 ? seq_gap : static_cast<int>(v4l2_gap_us / 33333);
                    LOG_WARN("Camera " + std::to_string(camera_id_) + " V4L2 gap " + std::to_string(v4l2_gap_us) +
                             "us" + (seq_gap > 0 ? " seq_gap=" + std::to_string(seq_gap) : "") +
                             " suggests ~" + std::to_string(dropped_frames) + " frame(s) dropped at driver level");
                }
            } else {
                // Track sequence for all frames
                if (last_v4l2_sequence > 0 && buf.sequence > last_v4l2_sequence) {
                    uint32_t seq_gap = buf.sequence - last_v4l2_sequence - 1;
                    if (seq_gap > 0) {
                        LOG_WARN("Camera " + std::to_string(camera_id_) + " frame#" + std::to_string(frame.frame_index) +
                                 " V4L2 seq_gap=" + std::to_string(seq_gap) + " (driver dropped " + std::to_string(seq_gap) + " frames)");
                    }
                }
                last_v4l2_sequence = buf.sequence;
            }

            {
                std::lock_guard<std::mutex> lock(queue_mutex_);
                if (frame_queue_.size() > 30) {
                    // Drop oldest frame to prevent memory buildup
                    CameraFrame old_frame = frame_queue_.front();
                    frame_queue_.pop();
                    delete[] old_frame.data;
                    LOG_WARN("Camera " + std::to_string(camera_id_) + " dropping frame, queue full");
                }
                frame_queue_.push(frame);
            }

            // LOG_DEBUG("Camera " + std::to_string(camera_id_) + " captured frame: ts=" +
            //           std::to_string(frame.timestamp_ns) + ", size=" +
            //           std::to_string(frame.data_size));
        } else {
            // Re-queue empty buffer
            if (ioctl(fd_, VIDIOC_QBUF, &buf) < 0) {
                LOG_ERROR("VIDIOC_QBUF failed for empty frame: " + std::string(strerror(errno)));
            }
            LOG_WARN("Camera " + std::to_string(camera_id_) + " captured empty frame");
        }
    }

    stop_streaming_if_active();
}

bool CameraCapture::prepare_for_streaming() {
    // Always reset to a clean state for maximum stability on restart.
    hard_reset();

    if (!open_device()) {
        return false;
    }

    if (!init_mmap()) {
        hard_reset();
        return false;
    }

    return true;
}

bool CameraCapture::queue_all_buffers() {
    if (!buffers_ || num_buffers_ <= 0) {
        set_last_start_error("no V4L2 buffers available for queueing");
        LOG_ERROR("Camera " + std::to_string(camera_id_) + " no buffers to queue");
        return false;
    }

    for (int i = 0; i < num_buffers_; ++i) {
        struct v4l2_buffer buf{};
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = i;
        buf.length = buffers_[i].length;

        if (ioctl(fd_, VIDIOC_QBUF, &buf) < 0) {
            if (errno == EBUSY) {
                continue;
            }
            set_last_start_error("VIDIOC_QBUF failed during queue_all_buffers: " + std::string(strerror(errno)));
            LOG_ERROR("VIDIOC_QBUF failed during queue_all_buffers: " + std::string(strerror(errno)));
            return false;
        }
    }

    return true;
}

void CameraCapture::stop_streaming_if_active() {
    if (!streaming_active_) {
        return;
    }
    stop_streaming();
}

void CameraCapture::release_buffers() {
    if (fd_ >= 0 && num_buffers_ > 0) {
        struct v4l2_requestbuffers req{};
        req.count = 0;
        req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        req.memory = V4L2_MEMORY_MMAP;
        if (ioctl(fd_, VIDIOC_REQBUFS, &req) < 0) {
            LOG_WARN("VIDIOC_REQBUFS(count=0) failed: " + std::string(strerror(errno)));
        }
    }

    if (buffers_) {
        for (int i = 0; i < num_buffers_; ++i) {
            if (buffers_[i].start && buffers_[i].start != MAP_FAILED) {
                munmap(buffers_[i].start, buffers_[i].length);
            }
        }
        delete[] buffers_;
        buffers_ = nullptr;
    }

    num_buffers_ = 0;
}

void CameraCapture::hard_reset() {
    stop_streaming_if_active();
    uninit_device();
    streaming_active_ = false;
}

void CameraCapture::clear_last_start_error() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    last_start_error_.clear();
}

void CameraCapture::set_last_start_error(const std::string& err) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    last_start_error_ = err;
}

bool CameraCapture::open_device() {
    fd_ = open(device_.c_str(), O_RDWR | O_NONBLOCK, 0);
    if (fd_ < 0) {
        set_last_start_error("Cannot open device: " + device_ + " - " + std::string(strerror(errno)));
        LOG_ERROR(last_start_error());
        return false;
    }

    LOG_INFO("Camera " + std::to_string(camera_id_) + " opened: " + device_);
    return true;
}

bool CameraCapture::init_mmap() {
    struct v4l2_capability cap;
    if (ioctl(fd_, VIDIOC_QUERYCAP, &cap) < 0) {
        set_last_start_error("VIDIOC_QUERYCAP failed: " + std::string(strerror(errno)));
        LOG_ERROR(last_start_error());
        return false;
    }

    if (!(cap.capabilities & V4L2_CAP_VIDEO_CAPTURE)) {
        set_last_start_error("Device does not support video capture");
        LOG_ERROR(last_start_error());
        return false;
    }

    struct v4l2_format fmt{};
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.fmt.pix.width = width_;
    fmt.fmt.pix.height = height_;
    fmt.fmt.pix.pixelformat = pixel_format_;
    fmt.fmt.pix.field = V4L2_FIELD_NONE;

    if (ioctl(fd_, VIDIOC_S_FMT, &fmt) < 0) {
        set_last_start_error("Failed to set pixel format: " + std::string(strerror(errno)));
        LOG_ERROR(last_start_error());
        return false;
    }

    width_ = fmt.fmt.pix.width;
    height_ = fmt.fmt.pix.height;

    LOG_INFO("Camera " + std::to_string(camera_id_) + " format set: " +
             std::to_string(width_) + "x" + std::to_string(height_) +
             ", format=MJPEG");

    struct v4l2_streamparm streamparm{};
    streamparm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    streamparm.parm.capture.timeperframe.denominator = framerate_;
    streamparm.parm.capture.timeperframe.numerator = 1;

    if (ioctl(fd_, VIDIOC_S_PARM, &streamparm) < 0) {
        LOG_WARN("Failed to set framerate, using default");
    }

    struct v4l2_requestbuffers req{};
    req.count = 4;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;

    if (ioctl(fd_, VIDIOC_REQBUFS, &req) < 0) {
        set_last_start_error("VIDIOC_REQBUFS failed: " + std::string(strerror(errno)));
        LOG_ERROR(last_start_error());
        return false;
    }

    if (req.count < 2) {
        set_last_start_error("Insufficient buffer memory");
        LOG_ERROR(last_start_error());
        return false;
    }

    num_buffers_ = req.count;
    buffers_ = new V4L2Buffer[num_buffers_]();

    LOG_INFO("Camera " + std::to_string(camera_id_) + " allocated " +
             std::to_string(num_buffers_) + " buffers");

    for (int i = 0; i < num_buffers_; ++i) {
        struct v4l2_buffer buf{};
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = i;

        if (ioctl(fd_, VIDIOC_QUERYBUF, &buf) < 0) {
            set_last_start_error("VIDIOC_QUERYBUF failed: " + std::string(strerror(errno)));
            LOG_ERROR(last_start_error());
            release_buffers();
            return false;
        }

        buffers_[i].length = buf.length;
        buffers_[i].start = mmap(nullptr, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, buf.m.offset);

        if (buffers_[i].start == MAP_FAILED) {
            set_last_start_error("mmap failed: " + std::string(strerror(errno)));
            LOG_ERROR(last_start_error());
            release_buffers();
            return false;
        }
    }

    return true;
}

bool CameraCapture::start_streaming() {
    if (fd_ < 0) {
        set_last_start_error("Camera " + std::to_string(camera_id_) + " device not open");
        LOG_ERROR(last_start_error());
        return false;
    }

    if (!queue_all_buffers()) {
        if (last_start_error().empty()) {
            set_last_start_error("Camera " + std::to_string(camera_id_) + " failed to queue buffers before STREAMON");
        }
        LOG_ERROR("Camera " + std::to_string(camera_id_) + " failed to queue buffers before STREAMON");
        return false;
    }

    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ioctl(fd_, VIDIOC_STREAMON, &type) < 0) {
        set_last_start_error("VIDIOC_STREAMON failed: " + std::string(strerror(errno)));
        LOG_ERROR(last_start_error());
        return false;
    }

    streaming_active_ = true;
    LOG_INFO("Camera " + std::to_string(camera_id_) + " streaming started");
    return true;
}

bool CameraCapture::stop_streaming() {
    if (fd_ < 0) {
        streaming_active_ = false;
        return false;
    }

    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ioctl(fd_, VIDIOC_STREAMOFF, &type) < 0) {
        LOG_WARN("VIDIOC_STREAMOFF failed: " + std::string(strerror(errno)));
    }

    streaming_active_ = false;
    return true;
}

void CameraCapture::uninit_device() {
    release_buffers();

    if (fd_ >= 0) {
        close(fd_);
        fd_ = -1;
    }
}

}
