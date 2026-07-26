#pragma once

#include <string>
#include <memory>
#include <atomic>
#include <thread>
#include <queue>
#include <mutex>
#include <condition_variable>
#include <fstream>
#include <map>
#include <deque>

#include "camera_capture.h"
#include "timestamp_extractor.h"
#include "config.h"
#include "mcap_file_metadata.h"
#include "foxglove_schemas.h"
#include "timebase.h"
#include "audio_types.h"
#include "publish_time_first_frame_aligner.h"

// MCAP writer
#include <mcap/writer.hpp>

// Forward declarations for FFmpeg
struct AVCodecContext;
struct AVPacket;
struct AVFrame;
struct SwsContext;
struct AVRational;
struct AVBSFContext;

namespace CyberCap {

// Encoding timestamp mapping:
// - v4l2_timestamp_ns: kernel/driver capture timestamp (often CLOCK_MONOTONIC since boot)
// - mcap_timestamp_ns: Unix epoch timestamp used for MCAP logTime (timeline/seek) and foxglove.CompressedVideo.timestamp
// - embedded_timestamp_us: embedded/QR timestamp extracted from frame (raw microseconds; not necessarily Unix epoch)
//   NOTE: Foxglove 的时间轴通常基于 MCAP logTime（Unix epoch）。我们用 McapTimestampConverter 将
//         v4l2_timestamp_ns 统一映射到 mcap_timestamp_ns（保持单调）。
//         embedded_timestamp_us（32-bit us 计数）可写入 MCAP publishTime（映射到“epoch-ish ns”）用于离线对齐，
//         但不参与时间轴（且可能因解析抖动而非单调）。
// We keep a per-camera FIFO so encoder output packets can be matched to the correct input frame,
// including during flush (encoder delay/buffering).
struct EncodedFrameTimestamps {
    uint64_t v4l2_timestamp_ns = 0;
    uint64_t mcap_timestamp_ns = 0;
    // Embedded timestamp extracted from the frame (raw microseconds from the camera's encoding)
    uint64_t embedded_timestamp_us = 0;
    bool embedded_timestamp_valid = false;
    uint64_t frame_index = 0;  // For debug only
};

struct CameraTrack {
    int camera_id;
    // 解码输入分辨率（来自相机 MJPEG 码流，包含左侧 160px 嵌入区）。
    // 说明：编码输出分辨率可能是裁剪后的（例如 4000->3840），两者必须分离，避免 rkmpp/MPP 申请 buffer 异常。
    int input_width = 0;
    int input_height = 0;
    int width;
    int height;
    int framerate;
    int bitrate_mbps;
    // Number of encoded packets written to MCAP for this camera (used for msg.sequence)
    uint64_t frame_count;
    // Monotonic PTS counter for frames submitted to the encoder
    uint64_t next_pts = 0;

    // Per-camera FIFO to map encoder output packets -> correct timestamps.
    std::deque<EncodedFrameTimestamps> pending_timestamps;
    uint64_t last_v4l2_timestamp_ns = 0;
    uint64_t last_mcap_timestamp_ns = 0;
    uint64_t last_embedded_timestamp_us = 0;
    bool last_embedded_timestamp_valid = false;
    bool timestamp_queue_underflow_logged = false;

    // Map embedded 32-bit microsecond counter -> epoch-ish nanoseconds for MCAP publishTime.
    // This mapping is per-session and per-camera (anchored by the first valid embedded timestamp).
    bool embedded_epoch_initialized = false;
    int64_t embedded_epoch_offset_ns = 0;
    uint32_t embedded_epoch_last_us32 = 0;
    uint64_t embedded_epoch_wrap_count = 0;

    // FFmpeg decoder/encoder contexts (using rkmpp hardware codecs)
    AVCodecContext* decoder_ctx;  // MJPEG decoder (mjpeg_rkmpp or mjpeg)
    AVCodecContext* encoder_ctx;  // HEVC encoder (hevc_rkmpp or libx265)
    bool use_hw_mjpeg_decoder = false;   // True if using mjpeg_rkmpp
    int hw_mjpeg_pix_fmt = -1;           // 硬解输出像素格式（例如 DRM_PRIME）；-1 表示未知/未启用
    AVBSFContext* hevc_bsf_ctx = nullptr;  // Optional: hevc_mp4toannexb (Foxglove AnnexB + VPS/SPS/PPS)
    bool hevc_missing_param_sets_logged = false;  // Log once if keyframes still miss VPS/SPS/PPS

    // Pixel format conversion (if decoder outputs different format than encoder expects)
    SwsContext* sws_ctx;
    AVFrame* decode_frame;         // 软件解码输出（或硬解已下载后的 CPU 帧指针会在 worker 中指向其它 frame）
    AVFrame* hw_decode_frame = nullptr;     // 硬解输出（HW frame）
    AVFrame* hw_download_frame = nullptr;   // 硬解下载到 CPU（优先 NV12）
    AVFrame* encode_frame;         // Frame to encode (after format conversion if needed)

    // swsContext 缓存参数：用于避免每帧重建 swsContext（否则会严重拖慢编码吞吐）
    int sws_src_width = 0;
    int sws_src_height = 0;
    int sws_src_format = -1;
    int sws_dst_width = 0;
    int sws_dst_height = 0;
    int sws_dst_format = -1;

    // MCAP channel ID for this camera
    mcap::ChannelId video_channel_id;
    // Per-camera mapping channel: 1:1 with video messages so offline can align
    // embedded timestamp (QR/embedded area) <-> MCAP timeline (epoch logTime).
    mcap::ChannelId timestamp_map_channel_id = 0;

    // 方案A：按相机并行（per-camera worker）
    std::thread worker_thread;
    std::deque<CameraFrame> frame_queue;
    std::mutex queue_mutex;
    std::condition_variable queue_cv;
    size_t max_queue_frames = 0;  // 每路输入队列上限（约 2 秒缓冲）
    uint64_t input_frame_count = 0;  // 仅用于统计/日志（输入帧计数）

    // 性能统计（单相机 worker 线程内更新，无需 atomic）
    uint64_t stat_decode_us = 0;
    uint64_t stat_hwdownload_us = 0;
    uint64_t stat_hwdecode_frames = 0;
    uint64_t stat_swdecode_frames = 0;
    uint64_t stat_ts_us = 0;
    uint64_t stat_convert_us = 0;
    uint64_t stat_encode_us = 0;
    uint64_t stat_drain_us = 0;
    uint64_t stat_mcap_write_us = 0;

    // RGA 使用统计：用于确认 convert 阶段是否稳定走硬件路径（每路相机 worker 线程内更新，无需 atomic）。
    // 说明：仅当帧满足 need_conversion/need_cropping 时才计入 stat_convert_frames。
    uint64_t stat_convert_frames = 0;
    uint64_t stat_rga_ok_frames = 0;
    uint64_t stat_rga_fallback_frames = 0;
    // convert 细分：用于定位 convert 耗时由哪一段组成（planar 打包 / RGA 排队等待 / RGA 执行）。
    uint64_t stat_rga_pack_frames = 0;      // 发生 planar->contiguous 重新打包的帧数
    uint64_t stat_rga_pack_us = 0;          // planar 打包耗时（CPU memcpy）
    uint64_t stat_rga_lock_wait_us = 0;     // 等待 g_rga_mutex 的时间（多路相机 RGA 资源争用）
    uint64_t stat_rga_exec_us = 0;          // RGA 执行耗时（improcess/imcvtcolor 同步阻塞）
    // 回退原因统计（用于定位为何未走 RGA）
    uint64_t stat_rga_fallback_unsupported_format = 0;
    uint64_t stat_rga_fallback_dst_planar = 0;
    uint64_t stat_rga_fallback_src_pack_failed = 0;
    uint64_t stat_rga_fallback_wrapbuffer_failed = 0;
    uint64_t stat_rga_fallback_improcess_failed = 0;
    uint64_t stat_rga_fallback_other = 0;
    uint64_t rga_fallback_log_count = 0;  // 每路限制回退原因日志刷屏

    // Debug: dump raw HEVC bytestream (AnnexB) per camera for offline inspection.
    // Enabled by env: CYBERCAP_DUMP_H265=1 (optionally CYBERCAP_DUMP_H265_DIR=/path).
    std::unique_ptr<std::ofstream> dump_h265_file;
    uint64_t dump_h265_bytes = 0;

    // Debug: dump pre-encode raw frames (packed, no stride padding) for offline inspection.
    // Enabled by env: CYBERCAP_DUMP_RAW=1 (optionally CYBERCAP_DUMP_RAW_DIR=/path, CYBERCAP_DUMP_RAW_N=1).
    uint32_t dump_raw_limit = 0;  // per camera
    uint32_t dump_raw_count = 0;

    // Plan-B (stage2) helpers:
    // - hw_embedded_strip_frame: CPU buffer for the left 160px luma strip (timestamp/IMU parsing) extracted from HW frames.
    // - use_hw_zero_copy: main path keeps HW buffers (HW->HW RGA -> HW encode) when possible.
    AVFrame* hw_embedded_strip_frame = nullptr;
    AVFrame* hw_encode_cpu_fallback_frame = nullptr;  // Plan-B fallback: CPU NV12 frame, then upload to HW encoder
    bool use_hw_zero_copy = false;
    bool rotate_after_crop_180 = false;
};

class VideoEncoder {
public:
    VideoEncoder(const std::string& output_dir,
                 SyncMode sync_mode = SYNC_MODE_TIGHT,
                 const std::string& mjpeg_hw_decode_policy = "cam0_only",
                 const std::string& crop_rotate_180_policy = "off");
    ~VideoEncoder();

    bool init();
    void set_audio_config(const AudioConfig& cfg);
    void set_synchronization_config(const SynchronizationConfig& cfg);
    bool start_encoding(const std::string& session_id, const std::vector<CameraConfig>& cameras,
                       const McapFileMetadata* file_metadata = nullptr);
    void stop_encoding();
    void encode_frame(const CameraFrame& frame);  // Process single frame immediately
    void enqueue_audio_chunk(AudioChunk&& chunk);
    const std::string& current_output_file() const { return current_output_file_; }
    bool sync_output_file();

    // Statistics
    uint64_t get_bytes_written() const { return bytes_written_.load(std::memory_order_relaxed); }
    uint64_t get_frame_count() const { return frame_count_.load(std::memory_order_relaxed); }
    uint64_t get_dropped_frames() const { return dropped_frames_.load(std::memory_order_relaxed); }
    uint64_t get_dropped_bytes() const { return dropped_bytes_.load(std::memory_order_relaxed); }

    // Sync mode configuration
    void set_sync_mode(SyncMode mode) { sync_mode_ = mode; }
    SyncMode get_sync_mode() const { return sync_mode_; }

    // Debug option for timing timestamp extraction
    void set_debug_timestamp_timing(bool enable) { debug_timestamp_timing_ = enable; }

private:
    std::string output_dir_;
    std::string current_output_file_;
    std::string current_session_id_;
    std::atomic<bool> encoding_;
    std::string mjpeg_hw_decode_policy_;
    std::string crop_rotate_180_policy_;
    int enabled_camera_count_ = 0;

    // Multi-track encoding state
    std::atomic<uint64_t> frame_count_{0};
    std::atomic<uint64_t> bytes_written_;
    std::map<int, CameraTrack> camera_tracks_;  // camera_id -> track info

    // 编码输入队列控制（per-camera queue）：
    // 当编码吞吐 < 采集吞吐时，若队列无界会导致 RAM 持续增长直至 OOM，因此必须设置上限。
    // 注意：每路相机还有自己的 track.max_queue_frames；这里是全局兜底与日志口径。
    size_t max_queue_frames_ = 120;  // 每次 start_encoding() 会按“总输入 FPS × ~2 秒”动态计算
    std::atomic<uint64_t> dropped_frames_{0};
    std::atomic<uint64_t> dropped_bytes_{0};

    // MCAP writer
    std::unique_ptr<mcap::McapWriter> mcap_writer_;
    McapFileMetadata file_metadata_;
    bool file_metadata_valid_ = false;
    mcap::SchemaId video_schema_id_ = 0;  // foxglove.CompressedVideo schema id (protobuf)
    mcap::SchemaId timestamp_map_schema_id_ = 0;  // cyber_cap.VideoTimestampMap schema id (jsonschema)
    mcap::ChannelId imu_channel_id_;
    std::map<int, std::string> camera_topics_;  // camera_id -> MCAP topic
    std::mutex mcap_write_mutex_;  // MCAP writer is not thread-safe
    McapTimestampConverter mcap_time_;
    bool use_embedded_publish_time_ = true;
    bool embedded_publish_time_anchored_ = false;  // default: raw embedded counter (ns)

    // Audio recording (Foxglove RawAudio)
    AudioConfig audio_config_{};
    bool audio_configured_ = false;
    mcap::SchemaId audio_schema_id_ = 0;
    mcap::ChannelId audio_channel_id_ = 0;
    std::deque<AudioChunk> audio_queue_;
    std::mutex audio_mutex_;
    std::condition_variable audio_cv_;
    std::thread audio_thread_;
    std::atomic<bool> audio_running_{false};
    std::atomic<uint64_t> audio_sequence_{0};
    size_t audio_max_queue_chunks_ = 200;
    std::atomic<uint64_t> audio_dropped_chunks_{0};

    // Sync mode and timestamp extraction (for TIGHT mode)
    SyncMode sync_mode_;
    std::unique_ptr<TimestampExtractor> timestamp_extractor_;
    SynchronizationConfig sync_cfg_{};
    PublishTimeFirstFrameAligner publish_align_;

    // Debug timing for timestamp extraction
    bool debug_timestamp_timing_ = false;
    uint64_t ts_extract_count_ = 0;
    uint64_t ts_extract_total_us_ = 0;
    uint64_t ts_extract_max_us_ = 0;
    uint64_t ts_extract_min_us_ = UINT64_MAX;

    void camera_worker_loop(int camera_id);
    std::string generate_output_filename(const std::string& session_id);
    bool process_and_write_frame(CameraFrame& frame);
    bool initialize_mcap();
    void finalize_output();
    bool initialize_camera_track(int camera_id,
                                 int input_width, int input_height,
                                 int encode_width, int encode_height,
                                 int fps, int bitrate_mbps,
                                 bool rotate_after_crop_180);
    bool initialize_audio_channel();
    void start_audio_worker();
    void stop_audio_worker();
    void audio_worker_loop();

    // FFmpeg codec helpers
    AVCodecContext* create_decoder_context(CameraTrack& track, int camera_id, int width, int height);
    AVCodecContext* create_encoder_context(CameraTrack& track, int width, int height, int fps, int bitrate_mbps);
    void cleanup_camera_track(CameraTrack& track);
    bool should_use_hw_mjpeg_decode(int camera_id) const;

    // MCAP writing
    uint64_t embedded_timestamp_to_publish_time_ns(CameraTrack& track,
                                                   uint64_t mcap_timestamp_ns,
                                                   uint64_t embedded_timestamp_us,
                                                   bool embedded_timestamp_valid);
    void write_video_frame_to_mcap(CameraTrack& track, const uint8_t* h265_data, size_t h265_size,
                                   uint64_t mcap_timestamp_ns,
                                   uint64_t v4l2_timestamp_ns,
                                   uint64_t embedded_timestamp_us,
                                   bool embedded_timestamp_valid,
                                   bool is_keyframe = false);
    void write_imu_samples_to_mcap(const std::vector<IMUData>& imu_samples, CameraTrack& track,
                                   uint64_t frame_mcap_timestamp_ns,
                                   uint64_t frame_embedded_timestamp_us,
                                   bool frame_embedded_timestamp_valid);

    // Drain encoder output packets and write to MCAP using per-camera timestamp FIFO.
    void drain_encoder_packets(CameraTrack& track, int camera_id,
                               uint64_t fallback_v4l2_timestamp_ns,
                               uint64_t fallback_mcap_timestamp_ns,
                               uint64_t fallback_embedded_timestamp_us,
                               bool fallback_embedded_timestamp_valid);
};

}
