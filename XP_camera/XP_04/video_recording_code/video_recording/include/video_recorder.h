#pragma once

#include <string>
#include <memory>
#include <atomic>
#include <chrono>
#include <thread>
#include <mutex>
#include <queue>
#include <map>
#include <vector>

#include "camera_capture.h"
#include "timestamp_extractor.h"
#include "video_encoder.h"
#include "fail_safe_metadata.h"
#include "unix_socket.h"
#include "config.h"
#include "warmup_frame_gate.h"
#include "audio_capture.h"

namespace CyberCap {

class VideoRecorder {
public:
    VideoRecorder();
    ~VideoRecorder();

    bool init(const std::string& config_path = "/etc/cyber-cap/device_config.yaml");
    void run();
    void stop();
    void start_recording();
    void stop_recording();

private:
    struct CameraStartupResult {
        int camera_id = -1;
        bool ready = false;
        std::string reason;
    };

    DeviceConfig device_config_;
    std::vector<std::unique_ptr<CameraCapture>> cameras_;
    std::map<int, std::string> camera_init_errors_;
    std::vector<CameraConfig> active_session_cameras_;
    std::unique_ptr<VideoEncoder> encoder_;
    std::unique_ptr<FailSafeMetadata> metadata_logger_;
    std::unique_ptr<UnixSocketServer> socket_server_;
    std::unique_ptr<UnixSocketClient> health_client_;
    WarmupFrameGate warmup_gate_;
    std::unique_ptr<AudioCapture> audio_capture_;

    std::atomic<bool> recording_;
    std::atomic<bool> running_;
    std::thread main_thread_;
    std::string current_session_id_;
    std::string env_session_id_;
    bool env_session_used_;
    std::string collector_id_;  // Who started the recording


    std::atomic<bool> audio_fatal_;
    std::mutex audio_error_mutex_;
    std::string audio_error_reason_;

    // Performance tracking
    std::chrono::steady_clock::time_point recording_start_time_;
    uint64_t recording_frame_count_;  // Frames processed in current recording session
    std::chrono::steady_clock::time_point segment_deadline_;
    uint64_t segment_index_ = 0;
    uint64_t session_bytes_accum_ = 0;
    bool segment_enabled_ = false;
    std::string current_record_log_path_;

    // Front camera snapshot for MQTT image_report (written at ~4:50 and ~24:50)
    bool snapshot_4m50_written_ = false;
    bool snapshot_24m50_written_ = false;
    static constexpr const char* SNAPSHOT_PATH = "/tmp/cybercap/front_snapshot.jpg";
    static constexpr const char* SNAPSHOT_TMP_PATH = "/tmp/cybercap/front_snapshot.jpg.tmp";

    // Command queue for thread-safe command handling
    enum class Command { START, STOP, TOGGLE };
    std::queue<Command> command_queue_;
    std::mutex command_mutex_;

    void setup_socket_handlers();
    void main_loop();
    void process_commands();
    bool roll_segment();
    bool open_record_log_for_mcap(const std::string& mcap_path);
    bool open_record_log_for_session_bootstrap(const std::string& session_id);
    void close_record_log();
    std::vector<CameraConfig> build_required_camera_configs() const;
    CameraCapture* find_camera_capture(int camera_id) const;
    bool start_required_cameras_strict(const std::vector<CameraConfig>& required_cameras,
                                       std::vector<CameraCapture*>* started_cameras,
                                       std::vector<CameraStartupResult>* results,
                                       std::string* err);
    void rollback_started_cameras(const std::vector<CameraCapture*>& started_cameras);

    // Health monitor notifications
    void notify_health_recording_started();
    void notify_health_recording_stopped();
    void notify_health_status_update(uint64_t frames, uint64_t bytes);

    // Front camera snapshot for MQTT image_report
    void maybe_write_snapshot(const CameraFrame& frame);
    void cleanup_snapshot();
};

}
