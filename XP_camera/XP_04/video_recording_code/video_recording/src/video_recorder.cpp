#include "video_recorder.h"
#include "logging.h"
#include "message_protocol.h"
#include "data_dir_manager.h"
#include "recording_state.h"
#include "recording_uuid_session.h"
#include <chrono>
#include <algorithm>
#include <cstdlib>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <thread>
#include <unistd.h>

extern volatile sig_atomic_t g_shutdown_requested;

namespace CyberCap {

// GPIO control for hardware timestamp synchronization
// Aligned with record_cameras2.py:
//   - GPIO HIGH = recording/sync enabled (cameras sync timestamps)
//   - GPIO LOW = not recording (default state)
// This uses the sysfs GPIO interface (/sys/class/gpio)
namespace {

int g_sync_gpio_number = 100;  // GPIO3_A4 on RK platform: 3*32 + 0*8 + 4 = 100
constexpr int GPIO_SETTLE_MS = 50;    // Wait time after setting HIGH for cameras to sync
const std::string SYSFS_GPIO_ROOT = "/sys/class/gpio";

// Track if GPIO has been initialized
bool g_gpio_initialized = false;

void set_sync_gpio_number(int gpio) {
    if (gpio <= 0) {
        LOG_WARN("Invalid sync GPIO (" + std::to_string(gpio) + "), keep " +
                 std::to_string(g_sync_gpio_number));
        return;
    }
    if (g_gpio_initialized && gpio != g_sync_gpio_number) {
        LOG_WARN("Sync GPIO already initialized (" + std::to_string(g_sync_gpio_number) +
                 "), ignore change to " + std::to_string(gpio));
        return;
    }
    g_sync_gpio_number = gpio;
}

bool write_sysfs(const std::string& path, const std::string& value) {
    std::ofstream file(path);
    if (!file.is_open()) {
        LOG_ERROR("Failed to open " + path);
        return false;
    }
    file << value;
    file.flush();
    return file.good();
}

std::string gpio_dir() {
    return SYSFS_GPIO_ROOT + "/gpio" + std::to_string(g_sync_gpio_number);
}

bool gpio_is_exported() {
    std::ifstream check_dir(gpio_dir() + "/direction");
    return check_dir.good();
}

bool gpio_export() {
    if (gpio_is_exported()) {
        LOG_DEBUG("GPIO " + std::to_string(g_sync_gpio_number) + " already exported");
        return true;
    }

    LOG_INFO("Exporting GPIO " + std::to_string(g_sync_gpio_number) + " for sync control");
    std::string export_path = SYSFS_GPIO_ROOT + "/export";
    if (!write_sysfs(export_path, std::to_string(g_sync_gpio_number))) {
        LOG_ERROR("Failed to export GPIO " + std::to_string(g_sync_gpio_number));
        return false;
    }

    // Wait for sysfs to create the directory
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    if (!gpio_is_exported()) {
        LOG_ERROR("GPIO export timeout: gpio" + std::to_string(g_sync_gpio_number) + " not found");
        return false;
    }

    return true;
}

bool gpio_set_direction_out() {
    if (!write_sysfs(gpio_dir() + "/direction", "out")) {
        LOG_ERROR("Failed to set GPIO direction to output");
        return false;
    }
    return true;
}

bool gpio_set_low() {
    if (!write_sysfs(gpio_dir() + "/value", "0")) {
        LOG_ERROR("Failed to set GPIO LOW");
        return false;
    }
    LOG_DEBUG("GPIO " + std::to_string(g_sync_gpio_number) + " set to LOW");
    return true;
}

bool gpio_set_high() {
    if (!write_sysfs(gpio_dir() + "/value", "1")) {
        LOG_ERROR("Failed to set GPIO HIGH");
        return false;
    }
    LOG_DEBUG("GPIO " + std::to_string(g_sync_gpio_number) + " set to HIGH");
    return true;
}

// Initialize GPIO: export, set as output, set LOW (default state)
bool gpio_init() {
    if (g_gpio_initialized) {
        return true;
    }

    if (!gpio_export()) {
        return false;
    }

    if (!gpio_set_direction_out()) {
        return false;
    }

    // Initialize to LOW (not recording)
    if (!gpio_set_low()) {
        return false;
    }

    g_gpio_initialized = true;
    LOG_INFO("GPIO " + std::to_string(g_sync_gpio_number) + " initialized (LOW = not recording)");
    return true;
}

// Start sync: set HIGH and wait for cameras to settle
// Returns true if successful
bool gpio_start_sync() {
    if (!g_gpio_initialized) {
        if (!gpio_init()) {
            return false;
        }
    }

    // Ensure LOW first for clean rising edge
    gpio_set_low();
    std::this_thread::sleep_for(std::chrono::milliseconds(1));

    // Set HIGH - cameras will sync on rising edge and stay synced while HIGH
    if (!gpio_set_high()) {
        return false;
    }

    // Wait for cameras to establish sync
    if (GPIO_SETTLE_MS > 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(GPIO_SETTLE_MS));
    }

    LOG_INFO("GPIO " + std::to_string(g_sync_gpio_number) + " set HIGH (sync enabled, waited " +
             std::to_string(GPIO_SETTLE_MS) + "ms for settle)");
    return true;
}

// Stop sync: set LOW
bool gpio_stop_sync() {
    if (!g_gpio_initialized) {
        return true;  // Nothing to do if not initialized
    }

    if (!gpio_set_low()) {
        return false;
    }

    LOG_INFO("GPIO " + std::to_string(g_sync_gpio_number) + " set LOW (sync disabled)");
    return true;
}

bool is_mount_point_active(const std::string& mount_point) {
    if (mount_point.empty()) {
        return true;
    }
    std::ifstream mounts("/proc/mounts");
    if (!mounts.is_open()) {
        return false;
    }
    std::string line;
    while (std::getline(mounts, line)) {
        std::istringstream iss(line);
        std::string device;
        std::string mount;
        if (!(iss >> device >> mount)) {
            continue;
        }
        if (mount == mount_point) {
            return true;
        }
    }
    return false;
}

bool path_is_under(const std::string& parent, const std::string& path) {
    if (parent.empty()) {
        return true;
    }
    if (path == parent) {
        return true;
    }
    if (path.size() <= parent.size()) {
        return false;
    }
    if (path.compare(0, parent.size(), parent) != 0) {
        return false;
    }
    return path[parent.size()] == '/';
}

bool env_is_set(const char* name) {
    const char* value = std::getenv(name);
    return value != nullptr && value[0] != '\0';
}

void apply_recording_env_overrides(const RecordingConfig& recording) {
    if (recording.enable_hw_zero_copy.has_value() && !env_is_set("CYBERCAP_ENABLE_HW_ZERO_COPY")) {
        const char* value = recording.enable_hw_zero_copy.value() ? "1" : "0";
        setenv("CYBERCAP_ENABLE_HW_ZERO_COPY", value, 1);
        LOG_INFO("YAML override: CYBERCAP_ENABLE_HW_ZERO_COPY=" + std::string(value));
    }

    if (recording.hevc_hw_pool.has_value() && !env_is_set("CYBERCAP_HEVC_HW_POOL")) {
        const std::string value = std::to_string(recording.hevc_hw_pool.value());
        setenv("CYBERCAP_HEVC_HW_POOL", value.c_str(), 1);
        LOG_INFO("YAML override: CYBERCAP_HEVC_HW_POOL=" + value);
    }

    if (recording.disable_rga.has_value() && !env_is_set("CYBERCAP_DISABLE_RGA")) {
        const char* value = recording.disable_rga.value() ? "1" : "0";
        setenv("CYBERCAP_DISABLE_RGA", value, 1);
        LOG_INFO("YAML override: CYBERCAP_DISABLE_RGA=" + std::string(value));
    }
}

}  // anonymous namespace

VideoRecorder::VideoRecorder()
    : recording_(false),
      running_(false),
      env_session_used_(false),
      audio_fatal_(false) {
}

VideoRecorder::~VideoRecorder() {
    stop();
}

bool VideoRecorder::init(const std::string& config_path) {
    LOG_INFO("Initializing video recorder");

    // Load device configuration from file
    if (!device_config_.load(config_path)) {
        LOG_ERROR("Failed to load device configuration from: " + config_path);
        return false;
    }

    // Validate configuration
    if (!device_config_.validate()) {
        LOG_ERROR("Device configuration validation failed");
        return false;
    }

    LOG_INFO("Device ID: " + device_config_.id + ", HW version: " + device_config_.hardware_version);
    LOG_INFO("Recording format: " + device_config_.recording.format);
    LOG_INFO("Output directory: " + device_config_.recording.output_dir);
    set_sync_gpio_number(device_config_.recording.sync_gpio);
    LOG_INFO("Sync GPIO: " + std::to_string(device_config_.recording.sync_gpio));
    apply_recording_env_overrides(device_config_.recording);

    const char* env_session = std::getenv("CYBERCAP_SESSION_ID");
    if (env_session && env_session[0]) {
        env_session_id_ = env_session;
        env_session_used_ = false;
        LOG_INFO("Session ID from env: " + env_session_id_);
    }

    // Initialize cameras based on configuration
    LOG_INFO("Found " + std::to_string(device_config_.cameras.size()) + " cameras in config");
    camera_init_errors_.clear();

    for (const auto& cam_config : device_config_.cameras) {
        if (!cam_config.enabled) {
            LOG_INFO("Camera " + std::to_string(cam_config.id) + " (" + cam_config.device + ") disabled, skipping");
            continue;
        }

        LOG_INFO("Initializing camera " + std::to_string(cam_config.id) + " (" + cam_config.device + "): " +
                 std::to_string(cam_config.width) + "x" + std::to_string(cam_config.height) +
                 " @ " + std::to_string(cam_config.framerate) + "fps, " +
                 std::to_string(cam_config.bitrate_mbps) + "Mbps, " +
                 "stereo_pair=" + std::to_string(cam_config.stereo_pair_id));

        auto camera = std::make_unique<CameraCapture>(cam_config.device, cam_config.id);
        camera->configure(cam_config);

        if (!camera->init()) {
            std::string reason = camera->last_start_error();
            if (reason.empty()) {
                reason = "unknown";
            }
            camera_init_errors_[cam_config.id] = reason;
            // Why: keep the process alive and retain the camera object so a later START command
            // can re-attempt the strict ready gate after transient USB/driver issues recover.
            LOG_ERROR("Camera " + std::to_string(cam_config.id) + " preflight failed at " +
                      cam_config.device + ", strict-start will block recording until it is ready: " +
                      reason);
        } else {
            camera_init_errors_.erase(cam_config.id);
            LOG_INFO("Camera " + std::to_string(cam_config.id) + " preflight validated successfully");
        }

        cameras_.push_back(std::move(camera));
    }

    if (cameras_.empty()) {
        LOG_ERROR("No enabled camera capture objects created");
        return false;
    }

    LOG_INFO("Prepared " + std::to_string(cameras_.size()) +
             " enabled camera capture objects for strict ready gating");

    // Initialize video encoder (no frame sync - frames written immediately)
    encoder_ = std::make_unique<VideoEncoder>(
        device_config_.recording.output_dir,
        SYNC_MODE_TIGHT,  // Always use tight mode for timestamp extraction
        device_config_.recording.mjpeg_hw_decode_policy,
        device_config_.recording.crop_rotate_180_policy
    );
    if (!encoder_->init()) {
        LOG_ERROR("Failed to initialize video encoder");
        return false;
    }
    encoder_->set_synchronization_config(device_config_.recording.synchronization);
    encoder_->set_audio_config(device_config_.audio);
    audio_capture_ = std::make_unique<AudioCapture>();
    if (device_config_.audio.enabled) {
        LOG_INFO("Audio enabled: device=" + device_config_.audio.alsa_device +
                 " required=" + std::string(device_config_.audio.required ? "true" : "false") +
                 " rate=" + std::to_string(device_config_.audio.sample_rate) +
                 " ch=" + std::to_string(device_config_.audio.channels) +
                 " chunk_ms=" + std::to_string(device_config_.audio.chunk_ms));
    }

    // Enable debug timing for timestamp extraction if configured
    if (device_config_.recording.synchronization.debug_timestamp_timing) {
        encoder_->set_debug_timestamp_timing(true);
        LOG_INFO("Debug: timestamp extraction timing enabled");
    }
    LOG_INFO("Video encoder initialized (MCAP mode - no frame sync)");

    // TODO: Initialize fail-safe metadata logger
    // metadata_logger_ = std::make_unique<FailSafeMetadata>(...);

    // Initialize Unix socket server for command handling
    socket_server_ = std::make_unique<UnixSocketServer>("/tmp/datacollect/video.sock");
    setup_socket_handlers();

    if (!socket_server_->start()) {
        LOG_ERROR("Failed to start Unix socket server");
        return false;
    }
    LOG_INFO("Unix socket server started at /tmp/datacollect/video.sock");

    // Initialize health monitor client (connection is made on-demand per message)
    health_client_ = std::make_unique<UnixSocketClient>("/tmp/datacollect/health.sock");

    // TODO: Recover any orphaned files from previous runs

    LOG_INFO("Video recorder initialization complete");
    return true;
}

void VideoRecorder::run() {
    running_ = true;
    main_thread_ = std::thread(&VideoRecorder::main_loop, this);
    main_thread_.join();
}

void VideoRecorder::stop() {
    LOG_INFO("Stopping video recorder");

    running_ = false;

    // Stop recording if active
    if (recording_) {
        stop_recording();
    }

    if (audio_capture_) {
        audio_capture_->stop();
    }

    // Ensure GPIO is set LOW on shutdown (aligned with record_cameras2.py)
    // This handles cases where recording was interrupted or process is terminating
    gpio_stop_sync();

    // Wait for main loop to finish
    if (main_thread_.joinable()) {
        main_thread_.join();
    }

    // Stop all cameras (if not already stopped)
    for (auto& camera : cameras_) {
        camera->stop();
    }

    // Stop encoder (if not already stopped)
    if (encoder_) {
        encoder_->stop_encoding();
    }

    // TODO: Flush metadata logger
    // if (metadata_logger_) {
    //     metadata_logger_->flush();
    // }

    // Close Unix socket server
    if (socket_server_) {
        socket_server_->stop();
    }

    LOG_INFO("Video recorder stopped");
}

void VideoRecorder::start_recording() {
    LOG_INFO("Starting recording");

    if (recording_) {
        LOG_WARN("Already recording, ignoring start request");
        return;
    }

    audio_fatal_.store(false, std::memory_order_relaxed);
    {
        std::lock_guard<std::mutex> lock(audio_error_mutex_);
        audio_error_reason_.clear();
    }

    if (device_config_.recording.require_sd_mount) {
        std::string mount_point = device_config_.recording.sd_mount_point;
        while (mount_point.size() > 1 && mount_point.back() == '/') {
            mount_point.pop_back();
        }
        if (!is_mount_point_active(mount_point)) {
            LOG_WARN("SD not mounted at " + mount_point + ", refuse to start recording");
            return;
        }
        if (!path_is_under(mount_point, device_config_.recording.output_dir)) {
            LOG_WARN("Output directory is not under mount point: output_dir=" +
                     device_config_.recording.output_dir + ", mount_point=" + mount_point);
        }
    }

    {
        std::string err;
        if (!ensure_datacollect_layout("/data/datacollect", &err)) {
            LOG_WARN("Data directory init failed: " + err);
        }
        if (!ensure_writable_dir(device_config_.recording.output_dir, &err)) {
            LOG_WARN("Output directory not writable: " + err);
            return;
        }
    }

    bool audio_prepared = false;
    if (device_config_.audio.enabled && audio_capture_) {
        std::string err;
        if (!audio_capture_->prepare(device_config_.audio, &err)) {
            if (device_config_.audio.required) {
                LOG_ERROR("Audio required but device not available: " + err);
                audio_capture_->stop();
                return;
            }
            LOG_WARN("Audio disabled for this session: " + err);
        } else {
            audio_prepared = true;
        }
    }

    if (!env_session_id_.empty() && !env_session_used_) {
        current_session_id_ = env_session_id_;
        LOG_INFO("Session ID (env): " + current_session_id_);
    } else {
        // Generate unique session ID (timestamp-based)
        auto now = std::chrono::system_clock::now();
        auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            now.time_since_epoch()
        );
        current_session_id_ = device_config_.id + "_" + std::to_string(now_ms.count());
        LOG_INFO("Session ID: " + current_session_id_);
    }

    if (!open_record_log_for_session_bootstrap(current_session_id_)) {
        LOG_WARN("Failed to open bootstrap record log for session: " + current_session_id_);
    }

    active_session_cameras_ = build_required_camera_configs();
    std::vector<int> camera_ids;
    camera_ids.reserve(active_session_cameras_.size());
    for (const auto& camera_cfg : active_session_cameras_) {
        camera_ids.push_back(camera_cfg.id);
    }
    warmup_gate_.reset(current_session_id_, camera_ids, device_config_.recording.warmup);
    if (warmup_gate_.enabled()) {
        std::stringstream warmup_msg;
        warmup_msg << "Warmup drop frames:";
        for (size_t i = 0; i < camera_ids.size(); ++i) {
            int camera_id = camera_ids[i];
            if (i == 0) {
                warmup_msg << " ";
            } else {
                warmup_msg << ", ";
            }
            warmup_msg << "cam" << camera_id << "=" << warmup_gate_.target_drop_frames(camera_id);
        }
        LOG_INFO(warmup_msg.str());
    } else {
        LOG_INFO("Warmup drop disabled");
    }

    // TODO: Create recording session in SQLite database
    // metadata_logger_->create_session(current_session_id_);

    segment_enabled_ = device_config_.recording.segment_duration_min > 0;
    segment_index_ = 0;
    session_bytes_accum_ = 0;

    // Start video encoder with new session ID and camera configs
    McapFileMetadata file_meta;
    McapFileMetadata* file_meta_ptr = nullptr;
    if (device_config_.recording.mcap_file_metadata.enabled) {
        std::string meta_warn;
        if (!build_mcap_file_metadata(device_config_, &file_meta, &meta_warn)) {
            if (meta_warn.empty()) {
                meta_warn = "unknown";
            }
            LOG_ERROR("MCAP file metadata build failed: " + meta_warn);
            if (audio_capture_) {
                audio_capture_->stop();
            }
            active_session_cameras_.clear();
            close_record_log();
            return;
        }
        if (!meta_warn.empty()) {
            LOG_WARN("MCAP file metadata: " + meta_warn);
        }

        apply_recording_uuid(&file_meta, build_recording_uuid());
        apply_recording_session(&file_meta, build_recording_session(segment_index_));

        file_meta_ptr = &file_meta;
    }

    // Why: panel feedback and recording.state must only move to "active" after every enabled
    // camera has passed STREAMON. This avoids partial recordings that look successful to users.
    LOG_INFO("Strict start gate: all " + std::to_string(active_session_cameras_.size()) +
             " enabled camera(s) must reach ready (STREAMON succeeded)");

    bool gpio_sync_enabled = false;
    if (!gpio_start_sync()) {
        LOG_WARN("Failed to enable GPIO sync before strict ready gate - timestamp sync may not work");
    } else {
        gpio_sync_enabled = true;
    }

    std::vector<CameraCapture*> started_cameras;
    std::vector<CameraStartupResult> startup_results;
    std::string strict_gate_error;
    if (!start_required_cameras_strict(active_session_cameras_, &started_cameras, &startup_results,
                                       &strict_gate_error)) {
        for (const auto& result : startup_results) {
            if (result.ready) {
                LOG_INFO("Camera " + std::to_string(result.camera_id) + " strict-ready result: " +
                         result.reason);
            } else {
                LOG_ERROR("Camera " + std::to_string(result.camera_id) + " strict-ready result: " +
                          result.reason);
            }
        }
        LOG_ERROR("Strict start gate failed for session " + current_session_id_ + ": " +
                  strict_gate_error);
        rollback_started_cameras(started_cameras);
        if (gpio_sync_enabled) {
            gpio_stop_sync();
        }
        if (audio_capture_) {
            audio_capture_->stop();
        }
        active_session_cameras_.clear();
        close_record_log();
        return;
    }

    for (const auto& result : startup_results) {
        LOG_INFO("Camera " + std::to_string(result.camera_id) + " strict-ready result: " +
                 result.reason);
    }

    if (!encoder_->start_encoding(current_session_id_, active_session_cameras_, file_meta_ptr)) {
        LOG_ERROR("Failed to start encoder for session: " + current_session_id_);
        rollback_started_cameras(started_cameras);
        if (gpio_sync_enabled) {
            gpio_stop_sync();
        }
        if (audio_capture_) {
            audio_capture_->stop();
        }
        active_session_cameras_.clear();
        close_record_log();
        return;
    }
    LOG_INFO("Encoder started for session: " + current_session_id_);
    if (!open_record_log_for_mcap(encoder_->current_output_file())) {
        LOG_WARN("Failed to open record log for initial segment");
    }
    for (const auto& result : startup_results) {
        LOG_INFO("Camera " + std::to_string(result.camera_id) +
                 " strict-ready confirmed for recording log: " + result.reason);
    }

    if (device_config_.audio.enabled && audio_capture_ && audio_prepared) {
        std::string err;
        bool ok = audio_capture_->start(
            device_config_.audio,
            [this](AudioChunk&& chunk) {
                if (encoder_) {
                    encoder_->enqueue_audio_chunk(std::move(chunk));
                }
            },
            [this](const std::string& reason) {
                {
                    std::lock_guard<std::mutex> lock(audio_error_mutex_);
                    audio_error_reason_ = reason;
                }
                audio_fatal_.store(true, std::memory_order_relaxed);
            },
            &err
        );
        if (!ok) {
            if (device_config_.audio.required) {
                LOG_ERROR("Audio required but failed to start: " + err);
                encoder_->stop_encoding();
                rollback_started_cameras(started_cameras);
                if (gpio_sync_enabled) {
                    gpio_stop_sync();
                }
                audio_capture_->stop();
                active_session_cameras_.clear();
                close_record_log();
                return;
            }
            LOG_WARN("Audio disabled for this session: " + err);
        }
    }

    // Initialize performance tracking
    recording_frame_count_ = 0;
    recording_start_time_ = std::chrono::steady_clock::now();
    snapshot_4m50_written_ = false;
    snapshot_24m50_written_ = false;
    if (segment_enabled_) {
        const int minutes = std::max(1, device_config_.recording.segment_duration_min);
        segment_deadline_ = recording_start_time_ + std::chrono::minutes(minutes);
        LOG_INFO("Segment rollover enabled: every " + std::to_string(minutes) + " min");
    }

    // TODO: Update display via Unix socket (send to hardware_interface)
    // TODO: Play beep sound for user feedback

    recording_ = true;
    if (!env_session_id_.empty() && current_session_id_ == env_session_id_) {
        env_session_used_ = true;
    }
    LOG_INFO("Recording started successfully");

    {
        RecordingState state;
        state.active = true;
        state.session_id = current_session_id_;
        state.pid = static_cast<int>(::getpid());
        state.segment_index = segment_index_;
        std::string err;
        if (!write_recording_state(state, &err)) {
            LOG_WARN("Failed to write recording state: " + err);
        }
    }

    // Notify health monitor
    notify_health_recording_started();
}

void VideoRecorder::stop_recording() {
    LOG_INFO("Stopping recording");

    if (!recording_) {
        LOG_WARN("Not recording, ignoring stop request");
        return;
    }

    recording_ = false;

    if (audio_capture_) {
        audio_capture_->stop();
    }

    // Disable GPIO sync signal
    gpio_stop_sync();

    // Stop all camera capture threads
    for (auto& camera : cameras_) {
        camera->stop();
        LOG_INFO("Camera " + std::to_string(camera->get_camera_id()) + " capture stopped");
    }

    // Stop video encoder
    encoder_->stop_encoding();
    LOG_INFO("Encoder stopped");

    // Only clear recording.state after MCAP close + durable flush.
    // hardware_interface uses this state file as the source of "recording stopped" buzzer.
    if (encoder_ && !encoder_->sync_output_file()) {
        LOG_WARN("MCAP sync failed; proceeding to clear recording state for stop completion");
    }

    {
        std::string err;
        if (!clear_recording_state(&err)) {
            LOG_WARN("Failed to clear recording state: " + err);
        }
    }

    // TODO: Update recording session in SQLite (end_time, status)
    // metadata_logger_->finalize_session(current_session_id_);

    // TODO: Flush metadata to disk (fsync)
    // metadata_logger_->flush();

    // Final pipeline performance summary
    auto recording_end_time = std::chrono::steady_clock::now();
    double total_elapsed = std::chrono::duration<double>(
        recording_end_time - recording_start_time_).count();

    double avg_fps = recording_frame_count_ / total_elapsed;
    const uint64_t total_bytes = session_bytes_accum_ + encoder_->get_bytes_written();
    double avg_bitrate = (total_bytes * 8.0) / total_elapsed / 1000000.0;

    std::stringstream time_str, fps_str, bitrate_str;
    time_str << std::fixed << std::setprecision(2) << total_elapsed;
    fps_str << std::fixed << std::setprecision(1) << avg_fps;
    bitrate_str << std::fixed << std::setprecision(2) << avg_bitrate;

    LOG_INFO("=== Pipeline Summary ===");
    LOG_INFO("Duration: " + time_str.str() + "s");
    LOG_INFO("Frame rate: " + std::to_string(recording_frame_count_) + " frames (" +
             fps_str.str() + " fps avg)");
    LOG_INFO("Output: " + std::to_string(total_bytes) + " bytes (" +
             bitrate_str.str() + " Mbps avg)");

    if (device_config_.recording.warmup.log_summary) {
        WarmupStats warmup_stats = warmup_gate_.stats();
        if (warmup_gate_.enabled() || warmup_stats.total_dropped > 0) {
            std::stringstream warmup_msg;
            warmup_msg << "Warmup dropped: total=" << warmup_stats.total_dropped;
            for (const auto& entry : warmup_stats.dropped_per_camera) {
                warmup_msg << " cam" << entry.first << "=" << entry.second;
            }
            LOG_INFO(warmup_msg.str());
        }
    }

    // TODO: Update display via Unix socket

    // Notify health monitor
    notify_health_recording_stopped();

    cleanup_snapshot();
    active_session_cameras_.clear();

    LOG_INFO("Recording stopped successfully, session: " + current_session_id_);
    close_record_log();

}

void VideoRecorder::maybe_write_snapshot(const CameraFrame& frame) {
    if (frame.camera_id != 0 || !frame.data || frame.data_size == 0)
        return;

    auto elapsed = std::chrono::steady_clock::now() - recording_start_time_;
    auto secs = std::chrono::duration_cast<std::chrono::seconds>(elapsed).count();

    bool should_write = false;
    if (!snapshot_4m50_written_ && secs >= 290 && secs < 300) {
        snapshot_4m50_written_ = true;
        should_write = true;
    } else if (!snapshot_24m50_written_ && secs >= 1490 && secs < 1500) {
        snapshot_24m50_written_ = true;
        should_write = true;
    }

    if (!should_write)
        return;

    std::filesystem::create_directories("/tmp/cybercap");

    std::ofstream ofs(SNAPSHOT_TMP_PATH, std::ios::binary | std::ios::trunc);
    if (!ofs) {
        LOG_WARN("Failed to open snapshot tmp file for writing");
        return;
    }
    ofs.write(reinterpret_cast<const char*>(frame.data), frame.data_size);
    ofs.close();

    if (std::rename(SNAPSHOT_TMP_PATH, SNAPSHOT_PATH) != 0) {
        LOG_WARN("Failed to rename snapshot tmp -> final");
        return;
    }

    LOG_INFO("Front camera snapshot written (" + std::to_string(frame.data_size) +
             " bytes, elapsed " + std::to_string(secs) + "s)");
}

void VideoRecorder::cleanup_snapshot() {
    std::error_code ec;
    std::filesystem::remove(SNAPSHOT_PATH, ec);
    std::filesystem::remove(SNAPSHOT_TMP_PATH, ec);
    snapshot_4m50_written_ = false;
    snapshot_24m50_written_ = false;
}

void VideoRecorder::setup_socket_handlers() {
    socket_server_->set_message_handler([this](const message::Message& msg) {
        LOG_DEBUG("Received message: type=" + std::to_string(static_cast<int>(msg.type)) +
                  ", source=" + std::to_string(static_cast<int>(msg.source)));

        // Queue commands instead of executing directly to avoid blocking socket thread
        std::lock_guard<std::mutex> lock(command_mutex_);

        if (msg.type == message::MessageType::COMMAND) {
            std::string command = msg.payload.value("command", "");
            LOG_INFO("Received command: " + command);

            if (command == message::commands::START_RECORDING) {
                collector_id_ = msg.payload.value("collector_id", "unknown");
                command_queue_.push(Command::START);
            } else if (command == message::commands::STOP_RECORDING) {
                command_queue_.push(Command::STOP);
            } else {
                LOG_WARN("Unknown command: " + command);
            }
        } else if (msg.type == message::MessageType::EVENT) {
            std::string event = msg.payload.value("event", "");

            // Handle button press event (from hardware interface)
            if (event == message::events::BUTTON_PRESS) {
                std::string press_type = msg.payload.value("press_type", "short");
                LOG_INFO("Button press event: " + press_type);
                collector_id_ = msg.payload.value("collector_id", "button");
                command_queue_.push(Command::TOGGLE);
            }
        }
    });
}

void VideoRecorder::process_commands() {
    std::lock_guard<std::mutex> lock(command_mutex_);

    while (!command_queue_.empty()) {
        Command cmd = command_queue_.front();
        command_queue_.pop();

        switch (cmd) {
            case Command::START:
                if (!recording_) {
                    start_recording();
                }
                break;
            case Command::STOP:
                if (recording_) {
                    stop_recording();
                }
                break;
            case Command::TOGGLE:
                if (recording_) {
                    stop_recording();
                } else {
                    start_recording();
                }
                break;
        }
    }
}

bool VideoRecorder::open_record_log_for_mcap(const std::string& mcap_path) {
    if (mcap_path.empty()) {
        return false;
    }

    std::string log_dir;
    const char* record_log_file = std::getenv("CYBERCAP_RECORD_LOG_FILE");
    if (record_log_file && record_log_file[0]) {
        std::filesystem::path env_path(record_log_file);
        if (!env_path.parent_path().empty()) {
            log_dir = env_path.parent_path().string();
        }
    }
    if (log_dir.empty()) {
        log_dir = "/home/cat/log/cyber-cap/record";
    }

    std::filesystem::path mcap_fs(mcap_path);
    const std::string stem = mcap_fs.stem().string();
    if (stem.empty()) {
        return false;
    }

    std::filesystem::path log_path = std::filesystem::path(log_dir) / (stem + ".log");
    const std::string log_path_str = log_path.string();
    if (!current_record_log_path_.empty() && current_record_log_path_ == log_path_str) {
        return true;
    }

    Logger::FileSinkOptions opt;
    opt.level = Logger::Level::INFO;
    opt.truncate = true;
    if (!Logger::open_file_sink(log_path_str, opt)) {
        LOG_WARN("Failed to open record log file: " + log_path_str);
        return false;
    }

    current_record_log_path_ = log_path_str;
    LOG_INFO("Record log opened: " + current_record_log_path_);
    return true;
}

bool VideoRecorder::open_record_log_for_session_bootstrap(const std::string& session_id) {
    if (session_id.empty()) {
        return false;
    }

    std::string log_path_str;
    const char* record_log_file = std::getenv("CYBERCAP_RECORD_LOG_FILE");
    if (record_log_file && record_log_file[0]) {
        log_path_str = record_log_file;
    } else {
        log_path_str = "/home/cat/log/cyber-cap/record/device_" + session_id + "_prestart.log";
    }

    if (!current_record_log_path_.empty() && current_record_log_path_ == log_path_str) {
        return true;
    }

    Logger::FileSinkOptions opt;
    opt.level = Logger::Level::INFO;
    opt.truncate = true;
    if (!Logger::open_file_sink(log_path_str, opt)) {
        LOG_WARN("Failed to open bootstrap record log file: " + log_path_str);
        return false;
    }

    current_record_log_path_ = log_path_str;
    LOG_INFO("Bootstrap record log opened: " + current_record_log_path_);
    return true;
}

void VideoRecorder::close_record_log() {
    if (current_record_log_path_.empty()) {
        return;
    }
    LOG_INFO("Record log closed: " + current_record_log_path_);
    current_record_log_path_.clear();
    Logger::close_file_sink();
}

std::vector<CameraConfig> VideoRecorder::build_required_camera_configs() const {
    std::vector<CameraConfig> required_cameras;
    for (const auto& cam : device_config_.cameras) {
        if (cam.enabled) {
            required_cameras.push_back(cam);
        }
    }
    return required_cameras;
}

CameraCapture* VideoRecorder::find_camera_capture(int camera_id) const {
    for (const auto& camera : cameras_) {
        if (camera && camera->get_camera_id() == camera_id) {
            return camera.get();
        }
    }
    return nullptr;
}

bool VideoRecorder::start_required_cameras_strict(const std::vector<CameraConfig>& required_cameras,
                                                  std::vector<CameraCapture*>* started_cameras,
                                                  std::vector<CameraStartupResult>* results,
                                                  std::string* err) {
    if (started_cameras) {
        started_cameras->clear();
    }
    if (results) {
        results->clear();
    }

    for (const auto& cam_config : required_cameras) {
        CameraStartupResult result;
        result.camera_id = cam_config.id;

        CameraCapture* camera = find_camera_capture(cam_config.id);
        if (!camera) {
            auto it = camera_init_errors_.find(cam_config.id);
            result.reason = (it != camera_init_errors_.end() && !it->second.empty())
                                ? it->second
                                : "camera capture object missing";
            if (results) {
                results->push_back(result);
            }
            if (err) {
                *err = "Required camera " + std::to_string(cam_config.id) +
                       " is unavailable before start: " + result.reason;
            }
            return false;
        }

        std::string start_err;
        if (!camera->start_and_wait_ready(&start_err)) {
            if (start_err.empty()) {
                start_err = camera->last_start_error();
            }
            if (start_err.empty()) {
                start_err = "unknown";
            }
            camera_init_errors_[cam_config.id] = start_err;
            result.reason = start_err;
            if (results) {
                results->push_back(result);
            }
            if (err) {
                *err = "Required camera " + std::to_string(cam_config.id) +
                       " failed strict ready gate: " + start_err;
            }
            return false;
        }

        camera_init_errors_.erase(cam_config.id);
        result.ready = true;
        result.reason = "STREAMON succeeded";
        if (results) {
            results->push_back(result);
        }
        if (started_cameras) {
            started_cameras->push_back(camera);
        }
    }

    if (err) {
        err->clear();
    }
    return true;
}

void VideoRecorder::rollback_started_cameras(const std::vector<CameraCapture*>& started_cameras) {
    // Why: strict-start may fail halfway through the enabled camera set. Rolling back every
    // camera that already reached STREAMON keeps the next START attempt deterministic and
    // prevents a half-open session from leaking buffers or leaving GPIO sync active.
    for (auto it = started_cameras.rbegin(); it != started_cameras.rend(); ++it) {
        if (*it) {
            (*it)->stop();
            LOG_INFO("Camera " + std::to_string((*it)->get_camera_id()) +
                     " rolled back after strict-start failure");
        }
    }
}

bool VideoRecorder::roll_segment() {
    if (!recording_) {
        return true;
    }

    LOG_INFO("Segment duration reached, rolling to next segment");

    const uint64_t next_index = segment_index_ + 1;

    session_bytes_accum_ += encoder_->get_bytes_written();
    encoder_->stop_encoding();

    if (!encoder_->sync_output_file()) {
        LOG_WARN("Segment fsync failed for completed segment before rollover");
    }

    McapFileMetadata file_meta;
    McapFileMetadata* file_meta_ptr = nullptr;
    if (device_config_.recording.mcap_file_metadata.enabled) {
        std::string meta_warn;
        if (!build_mcap_file_metadata(device_config_, &file_meta, &meta_warn)) {
            if (meta_warn.empty()) {
                meta_warn = "unknown";
            }
            LOG_ERROR("MCAP file metadata build failed: " + meta_warn);
            return false;
        }
        if (!meta_warn.empty()) {
            LOG_WARN("MCAP file metadata: " + meta_warn);
        }

        apply_recording_uuid(&file_meta, build_recording_uuid());
        apply_recording_session(&file_meta, build_recording_session(next_index));

        file_meta_ptr = &file_meta;
    }


    if (!encoder_->start_encoding(current_session_id_, active_session_cameras_, file_meta_ptr)) {
        LOG_ERROR("Failed to start encoder for next segment");
        return false;
    }

    if (!open_record_log_for_mcap(encoder_->current_output_file())) {
        LOG_WARN("Failed to switch record log for new segment");
    }

    segment_index_ = next_index;
    {
        RecordingState state;
        state.active = true;
        state.session_id = current_session_id_;
        state.pid = static_cast<int>(::getpid());
        state.segment_index = segment_index_;
        std::string err;
        if (!write_recording_state(state, &err)) {
            LOG_WARN("Failed to update recording state after segment rollover: " + err);
        }
    }

    const int minutes = std::max(1, device_config_.recording.segment_duration_min);
    segment_deadline_ = std::chrono::steady_clock::now() + std::chrono::minutes(minutes);
    LOG_INFO("Segment rollover complete: index=" + std::to_string(segment_index_));
    return true;
}

void VideoRecorder::main_loop() {
    LOG_INFO("Main loop started");

    if (device_config_.recording.auto_start) {
        LOG_INFO("Auto-start enabled: starting recording on process start");
        start_recording();
    }

    auto last_stats_report = std::chrono::steady_clock::now();
    uint64_t last_report_frame_count = 0;

    while (running_) {
        if (g_shutdown_requested) {
            LOG_INFO("Shutdown requested (signal)");
            if (recording_) {
                stop_recording();
            }
            running_ = false;
            break;
        }

        // Process incoming commands from socket (non-blocking)
        process_commands();

        if (!recording_) {
            // Not recording, just check for commands
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            continue;
        }

        if (audio_fatal_.load(std::memory_order_relaxed)) {
            std::string reason;
            {
                std::lock_guard<std::mutex> lock(audio_error_mutex_);
                reason = audio_error_reason_;
            }
            if (device_config_.audio.stop_on_disconnect) {
                LOG_ERROR("Audio device error, stopping recording: " + reason);
                stop_recording();
                running_ = false;
                break;
            }
            LOG_WARN("Audio device error (stop_on_disconnect=false): " + reason);
            if (audio_capture_) {
                audio_capture_->stop();
            }
            audio_fatal_.store(false, std::memory_order_relaxed);
        }

        if (segment_enabled_) {
            const auto now = std::chrono::steady_clock::now();
            if (now >= segment_deadline_) {
                if (!roll_segment()) {
                    LOG_ERROR("Segment rollover failed; stopping recording");
                    stop_recording();
                    running_ = false;
                    break;
                }
            }
        }

        // ========================================
        // Main Recording Loop
        // ========================================

        // Step 1: Get frames from each camera and encode immediately
        bool any_frames_available = false;
        for (auto& camera : cameras_) {
            CameraFrame frame;
            if (camera->get_frame(frame)) {
                any_frames_available = true;
                recording_frame_count_++;

                WarmupDecision warmup = warmup_gate_.on_frame(frame.camera_id);
                if (warmup.drop) {
                    if (frame.data) {
                        delete[] frame.data;
                        frame.data = nullptr;
                    }
                    if (warmup.just_completed && device_config_.recording.warmup.log_summary) {
                        LOG_INFO("Camera " + std::to_string(frame.camera_id) +
                                 " warmup completed, dropped " +
                                 std::to_string(warmup.target_drop_frames) + " frames");
                    }
                    continue;
                }

                // Snapshot for MQTT image_report (only triggers twice per session)
                maybe_write_snapshot(frame);

                // Step 2: Send frame directly to encoder (no sync buffer)
                // Encoder will extract timestamps and IMU, encode to H.265, and write to MCAP
                encoder_->encode_frame(frame);
            }
        }

        if (!any_frames_available) {
            // No frames available from any camera, wait briefly
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            continue;
        }

        // Periodic stats report (every 5 seconds)
        auto now = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(
            now - last_stats_report).count();

        if (elapsed >= 5) {
            uint64_t bytes_written = session_bytes_accum_ + encoder_->get_bytes_written();
            uint64_t dropped_frames = encoder_->get_dropped_frames();
            uint64_t dropped_bytes = encoder_->get_dropped_bytes();

            // Calculate pipeline performance metrics
            auto frames_since_last = recording_frame_count_ - last_report_frame_count;
            double pipeline_fps = frames_since_last / static_cast<double>(elapsed);
            double total_elapsed = std::chrono::duration<double>(
                now - recording_start_time_).count();

            std::stringstream pipeline_fps_str, total_time_str;
            pipeline_fps_str << std::fixed << std::setprecision(1) << pipeline_fps;
            total_time_str << std::fixed << std::setprecision(1) << total_elapsed;

            LOG_INFO("=== Pipeline Performance ===");
            LOG_INFO("Total: " + std::to_string(recording_frame_count_) + " frames in " +
                     total_time_str.str() + "s (avg " + pipeline_fps_str.str() + " fps)");
            LOG_INFO("Output: " + std::to_string(bytes_written) + " bytes written (" +
                     std::to_string(bytes_written / 1024 / 1024) + " MB)");
            LOG_INFO("Encoder dropped: " + std::to_string(dropped_frames) + " frames (" +
                     std::to_string(dropped_bytes) + " bytes)");

            // Warn if pipeline is below target
            if (pipeline_fps < 25.0) {
                LOG_WARN("Pipeline below target (" + pipeline_fps_str.str() +
                         " fps < 30 fps target) - check for bottlenecks");
            }

            // Send status update to health monitor
            notify_health_status_update(recording_frame_count_, bytes_written);

            last_stats_report = now;
            last_report_frame_count = recording_frame_count_;
        }

        // Handle error conditions
        // TODO: Check storage space
        // TODO: Detect camera disconnections
        // TODO: Monitor frame drop rate
    }

    LOG_INFO("Main loop stopped");
}

void VideoRecorder::notify_health_recording_started() {
    if (!health_client_) return;

    // Build camera IDs list
    std::vector<int> camera_ids;
    const auto& session_cameras = active_session_cameras_.empty() ? build_required_camera_configs()
                                                                   : active_session_cameras_;
    for (const auto& cam : session_cameras) {
        camera_ids.push_back(cam.id);
    }

    // Read user profile fields from latest.json (written by BLE)
    std::string demand_id;
    std::string location;
    std::string collector_id = collector_id_;
    const auto& profile_path = device_config_.recording.mcap_file_metadata.user_profile_path;
    if (!profile_path.empty()) {
        std::ifstream pf(profile_path);
        if (pf.is_open()) {
            try {
                auto pj = nlohmann::json::parse(pf);
                const auto& key_map = device_config_.recording.mcap_file_metadata.json_key_map;

                auto resolve_key = [&](const std::string& canonical) {
                    auto it = key_map.find(canonical);
                    return (it != key_map.end() && !it->second.empty()) ? it->second : canonical;
                };

                std::string k = resolve_key("demand_id");
                if (pj.contains(k) && pj[k].is_string()) {
                    demand_id = pj[k].get<std::string>();
                }
                k = resolve_key("location");
                if (pj.contains(k) && pj[k].is_string()) {
                    location = pj[k].get<std::string>();
                }
                k = resolve_key("collector_id");
                if (pj.contains(k) && pj[k].is_string()) {
                    std::string val = pj[k].get<std::string>();
                    if (!val.empty()) {
                        collector_id = val;
                    }
                }
            } catch (...) {}
        }
    }

    message::Message msg;
    msg.type = message::MessageType::EVENT;
    msg.source = message::ProcessSource::VIDEO_RECORDING;
    msg.payload = {
        {"event", message::events::RECORDING_STARTED},
        {"session_id", current_session_id_},
        {"collector_id", collector_id},
        {"device_id", device_config_.id},
        {"camera_ids", camera_ids},
        {"demand_id", demand_id},
        {"location", location}
    };

    if (health_client_->send_message(msg)) {
        LOG_INFO("Notified health monitor: recording started");
    } else {
        LOG_WARN("Failed to notify health monitor: recording started");
    }
}

void VideoRecorder::notify_health_recording_stopped() {
    if (!health_client_) return;

    message::Message msg;
    msg.type = message::MessageType::EVENT;
    msg.source = message::ProcessSource::VIDEO_RECORDING;
    msg.payload = {
        {"event", message::events::RECORDING_STOPPED},
        {"session_id", current_session_id_}
    };

    if (health_client_->send_message(msg)) {
        LOG_INFO("Notified health monitor: recording stopped");
    } else {
        LOG_WARN("Failed to notify health monitor: recording stopped");
    }
}

void VideoRecorder::notify_health_status_update(uint64_t frames, uint64_t bytes) {
    if (!health_client_) return;

    message::Message msg;
    msg.type = message::MessageType::STATUS;
    msg.source = message::ProcessSource::VIDEO_RECORDING;
    msg.payload = {
        {"session_id", current_session_id_},
        {"frames", frames},
        {"bytes", bytes}
    };

    if (!health_client_->send_message(msg)) {
        LOG_DEBUG("Failed to send status update to health monitor");
    }
}

}
