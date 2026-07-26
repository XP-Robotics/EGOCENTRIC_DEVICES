/**
 * Test MCAP output format for Foxglove compatibility with REAL camera input
 * 
 * This test validates the full pipeline:
 * 1. Capture MJPEG frames from real camera (reads config from device_config.yaml)
 * 2. Decode MJPEG -> YUV
 * 3. Encode YUV -> H.265 with proper VPS/SPS/PPS headers
 * 4. Write H.265 + IMU to MCAP file
 * 5. Validate MCAP format can be read by Foxglove
 * 
 * Usage: ./test_mcap_output [config_path] [output_dir] [num_frames]
 *   config_path: Path to device_config.yaml (default: ../config/device_config.yaml)
 *   output_dir:  Directory to write test MCAP files (default: /tmp)
 *   num_frames:  Number of frames to capture (default: 60)
 */

#include <iostream>
#include <fstream>
#include <string>
#include <vector>
#include <cstring>
#include <chrono>
#include <filesystem>
#include <cassert>
#include <cmath>
#include <thread>

// FFmpeg for MJPEG decode and H.265 encode
extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/imgutils.h>
#include <libavutil/opt.h>
#include <libswscale/swscale.h>
}

// MCAP reader/writer
#include <mcap/reader.hpp>
#include <mcap/writer.hpp>

// Project headers
#include "foxglove_schemas.h"
#include "camera_capture.h"
#include "timestamp_extractor.h"
#include "config.h"
#include "logging.h"

namespace fs = std::filesystem;

namespace CyberCap {
namespace Test {

// Test configuration
struct TestConfig {
    std::string config_path = "../config/device_config.yaml";
    std::string output_dir = "/tmp";
    int num_frames = 150;  // 5 seconds at 30fps
};

// Video processing pipeline
class VideoProcessor {
public:
    VideoProcessor() : decoder_ctx_(nullptr), encoder_ctx_(nullptr), 
                       sws_ctx_(nullptr), decode_frame_(nullptr), 
                       encode_frame_(nullptr), packet_(nullptr) {}
    
    ~VideoProcessor() {
        cleanup();
    }
    
    bool init(int width, int height, int fps, int bitrate_mbps) {
        width_ = width;
        height_ = height;
        
        // Initialize MJPEG decoder
        const AVCodec* decoder = avcodec_find_decoder(AV_CODEC_ID_MJPEG);
        if (!decoder) {
            std::cerr << "MJPEG decoder not found" << std::endl;
            return false;
        }
        
        decoder_ctx_ = avcodec_alloc_context3(decoder);
        if (!decoder_ctx_) {
            std::cerr << "Failed to allocate decoder context" << std::endl;
            return false;
        }
        
        decoder_ctx_->width = width;
        decoder_ctx_->height = height;
        
        if (avcodec_open2(decoder_ctx_, decoder, nullptr) < 0) {
            std::cerr << "Failed to open MJPEG decoder" << std::endl;
            cleanup();
            return false;
        }
        
        std::cout << "  MJPEG decoder initialized" << std::endl;
        
        // Initialize H.265 encoder - try Rockchip hardware encoder first
        const AVCodec* encoder = avcodec_find_encoder_by_name("hevc_rkmpp");
        if (!encoder) {
            std::cout << "  hevc_rkmpp not available, trying libx265..." << std::endl;
            encoder = avcodec_find_encoder_by_name("libx265");
        }
        if (!encoder) {
            std::cout << "  libx265 not available, trying any HEVC encoder..." << std::endl;
            encoder = avcodec_find_encoder(AV_CODEC_ID_HEVC);
        }
        
        if (!encoder) {
            std::cerr << "H.265 encoder not found" << std::endl;
            cleanup();
            return false;
        }
        
        std::cout << "  Using H.265 encoder: " << encoder->name << std::endl;
        
        encoder_ctx_ = avcodec_alloc_context3(encoder);
        if (!encoder_ctx_) {
            std::cerr << "Failed to allocate encoder context" << std::endl;
            cleanup();
            return false;
        }
        
        encoder_ctx_->width = width;
        encoder_ctx_->height = height;
        encoder_ctx_->time_base = {1, fps};
        encoder_ctx_->framerate = {fps, 1};
        encoder_ctx_->bit_rate = bitrate_mbps * 1000000;
        encoder_ctx_->gop_size = fps;  // Keyframe every second
        encoder_ctx_->max_b_frames = 0;
        encoder_ctx_->pix_fmt = AV_PIX_FMT_YUV420P;
        
        // Don't use GLOBAL_HEADER - let encoder output VPS/SPS/PPS inline with keyframes
        // This ensures Annex B format that Foxglove can decode
        
        // Encoder-specific options
        if (strcmp(encoder->name, "libx265") == 0) {
            av_opt_set(encoder_ctx_->priv_data, "preset", "ultrafast", 0);
            av_opt_set(encoder_ctx_->priv_data, "tune", "zerolatency", 0);
            // Force Annex B output
            av_opt_set(encoder_ctx_->priv_data, "x265-params", "repeat-headers=1", 0);
        } else if (strcmp(encoder->name, "hevc_rkmpp") == 0) {
            // Rockchip MPP encoder options for Foxglove compatibility
            // Set H.265 profile/level/tier for proper decoder initialization
            av_opt_set_int(encoder_ctx_->priv_data, "profile", 1, 0);   // Main profile
            av_opt_set_int(encoder_ctx_->priv_data, "level", 51, 0);    // Level 5.1
            av_opt_set_int(encoder_ctx_->priv_data, "tier", 0, 0);      // Main tier
            
            // Rate control
            av_opt_set(encoder_ctx_->priv_data, "rc_mode", "VBR", 0);
            av_opt_set_int(encoder_ctx_->priv_data, "qp_init", 26, 0);
        }
        
        if (avcodec_open2(encoder_ctx_, encoder, nullptr) < 0) {
            std::cerr << "Failed to open H.265 encoder" << std::endl;
            cleanup();
            return false;
        }
        
        std::cout << "  H.265 encoder opened successfully" << std::endl;
        
        // Allocate frames
        decode_frame_ = av_frame_alloc();
        encode_frame_ = av_frame_alloc();
        packet_ = av_packet_alloc();
        
        if (!decode_frame_ || !encode_frame_ || !packet_) {
            std::cerr << "Failed to allocate frames/packet" << std::endl;
            cleanup();
            return false;
        }
        
        encode_frame_->format = encoder_ctx_->pix_fmt;
        encode_frame_->width = width;
        encode_frame_->height = height;
        
        if (av_frame_get_buffer(encode_frame_, 0) < 0) {
            std::cerr << "Failed to allocate encode frame buffer" << std::endl;
            cleanup();
            return false;
        }
        
        return true;
    }
    
    // Process MJPEG frame -> H.265
    // Returns empty vector if encoder is buffering
    std::vector<uint8_t> process_frame(const uint8_t* mjpeg_data, size_t mjpeg_size,
                                        int64_t pts, bool* is_keyframe) {
        *is_keyframe = false;
        
        // Decode MJPEG
        AVPacket* in_pkt = av_packet_alloc();
        in_pkt->data = const_cast<uint8_t*>(mjpeg_data);
        in_pkt->size = mjpeg_size;
        
        int ret = avcodec_send_packet(decoder_ctx_, in_pkt);
        av_packet_free(&in_pkt);
        
        if (ret < 0) {
            std::cerr << "Error sending MJPEG packet to decoder" << std::endl;
            return {};
        }
        
        ret = avcodec_receive_frame(decoder_ctx_, decode_frame_);
        if (ret < 0) {
            if (ret != AVERROR(EAGAIN)) {
                std::cerr << "Error receiving decoded frame" << std::endl;
            }
            return {};
        }
        
        // Convert pixel format if needed (MJPEG often outputs YUVJ420P)
        if (decode_frame_->format != encoder_ctx_->pix_fmt) {
            if (!sws_ctx_) {
                sws_ctx_ = sws_getContext(
                    decode_frame_->width, decode_frame_->height, 
                    (AVPixelFormat)decode_frame_->format,
                    encoder_ctx_->width, encoder_ctx_->height,
                    encoder_ctx_->pix_fmt,
                    SWS_BILINEAR, nullptr, nullptr, nullptr
                );
            }
            
            if (sws_ctx_) {
                av_frame_make_writable(encode_frame_);
                sws_scale(sws_ctx_,
                          decode_frame_->data, decode_frame_->linesize, 0, decode_frame_->height,
                          encode_frame_->data, encode_frame_->linesize);
            }
        } else {
            // Direct copy if formats match
            av_frame_copy(encode_frame_, decode_frame_);
        }
        
        encode_frame_->pts = pts;
        
        // Encode to H.265
        ret = avcodec_send_frame(encoder_ctx_, encode_frame_);
        if (ret < 0) {
            std::cerr << "Error sending frame to encoder" << std::endl;
            return {};
        }
        
        std::vector<uint8_t> output;
        
        while (ret >= 0) {
            ret = avcodec_receive_packet(encoder_ctx_, packet_);
            if (ret == AVERROR(EAGAIN) || ret == AVERROR_EOF) {
                break;
            } else if (ret < 0) {
                std::cerr << "Error receiving encoded packet" << std::endl;
                return {};
            }
            
            *is_keyframe = (packet_->flags & AV_PKT_FLAG_KEY) != 0;
            
            // Encoder outputs VPS/SPS/PPS inline with keyframes (Annex B format)
            // No need to prepend extradata manually
            output.insert(output.end(), packet_->data, packet_->data + packet_->size);
            av_packet_unref(packet_);
        }
        
        return output;
    }
    
    // Flush remaining frames
    std::vector<std::vector<uint8_t>> flush() {
        std::vector<std::vector<uint8_t>> output;
        
        avcodec_send_frame(encoder_ctx_, nullptr);
        
        while (true) {
            int ret = avcodec_receive_packet(encoder_ctx_, packet_);
            if (ret == AVERROR(EAGAIN) || ret == AVERROR_EOF) {
                break;
            } else if (ret < 0) {
                break;
            }
            
            std::vector<uint8_t> data(packet_->data, packet_->data + packet_->size);
            output.push_back(data);
            av_packet_unref(packet_);
        }
        
        return output;
    }
    
private:
    void cleanup() {
        if (packet_) { av_packet_free(&packet_); packet_ = nullptr; }
        if (decode_frame_) { av_frame_free(&decode_frame_); decode_frame_ = nullptr; }
        if (encode_frame_) { av_frame_free(&encode_frame_); encode_frame_ = nullptr; }
        if (sws_ctx_) { sws_freeContext(sws_ctx_); sws_ctx_ = nullptr; }
        if (decoder_ctx_) { avcodec_free_context(&decoder_ctx_); decoder_ctx_ = nullptr; }
        if (encoder_ctx_) { avcodec_free_context(&encoder_ctx_); encoder_ctx_ = nullptr; }
    }
    
    AVCodecContext* decoder_ctx_;
    AVCodecContext* encoder_ctx_;
    SwsContext* sws_ctx_;
    AVFrame* decode_frame_;
    AVFrame* encode_frame_;
    AVPacket* packet_;
    std::vector<uint8_t> extradata_;
    int width_;
    int height_;
};

// Parse H.265 NAL units for validation
struct NALInfo {
    int type;
    size_t size;
    std::string type_name;
};

std::vector<NALInfo> parse_h265_nals(const std::vector<uint8_t>& data) {
    std::vector<NALInfo> nals;
    
    size_t i = 0;
    while (i < data.size()) {
        // Find start code
        size_t start = i;
        bool found = false;
        
        while (i + 3 < data.size()) {
            if (data[i] == 0x00 && data[i+1] == 0x00) {
                if (data[i+2] == 0x01) {
                    found = true;
                    i += 3;
                    break;
                } else if (i + 4 < data.size() && data[i+2] == 0x00 && data[i+3] == 0x01) {
                    found = true;
                    i += 4;
                    break;
                }
            }
            i++;
        }
        
        if (!found) break;
        
        size_t nal_start = i;
        size_t nal_end = data.size();
        
        for (size_t j = i; j + 3 < data.size(); j++) {
            if (data[j] == 0x00 && data[j+1] == 0x00 &&
                (data[j+2] == 0x01 || (j + 4 < data.size() && data[j+2] == 0x00 && data[j+3] == 0x01))) {
                nal_end = j;
                break;
            }
        }
        
        if (nal_start < data.size()) {
            int nal_type = (data[nal_start] >> 1) & 0x3F;
            
            NALInfo info;
            info.type = nal_type;
            info.size = nal_end - nal_start;
            
            switch (nal_type) {
                case 32: info.type_name = "VPS"; break;
                case 33: info.type_name = "SPS"; break;
                case 34: info.type_name = "PPS"; break;
                case 19: case 20: info.type_name = "IDR"; break;
                case 1: info.type_name = "P-slice"; break;
                case 0: info.type_name = "Trail_N"; break;
                default: info.type_name = "NAL(" + std::to_string(nal_type) + ")"; break;
            }
            
            nals.push_back(info);
        }
        
        i = nal_end;
    }
    
    return nals;
}

// Main test function - capture from real camera and write MCAP
bool run_capture_test(const TestConfig& test_config) {
    std::cout << "\n========================================" << std::endl;
    std::cout << "Loading config from: " << test_config.config_path << std::endl;
    
    // Load device config
    DeviceConfig config;
    if (!config.load(test_config.config_path)) {
        std::cerr << "Failed to load config from: " << test_config.config_path << std::endl;
        return false;
    }
    
    // Find first enabled camera
    const CameraConfig* cam_config = nullptr;
    for (const auto& cam : config.cameras) {
        if (cam.enabled) {
            cam_config = &cam;
            break;
        }
    }
    
    if (!cam_config) {
        std::cerr << "No enabled camera found in config" << std::endl;
        return false;
    }
    
    std::cout << "Using camera " << cam_config->id << ": " << cam_config->device << std::endl;
    std::cout << "  Resolution: " << cam_config->width << "x" << cam_config->height << std::endl;
    std::cout << "  Framerate: " << cam_config->framerate << " fps" << std::endl;
    std::cout << "  Topic: " << cam_config->topic << std::endl;
    std::cout << "  Bitrate: " << cam_config->bitrate_mbps << " Mbps" << std::endl;
    
    // Initialize camera
    CameraCapture camera(cam_config->device, cam_config->id);
    camera.configure(*cam_config);
    
    if (!camera.init()) {
        std::cerr << "Failed to initialize camera: " << cam_config->device << std::endl;
        return false;
    }
    
    std::cout << "Camera initialized successfully" << std::endl;
    
    // Initialize video processor (MJPEG decode + H.265 encode)
    VideoProcessor processor;
    if (!processor.init(cam_config->width, cam_config->height,
                        cam_config->framerate, cam_config->bitrate_mbps)) {
        std::cerr << "Failed to initialize video processor" << std::endl;
        return false;
    }
    
    // Check if camera has embedded timestamps
    bool has_embedded_ts = TimestampExtractor::has_embedded_timestamp(cam_config->width);
    if (has_embedded_ts) {
        std::cout << "  Timestamp extraction enabled (embedded data width: 160 pixels)" << std::endl;
    }
    
    // Initialize MCAP writer
    std::string mcap_path = test_config.output_dir + "/camera_test_output.mcap";
    std::cout << "\nWriting MCAP to: " << mcap_path << std::endl;
    
    mcap::McapWriter writer;
    mcap::McapWriterOptions options("");
    options.compression = mcap::Compression::Zstd;
    options.chunkSize = 4 * 1024 * 1024;  // 4MB chunks
    
    auto status = writer.open(mcap_path, options);
    if (!status.ok()) {
        std::cerr << "Failed to open MCAP: " << status.message << std::endl;
        return false;
    }
    
    // Register IMU schema
    mcap::Schema imu_schema("sensor_msgs/Imu", "jsonschema", SensorMsgsImu::get_schema());
    writer.addSchema(imu_schema);
    
    mcap::Channel imu_channel("/imu/front", "json", imu_schema.id);
    writer.addChannel(imu_channel);
    
    // Register video schema
    mcap::Schema video_schema("foxglove.CompressedVideo", "jsonschema", 
                               FoxgloveCompressedVideo::get_schema());
    writer.addSchema(video_schema);
    
    mcap::Channel video_channel(cam_config->topic, "json", video_schema.id);
    writer.addChannel(video_channel);
    
    std::cout << "  Video channel: " << cam_config->topic << std::endl;
    std::cout << "  IMU channel: /imu/front" << std::endl;
    
    // Start camera streaming
    camera.start();
    
    std::cout << "\nCapturing " << test_config.num_frames << " frames..." << std::endl;
    
    int frames_captured = 0;
    int frames_encoded = 0;
    int keyframes = 0;
    int imu_samples = 0;
    size_t total_bytes = 0;
    uint32_t video_seq = 0;
    uint32_t imu_seq = 0;
    
    // Timing diagnostics
    uint64_t total_capture_us = 0;
    uint64_t total_encode_us = 0;
    uint64_t total_write_us = 0;
    uint64_t first_frame_time_ns = 0;
    uint64_t last_frame_time_ns = 0;
    
    auto start_time = std::chrono::steady_clock::now();
    
    while (frames_captured < test_config.num_frames) {
        auto capture_start = std::chrono::steady_clock::now();
        
        CameraFrame frame;
        if (!camera.get_frame(frame)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            continue;
        }
        
        auto capture_end = std::chrono::steady_clock::now();
        total_capture_us += std::chrono::duration_cast<std::chrono::microseconds>(capture_end - capture_start).count();
        
        frames_captured++;
        
        // Get timestamp (use embedded timestamp if available, otherwise V4L2 timestamp)
        uint64_t frame_time_ns = frame.timestamp_ns;
        if (frame.has_embedded_timestamp) {
            frame_time_ns = frame.embedded_timestamp_us * 1000;  // Convert us to ns
        }
        
        // Track camera timestamps for actual framerate calculation
        if (frames_captured == 1) {
            first_frame_time_ns = frame_time_ns;
        }
        last_frame_time_ns = frame_time_ns;
        
        // Write simulated IMU data (10 samples per frame at ~300Hz for 30fps camera)
        // In production, this would come from TimestampExtractor::extract_imu_data()
        for (int i = 0; i < 10; i++) {
            uint64_t imu_time_ns = frame_time_ns + i * (1000000000ULL / cam_config->framerate / 10);
            
            SensorMsgsImu imu_msg;
            imu_msg.header.seq = imu_seq++;
            imu_msg.header.stamp = imu_time_ns;
            imu_msg.header.frame_id = "imu_front";
            
            imu_msg.orientation.x = 0.0;
            imu_msg.orientation.y = 0.0;
            imu_msg.orientation.z = 0.0;
            imu_msg.orientation.w = 1.0;
            imu_msg.orientation_covariance[0] = -1.0;
            for (int j = 1; j < 9; j++) imu_msg.orientation_covariance[j] = 0.0;
            
            double t = imu_seq * 0.01;
            imu_msg.angular_velocity.x = 0.01 * sin(t);
            imu_msg.angular_velocity.y = 0.02 * cos(t);
            imu_msg.angular_velocity.z = 0.005;
            for (int j = 0; j < 9; j++) imu_msg.angular_velocity_covariance[j] = 0.0;
            
            imu_msg.linear_acceleration.x = 0.1 * sin(t * 2);
            imu_msg.linear_acceleration.y = 0.1 * cos(t * 2);
            imu_msg.linear_acceleration.z = 9.81;
            for (int j = 0; j < 9; j++) imu_msg.linear_acceleration_covariance[j] = 0.0;
            
            std::string serialized = imu_msg.serialize_json();
            
            mcap::Message msg;
            msg.channelId = imu_channel.id;
            msg.sequence = imu_msg.header.seq;
            msg.logTime = imu_time_ns;
            msg.publishTime = imu_time_ns;
            msg.data = reinterpret_cast<const std::byte*>(serialized.data());
            msg.dataSize = serialized.size();
            
            (void)writer.write(msg);
            imu_samples++;
        }
        
        // Process MJPEG -> H.265
        auto encode_start = std::chrono::steady_clock::now();
        
        bool is_keyframe = false;
        std::vector<uint8_t> h265_data = processor.process_frame(
            frame.data, frame.data_size, frames_captured - 1, &is_keyframe
        );
        
        auto encode_end = std::chrono::steady_clock::now();
        total_encode_us += std::chrono::duration_cast<std::chrono::microseconds>(encode_end - encode_start).count();
        
        if (!h265_data.empty()) {
            frames_encoded++;
            if (is_keyframe) keyframes++;
            total_bytes += h265_data.size();
            
            // Show NAL structure for first keyframe
            if (is_keyframe && keyframes == 1) {
                std::cout << "  First keyframe NAL structure:" << std::endl;
                auto nals = parse_h265_nals(h265_data);
                for (const auto& nal : nals) {
                    std::cout << "    " << nal.type_name << " (type " << nal.type
                              << ", " << nal.size << " bytes)" << std::endl;
                }
            }
            
            // Write to MCAP
            FoxgloveCompressedVideo video_msg;
            video_msg.timestamp = frame_time_ns;
            video_msg.frame_id = "camera_" + std::to_string(cam_config->id);
            video_msg.data = h265_data;
            video_msg.format = "h265";
            
            std::string serialized = video_msg.serialize_json();
            
            mcap::Message msg;
            msg.channelId = video_channel.id;
            msg.sequence = video_seq++;
            msg.logTime = frame_time_ns;
            msg.publishTime = frame_time_ns;
            msg.data = reinterpret_cast<const std::byte*>(serialized.data());
            msg.dataSize = serialized.size();
            
            (void)writer.write(msg);
        }
        
        // Return frame buffer to camera
        camera.return_frame(frame);
        
        // Progress
        if (frames_captured % 10 == 0) {
            std::cout << "  Captured: " << frames_captured << "/" << test_config.num_frames
                      << " frames, encoded: " << frames_encoded << std::endl;
        }
    }
    
    auto end_time = std::chrono::steady_clock::now();
    auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
    
    // Flush encoder
    auto flushed = processor.flush();
    for (auto& data : flushed) {
        frames_encoded++;
        total_bytes += data.size();
    }
    
    // Stop camera
    camera.stop();
    
    // Close MCAP
    writer.close();
    
    // Get file size
    auto file_size = fs::file_size(mcap_path);
    
    std::cout << "\n========================================" << std::endl;
    std::cout << "Capture complete!" << std::endl;
    std::cout << "  Duration: " << duration_ms << " ms" << std::endl;
    std::cout << "  Frames captured: " << frames_captured << std::endl;
    std::cout << "  Frames encoded: " << frames_encoded << std::endl;
    std::cout << "  Keyframes: " << keyframes << std::endl;
    std::cout << "  IMU samples: " << imu_samples << std::endl;
    std::cout << "  Total H.265 data: " << total_bytes << " bytes" << std::endl;
    std::cout << "  MCAP file size: " << file_size << " bytes" << std::endl;
    
    // Timing breakdown
    std::cout << "\n  Timing breakdown:" << std::endl;
    std::cout << "    Avg capture wait: " << (total_capture_us / frames_captured / 1000.0) << " ms/frame" << std::endl;
    std::cout << "    Avg encode time:  " << (total_encode_us / frames_captured / 1000.0) << " ms/frame" << std::endl;
    
    // Calculate actual camera framerate from timestamps
    if (last_frame_time_ns > first_frame_time_ns && frames_captured > 1) {
        double camera_duration_sec = (last_frame_time_ns - first_frame_time_ns) / 1e9;
        double camera_fps = (frames_captured - 1) / camera_duration_sec;
        std::cout << "    Camera framerate: " << camera_fps << " fps (from timestamps)" << std::endl;
    }
    
    std::cout << "    Processing rate:  " << (frames_captured * 1000.0 / duration_ms) << " fps (capture + encode)" << std::endl;
    
    return true;
}

// Validate MCAP file
bool validate_mcap(const std::string& mcap_path, const std::string& expected_video_topic) {
    std::cout << "\n========================================" << std::endl;
    std::cout << "Validating MCAP: " << mcap_path << std::endl;
    
    mcap::McapReader reader;
    auto status = reader.open(mcap_path);
    if (!status.ok()) {
        std::cerr << "Failed to open MCAP: " << status.message << std::endl;
        return false;
    }
    
    auto summary_status = reader.readSummary(mcap::ReadSummaryMethod::AllowFallbackScan);
    if (!summary_status.ok()) {
        std::cerr << "Failed to read summary: " << summary_status.message << std::endl;
        return false;
    }
    
    const auto& summary = reader.statistics().value();
    std::cout << "  Messages: " << summary.messageCount << std::endl;
    std::cout << "  Schemas: " << summary.schemaCount << std::endl;
    std::cout << "  Channels: " << summary.channelCount << std::endl;
    
    const auto& channels = reader.channels();
    const auto& schemas = reader.schemas();
    
    bool found_video = false;
    bool found_imu = false;
    
    for (const auto& [id, channel_ptr] : channels) {
        const auto& channel = *channel_ptr;
        std::cout << "  Channel: " << channel.topic << std::endl;
        
        auto schema_it = schemas.find(channel.schemaId);
        if (schema_it != schemas.end()) {
            std::cout << "    Schema: " << schema_it->second->name << std::endl;
        }
        
        if (channel.topic == expected_video_topic) {
            found_video = true;
            if (schema_it != schemas.end() && schema_it->second->name != "foxglove.CompressedVideo") {
                std::cerr << "ERROR: Wrong video schema" << std::endl;
                return false;
            }
        }
        
        if (channel.topic == "/imu/front") {
            found_imu = true;
            if (schema_it != schemas.end() && schema_it->second->name != "sensor_msgs/Imu") {
                std::cerr << "ERROR: Wrong IMU schema" << std::endl;
                return false;
            }
        }
    }
    
    if (!found_video) {
        std::cerr << "ERROR: Video channel not found: " << expected_video_topic << std::endl;
        return false;
    }
    
    if (!found_imu) {
        std::cerr << "ERROR: IMU channel not found" << std::endl;
        return false;
    }
    
    // Read first few messages to validate content
    int video_count = 0;
    int imu_count = 0;
    
    auto onProblem = [](const mcap::Status& problem) {
        std::cerr << "Read error: " << problem.message << std::endl;
    };
    
    for (const auto& msgView : reader.readMessages(onProblem)) {
        const auto& msg = msgView.message;
        // Get channel topic - msgView.channel is shared_ptr<Channel> in MCAP
        const std::string& topic = msgView.channel->topic;
        
        if (topic == expected_video_topic) {
            video_count++;
            
            if (video_count == 1) {
                std::string json(reinterpret_cast<const char*>(msg.data), msg.dataSize);
                
                if (json.find("\"timestamp\"") == std::string::npos ||
                    json.find("\"data\"") == std::string::npos ||
                    json.find("\"format\":\"h265\"") == std::string::npos) {
                    std::cerr << "ERROR: Invalid video message format" << std::endl;
                    return false;
                }
                std::cout << "  First video message: OK (" << msg.dataSize << " bytes)" << std::endl;
            }
        }
        
        if (topic == "/imu/front") {
            imu_count++;
            
            if (imu_count == 1) {
                std::string json(reinterpret_cast<const char*>(msg.data), msg.dataSize);
                
                if (json.find("\"header\"") == std::string::npos ||
                    json.find("\"angular_velocity\"") == std::string::npos ||
                    json.find("\"linear_acceleration\"") == std::string::npos) {
                    std::cerr << "ERROR: Invalid IMU message format" << std::endl;
                    return false;
                }
                std::cout << "  First IMU message: OK (" << msg.dataSize << " bytes)" << std::endl;
            }
        }
    }
    
    std::cout << "  Total video messages: " << video_count << std::endl;
    std::cout << "  Total IMU messages: " << imu_count << std::endl;
    
    reader.close();
    
    return video_count > 0 && imu_count > 0;
}

}  // namespace Test
}  // namespace CyberCap

void print_usage(const char* prog) {
    std::cout << "Usage: " << prog << " [config_path] [output_dir] [num_frames]" << std::endl;
    std::cout << std::endl;
    std::cout << "Arguments:" << std::endl;
    std::cout << "  config_path  Path to device_config.yaml (default: ../config/device_config.yaml)" << std::endl;
    std::cout << "  output_dir   Directory for output MCAP (default: /tmp)" << std::endl;
    std::cout << "  num_frames   Number of frames to capture (default: 60)" << std::endl;
    std::cout << std::endl;
    std::cout << "Example:" << std::endl;
    std::cout << "  " << prog << " /etc/cyber-cap/device_config.yaml /tmp 120" << std::endl;
}

int main(int argc, char* argv[]) {
    CyberCap::Test::TestConfig config;
    
    if (argc > 1) {
        if (std::string(argv[1]) == "-h" || std::string(argv[1]) == "--help") {
            print_usage(argv[0]);
            return 0;
        }
        config.config_path = argv[1];
    }
    
    if (argc > 2) {
        config.output_dir = argv[2];
    }
    
    if (argc > 3) {
        config.num_frames = std::atoi(argv[3]);
    }
    
    std::cout << "========================================" << std::endl;
    std::cout << "MCAP Output Test (Real Camera Input)" << std::endl;
    std::cout << "========================================" << std::endl;
    std::cout << "Config: " << config.config_path << std::endl;
    std::cout << "Output: " << config.output_dir << std::endl;
    std::cout << "Frames: " << config.num_frames << std::endl;
    
    // Load config to get expected topic
    CyberCap::DeviceConfig device_config;
    std::string expected_video_topic = "/camera/front/image_raw/compressed";
    
    if (device_config.load(config.config_path)) {
        for (const auto& cam : device_config.cameras) {
            if (cam.enabled) {
                expected_video_topic = cam.topic;
                break;
            }
        }
    }
    
    // Run capture test
    if (!CyberCap::Test::run_capture_test(config)) {
        std::cerr << "\n*** Capture test FAILED ***" << std::endl;
        return 1;
    }
    
    // Validate output
    std::string mcap_path = config.output_dir + "/camera_test_output.mcap";
    if (!CyberCap::Test::validate_mcap(mcap_path, expected_video_topic)) {
        std::cerr << "\n*** Validation FAILED ***" << std::endl;
        return 1;
    }
    
    std::cout << "\n========================================" << std::endl;
    std::cout << "All tests PASSED!" << std::endl;
    std::cout << "\nMCAP file: " << mcap_path << std::endl;
    std::cout << "\nTo view in Foxglove Studio:" << std::endl;
    std::cout << "  1. Open https://studio.foxglove.dev" << std::endl;
    std::cout << "  2. Open Local File -> " << mcap_path << std::endl;
    std::cout << "  3. Add Image panel for video topic" << std::endl;
    std::cout << "  4. Add Plot panel for /imu/front" << std::endl;
    std::cout << "========================================" << std::endl;
    
    return 0;
}
