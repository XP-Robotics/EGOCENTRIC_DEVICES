#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace CyberCap {

/**
 * Foxglove CompressedVideo schema
 * Compatible with Foxglove Studio visualization
 * 
 * Schema: foxglove.CompressedVideo
 * Encoding:
 * - JSON（兼容旧实现，调试友好，但性能/体积较差：base64 + JSON）
 * - Protobuf（推荐：messageEncoding=protobuf，data 直接 bytes）
 */
struct FoxgloveCompressedVideo {
    uint64_t timestamp;           // Nanoseconds（用于 Foxglove 播放时间轴；与 MCAP logTime 使用同一时间基）
    std::string frame_id;         // Camera identifier (e.g., "camera_0")
    std::vector<uint8_t> data;    // H.265 NAL units (Annex B format)
    std::string format;           // "h265" or "hevc"
    
    // Serialize to JSON string
    std::string serialize_json() const;

    // Serialize to protobuf bytes (foxglove.CompressedVideo).
    // NOTE: schemaEncoding="protobuf" 需要写入 FileDescriptorSet（见 get_protobuf_descriptor_set）。
    std::string serialize_protobuf() const;
    
    // Get schema definition
    static std::string get_schema();

    // Get schema descriptor set bytes for MCAP Schema(encoding="protobuf").
    // Generated from `src/video_recording/proto/foxglove/CompressedVideo.proto` via:
    //   protoc --include_imports --descriptor_set_out=... CompressedVideo.proto
    static std::string get_protobuf_descriptor_set();
};

/**
 * Foxglove RawAudio schema
 *
 * Schema: foxglove.RawAudio
 * Encoding: Protobuf (messageEncoding=protobuf)
 */
struct FoxgloveRawAudio {
    uint64_t timestamp;           // Nanoseconds (epoch, aligns with MCAP logTime)
    std::vector<uint8_t> data;    // Interleaved PCM samples (little-endian)
    std::string format;           // "pcm-s16"
    uint32_t sample_rate;         // Hz
    uint32_t number_of_channels;  // Channels

    // Serialize to protobuf bytes (foxglove.RawAudio).
    std::string serialize_protobuf() const;

    // Get schema descriptor set bytes for MCAP Schema(encoding="protobuf").
    // Generated from `src/video_recording/proto/foxglove/RawAudio.proto` via:
    //   protoc --include_imports --descriptor_set_out=... RawAudio.proto
    static std::string get_protobuf_descriptor_set();
};

/**
 * ROS sensor_msgs/Imu schema
 * Standard ROS IMU message format
 * 
 * Schema: sensor_msgs/Imu
 * Encoding: JSON
 */
struct SensorMsgsImu {
    // Header
    struct {
        uint32_t seq;
        uint64_t stamp;          // Nanoseconds（对齐到同一 MCAP logTime 时间轴，避免嵌入区时间基导致 Foxglove 时间线异常）
        std::string frame_id;
    } header;
    
    // Orientation (quaternion) - not used, set to identity
    struct {
        double x, y, z, w;
    } orientation;
    
    double orientation_covariance[9];  // Row major 3x3
    
    // Angular velocity (rad/s)
    struct {
        double x, y, z;
    } angular_velocity;
    
    double angular_velocity_covariance[9];
    
    // Linear acceleration (m/s²)
    struct {
        double x, y, z;
    } linear_acceleration;
    
    double linear_acceleration_covariance[9];
    
    // Serialize to JSON string
    std::string serialize_json() const;
    
    // Get schema definition
    static std::string get_schema();
};

}  // namespace CyberCap

