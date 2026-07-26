#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace CyberCap {

// Exposure timestamp info extracted from frame
struct ExposureTimestamp {
    uint64_t start_us;      // Exposure start time in microseconds
    uint64_t end_us;        // Exposure end time in microseconds
    uint64_t sync_timestamp_us;  // Timestamp to use for sync (exp_time_end)
    bool valid;             // Whether extraction was successful
};

// Cropped frame result
struct CroppedFrame {
    uint8_t* data;          // Cropped pixel data (caller must free with delete[])
    uint32_t width;         // New width after cropping
    uint32_t height;        // Height (unchanged)
    uint32_t bytes_per_pixel;
    ExposureTimestamp timestamp;
};

// IMU data extracted from frame (optional, for tight sync)
struct IMUData {
    uint64_t timestamp_us;
    float accel_x, accel_y, accel_z;    // in g
    float gyro_x, gyro_y, gyro_z;       // in dps
};

class TimestampExtractor {
public:
    TimestampExtractor();
    ~TimestampExtractor();

    bool init();

    // Extract timestamp from raw pixel data (RGB or grayscale)
    // frame_data: raw pixel data (after MJPEG decode)
    // width, height: image dimensions
    // bytes_per_pixel: typically 3 for RGB
    // bytes_per_line: 每行字节数（即 stride/linesize；0 表示按 width * bytes_per_pixel 视为紧凑布局）
    ExposureTimestamp extract_timestamp(const uint8_t* frame_data,
                                        uint32_t width, uint32_t height,
                                        uint32_t bytes_per_pixel,
                                        uint32_t bytes_per_line = 0);

    // Extract timestamp from MJPEG frame (decodes internally if needed)
    // For use when we have raw MJPEG data before decode
    uint64_t extract_timestamp_from_mjpeg(const uint8_t* mjpeg_data, uint32_t mjpeg_size);

    // Legacy interface - kept for compatibility
    uint64_t extract_timestamp(const uint8_t* frame_data, uint32_t frame_size);

    // Extract IMU data from frame (if present)
    std::vector<IMUData> extract_imu_data(const uint8_t* frame_data,
                                          uint32_t width, uint32_t height,
                                          uint32_t bytes_per_pixel,
                                          uint32_t bytes_per_line = 0);

    // Plan-B helper: extract timestamp/IMU from the embedded strip only (Y/luma plane).
    // This avoids downloading the full frame when decode output is a HW buffer (DRM/MPP).
    // y_strip: pointer to luma data of the left embedded strip (width = 160 pixels)
    // bytes_per_line: stride in bytes (>= 160). If 0, assume tightly packed (160).
    ExposureTimestamp extract_timestamp_from_embedded_y_strip(const uint8_t* y_strip,
                                                             uint32_t height,
                                                             uint32_t bytes_per_line = 0);
    std::vector<IMUData> extract_imu_data_from_embedded_y_strip(const uint8_t* y_strip,
                                                                uint32_t height,
                                                                uint32_t bytes_per_line = 0);

    // Extract timestamp AND crop the embedded data region from frame
    // This is the main method for tight sync mode
    // Returns cropped frame with timestamp - caller owns the data and must delete[]
    CroppedFrame extract_and_crop(const uint8_t* frame_data,
                                  uint32_t width, uint32_t height,
                                  uint32_t bytes_per_pixel,
                                  uint32_t bytes_per_line = 0);

    // Check if frame has embedded timestamp (based on width)
    // 4000 -> 3840, 2720 -> 2560 (160 pixel crop from left)
    static bool has_embedded_timestamp(uint32_t width);

    // Get the crop amount (pixels to remove from left)
    static uint32_t get_crop_width(uint32_t width);

    // Get the target width after cropping
    static uint32_t get_target_width(uint32_t width);

private:
    // Encoding parameters (8x8 pixel grid)
    static constexpr uint32_t ENCODE_BLOCK_SIZE = 8;
    static constexpr uint32_t GROUP_DATA_SIZE = 16;     // 16 bytes per data group
    static constexpr uint16_t PIXEL_VAL_0_THRESHOLD = 50;   // Black pixel threshold

    // Crop parameters - embedded data is in leftmost 160 pixels
    static constexpr uint32_t EMBEDDED_DATA_WIDTH = 160;  // Pixels to crop from left
    static constexpr uint16_t PIXEL_VAL_1_THRESHOLD = 220;  // White pixel threshold

    // Header info parsed from first group
    struct GroupHeader {
        uint8_t protocol_type;
        uint8_t device_types[5];
        uint8_t device_data_sizes[5];
        uint64_t exp_time_start;
        uint64_t exp_time_end;
    };

    // Decode one line of encoded data from pixel row
    // Returns number of bytes decoded
    uint32_t decode_line(const uint8_t* pixel_row, uint32_t row_width,
                         uint32_t bytes_per_pixel, uint8_t* output_data);

    // Parse group 0 header to extract timestamps and device info
    void parse_group_header(const uint8_t* group_data, GroupHeader& header);

    // Helper: Convert 4 bytes to uint32 (big endian)
    static uint32_t bytes_to_u32(const uint8_t* data);

    // Helper: Convert 2 bytes to uint16 (big endian)
    static uint16_t bytes_to_u16(const uint8_t* data);
};

}
