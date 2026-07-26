/**
 * Timestamp Extractor Implementation
 *
 * Extracts embedded timestamps from camera frames.
 * Based on decode_reference implementation for ICM42688 cameras.
 *
 * The camera encodes timestamp and IMU data in the bottom rows of each frame
 * using a visual encoding scheme (8x8 pixel blocks, black=0, white=1).
 */

#include "timestamp_extractor.h"
#include "logging.h"
#include <atomic>
#include <cstring>
#include <algorithm>
#include <stdexcept>

// FFmpeg includes for MJPEG decoding
extern "C" {
#include <libavformat/avformat.h>
#include <libavcodec/avcodec.h>
#include <libavutil/imgutils.h>
}

namespace CyberCap {

// Device type constants
constexpr uint8_t DEV_ICM42688 = 1;
constexpr uint8_t DEV_AK09940 = 2;

// Accelerometer/Gyroscope scale factors
constexpr float ACC_SENSITIVITY_4G = 4000.0f / 32768.0f;    // ±4g default
constexpr float GYRO_SENSITIVITY_1000DPS = 1000.0f / 32768.0f;  // ±1000 dps default

TimestampExtractor::TimestampExtractor() {
}

TimestampExtractor::~TimestampExtractor() {
}

bool TimestampExtractor::init() {
    LOG_INFO("Initializing timestamp extractor (visual encoding decoder)");
    LOG_INFO("Encoding: 8x8 pixel blocks, group size: 16 bytes");
    return true;
}

uint32_t TimestampExtractor::bytes_to_u32(const uint8_t* data) {
    uint32_t val = data[0];
    val = (val << 8) | data[1];
    val = (val << 8) | data[2];
    val = (val << 8) | data[3];
    return val;
}

uint16_t TimestampExtractor::bytes_to_u16(const uint8_t* data) {
    uint16_t val = data[0];
    val = (val << 8) | data[1];
    return val;
}

uint32_t TimestampExtractor::decode_line(const uint8_t* pixel_row, uint32_t row_width,
                                          uint32_t bytes_per_pixel, uint8_t* output_data) {
    // Temporary bit buffer
    std::vector<uint8_t> bit_data(row_width);
    uint32_t bit_index = 0;

    // Middle channel index (use green channel for RGB, or single channel for grayscale)
    uint32_t channel_offset = bytes_per_pixel / 2;

    // Check if this row contains encoded data (should start with white pixels > 220)
    // Debug: log first few pixel values on failure
    static std::atomic<int> debug_count{0};
    if (pixel_row[0] <= PIXEL_VAL_1_THRESHOLD ||
        pixel_row[1] <= PIXEL_VAL_1_THRESHOLD ||
        pixel_row[2] <= PIXEL_VAL_1_THRESHOLD ||
        pixel_row[3] <= PIXEL_VAL_1_THRESHOLD) {
        // Log first few failures to help debug
        const int cur = debug_count.fetch_add(1, std::memory_order_relaxed);
        if (cur < 10) {
            LOG_DEBUG("decode_line: first 8 pixels = [" +
                      std::to_string(pixel_row[0]) + ", " +
                      std::to_string(pixel_row[1]) + ", " +
                      std::to_string(pixel_row[2]) + ", " +
                      std::to_string(pixel_row[3]) + ", " +
                      std::to_string(pixel_row[4]) + ", " +
                      std::to_string(pixel_row[5]) + ", " +
                      std::to_string(pixel_row[6]) + ", " +
                      std::to_string(pixel_row[7]) +
                      "] (need all > " + std::to_string(PIXEL_VAL_1_THRESHOLD) + " for white marker)");
        }
        // Not an encoding row (doesn't start with white marker)
        return 0;
    }

    // Find start of encoded data (skip leading white pixels)
    uint32_t x = 0;
    for (x = 0; x < row_width; x++) {
        if (pixel_row[x * bytes_per_pixel + channel_offset] < PIXEL_VAL_1_THRESHOLD) {
            // Found first non-white pixel, offset by half block to center
            x += ENCODE_BLOCK_SIZE / 2;
            break;
        }
    }

    // Extract encoded bits
    for (; x < row_width; x += ENCODE_BLOCK_SIZE) {
        // Sample two adjacent pixels for robustness
        uint16_t val = pixel_row[x * bytes_per_pixel + channel_offset] +
                       pixel_row[(x + 1) * bytes_per_pixel + channel_offset];

        if (val < (PIXEL_VAL_0_THRESHOLD << 1)) {
            // Black - bit is 0
            bit_data[bit_index++] = 0;
        } else if (val < (PIXEL_VAL_1_THRESHOLD << 1)) {
            // Gray/medium - bit is 1
            bit_data[bit_index++] = 1;
        } else {
            // White - end marker
            break;
        }
    }

    // Convert bits to bytes (LSB first within each byte)
    uint32_t byte_count = bit_index / 8;
    for (uint32_t i = 0; i < byte_count; i++) {
        uint8_t byte_val = 0;
        byte_val |= bit_data[i * 8 + 0] << 0;
        byte_val |= bit_data[i * 8 + 1] << 1;
        byte_val |= bit_data[i * 8 + 2] << 2;
        byte_val |= bit_data[i * 8 + 3] << 3;
        byte_val |= bit_data[i * 8 + 4] << 4;
        byte_val |= bit_data[i * 8 + 5] << 5;
        byte_val |= bit_data[i * 8 + 6] << 6;
        byte_val |= bit_data[i * 8 + 7] << 7;
        output_data[i] = byte_val;
    }

    return byte_count;
}

void TimestampExtractor::parse_group_header(const uint8_t* group_data, GroupHeader& header) {
    memset(&header, 0, sizeof(header));

    // Check for old protocol (bytes 0-7 identical to bytes 8-15)
    bool old_protocol = (group_data[0] == group_data[8]) &&
                        (group_data[1] == group_data[9]) &&
                        (group_data[2] == group_data[10]) &&
                        (group_data[3] == group_data[11]) &&
                        (group_data[4] == group_data[12]) &&
                        (group_data[5] == group_data[13]) &&
                        (group_data[6] == group_data[14]) &&
                        (group_data[7] == group_data[15]);

    if (old_protocol) {
        header.protocol_type = 0;
        header.device_types[0] = DEV_ICM42688;
        header.device_data_sizes[0] = 11;

        // Timestamps in bytes 0-3 and 4-7
        header.exp_time_start = bytes_to_u32(group_data);
        header.exp_time_end = bytes_to_u32(group_data + 4);
    } else {
        // New protocol - parse header fields
        header.protocol_type = group_data[0] >> 4;  // bits [63:60]

        header.device_types[0] = ((group_data[0] & 0x0F) << 4) | ((group_data[1] & 0xF0) >> 4);
        header.device_data_sizes[0] = group_data[1] & 0x0F;

        header.device_types[1] = group_data[2];
        header.device_data_sizes[1] = group_data[3] >> 4;

        header.device_types[2] = ((group_data[3] & 0x0F) << 4) | ((group_data[4] & 0xF0) >> 4);
        header.device_data_sizes[2] = group_data[4] & 0x0F;

        header.device_types[3] = group_data[5];
        header.device_data_sizes[3] = group_data[6] >> 4;

        header.device_types[4] = ((group_data[6] & 0x0F) << 4) | ((group_data[7] & 0xF0) >> 4);
        header.device_data_sizes[4] = group_data[7] & 0x0F;

        // Timestamps in bytes 8-11 and 12-15
        header.exp_time_start = bytes_to_u32(group_data + 8);
        header.exp_time_end = bytes_to_u32(group_data + 12);
    }
}

bool TimestampExtractor::has_embedded_timestamp(uint32_t width) {
    // Known widths with embedded timestamp: 4000, 2720, etc.
    // These have 160 extra pixels on the left for encoded data
    return (width == 4000 || width == 2720 || width == 3200 ||
            (width > 0 && (width % 160 == 0) && (width - EMBEDDED_DATA_WIDTH) % 640 == 0));
}

uint32_t TimestampExtractor::get_crop_width(uint32_t width) {
    if (has_embedded_timestamp(width)) {
        return EMBEDDED_DATA_WIDTH;  // 160 pixels
    }
    return 0;
}

uint32_t TimestampExtractor::get_target_width(uint32_t width) {
    return width - get_crop_width(width);
}

ExposureTimestamp TimestampExtractor::extract_timestamp(const uint8_t* frame_data,
                                                         uint32_t width, uint32_t height,
                                                         uint32_t bytes_per_pixel,
                                                         uint32_t bytes_per_line) {
    ExposureTimestamp result = {0, 0, 0, false};

    if (!frame_data || width == 0 || height == 0 || bytes_per_pixel == 0) {
        return result;
    }

    const uint32_t min_bytes_per_line = width * bytes_per_pixel;
    const uint32_t stride_bytes =
        (bytes_per_line == 0 || bytes_per_line < min_bytes_per_line) ? min_bytes_per_line : bytes_per_line;

    // Check if this frame has embedded timestamp
    if (!has_embedded_timestamp(width)) {
        LOG_DEBUG("Frame width " + std::to_string(width) + " does not have embedded timestamp");
        return result;
    }

    // Buffer for decoded data (enough for header group)
    uint8_t frame_buffer[1024];
    uint32_t frame_buffer_size = 0;
    uint8_t line_data[512];

    // The encoded data is in the LEFT side of the image (first 160 pixels)
    // Reference code reads from BMP which is bottom-up, so row (height-3) = near TOP of displayed image
    // YUV frames from FFmpeg are top-down, so we read from row 2-3 (near TOP)
    // Then go downward every 8 rows
    int32_t start_row = 2;  // Start near top of frame (BMP row height-3 maps to YUV row ~2)

    // Read first group (16 bytes) to get header
    uint32_t total_needed = GROUP_DATA_SIZE;
    uint32_t line_index = 0;

    for (line_index = 0; line_index < total_needed && frame_buffer_size < total_needed; line_index++) {
        // Go downward from start_row (top-down YUV frame, unlike bottom-up BMP)
        int32_t row_index = start_row + (line_index * ENCODE_BLOCK_SIZE);
        if (row_index < 0 || row_index >= (int32_t)height) {
            break;
        }

        // Get pointer to this row's pixel data (only the left EMBEDDED_DATA_WIDTH pixels)
        const uint8_t* row_ptr = frame_data + (static_cast<uint32_t>(row_index) * stride_bytes);

        // Debug: log which row we're reading on first attempt
        static std::atomic<bool> logged_row_info{false};
        bool expected = false;
        if (line_index == 0 && logged_row_info.compare_exchange_strong(expected, true, std::memory_order_relaxed)) {
            LOG_DEBUG("extract_timestamp: reading from row " + std::to_string(row_index) +
                      " (start_row=" + std::to_string(start_row) +
                      ", frame " + std::to_string(width) + "x" + std::to_string(height) + ")");
        }

        memset(line_data, 0, sizeof(line_data));
        // Only decode from the embedded data region (left 160 pixels)
        uint32_t decoded_bytes = decode_line(row_ptr, EMBEDDED_DATA_WIDTH, bytes_per_pixel, line_data);

        if (decoded_bytes > 0) {
            memcpy(frame_buffer + frame_buffer_size, line_data, decoded_bytes);
            frame_buffer_size += decoded_bytes;
        }

        if (frame_buffer_size >= total_needed) {
            break;
        }
    }

    // Parse header to get timestamps
    if (frame_buffer_size >= GROUP_DATA_SIZE) {
        GroupHeader header;
        parse_group_header(frame_buffer, header);

        result.start_us = header.exp_time_start;
        result.end_us = header.exp_time_end;

        // Handle 32-bit timestamp rollover
        if (result.end_us < result.start_us) {
            result.end_us += (1ULL << 32);
        }

        // Use exp_time_end for synchronization
        result.sync_timestamp_us = result.end_us;
        result.valid = true;

        // LOG_DEBUG("Extracted timestamp: start=" + std::to_string(result.start_us) +
        //           "us, end=" + std::to_string(result.end_us) +
        //           "us, exposure=" + std::to_string(result.end_us - result.start_us) + "us" +
        //           ", sync_ts=" + std::to_string(result.sync_timestamp_us) + "us");
    } else {
        LOG_DEBUG("Failed to decode timestamp: only got " +
                  std::to_string(frame_buffer_size) + " bytes, needed " +
                  std::to_string(GROUP_DATA_SIZE));
    }

    return result;
}

CroppedFrame TimestampExtractor::extract_and_crop(const uint8_t* frame_data,
                                                   uint32_t width, uint32_t height,
                                                   uint32_t bytes_per_pixel,
                                                   uint32_t bytes_per_line) {
    CroppedFrame result = {nullptr, 0, 0, 0, {0, 0, 0, false}};

    if (!frame_data || width == 0 || height == 0 || bytes_per_pixel == 0) {
        return result;
    }

    const uint32_t min_bytes_per_line = width * bytes_per_pixel;
    const uint32_t stride_bytes =
        (bytes_per_line == 0 || bytes_per_line < min_bytes_per_line) ? min_bytes_per_line : bytes_per_line;

    // Extract timestamp first
    result.timestamp = extract_timestamp(frame_data, width, height, bytes_per_pixel, stride_bytes);

    // Determine crop amount
    uint32_t crop_pixels = get_crop_width(width);
    uint32_t new_width = width - crop_pixels;

    result.width = new_width;
    result.height = height;
    result.bytes_per_pixel = bytes_per_pixel;

    if (crop_pixels == 0) {
        // No cropping needed - copy entire frame
        const size_t row_size = static_cast<size_t>(width) * bytes_per_pixel;
        size_t data_size = row_size * static_cast<size_t>(height);
        result.data = new uint8_t[data_size];
        for (uint32_t y = 0; y < height; y++) {
            const uint8_t* src_row = frame_data + (static_cast<size_t>(y) * stride_bytes);
            uint8_t* dst_row = result.data + (static_cast<size_t>(y) * row_size);
            memcpy(dst_row, src_row, row_size);
        }
        result.width = width;
    } else {
        // Crop left side - allocate new buffer and copy row by row
        size_t new_row_size = new_width * bytes_per_pixel;
        size_t old_row_size = width * bytes_per_pixel;
        size_t crop_offset = crop_pixels * bytes_per_pixel;

        result.data = new uint8_t[new_width * height * bytes_per_pixel];

        for (uint32_t y = 0; y < height; y++) {
            const uint8_t* src_row = frame_data + (static_cast<size_t>(y) * stride_bytes) + crop_offset;
            uint8_t* dst_row = result.data + (y * new_row_size);
            memcpy(dst_row, src_row, new_row_size);
        }

        LOG_DEBUG("Cropped frame: " + std::to_string(width) + "x" + std::to_string(height) +
                  " -> " + std::to_string(new_width) + "x" + std::to_string(height) +
                  " (removed " + std::to_string(crop_pixels) + " pixels from left)");
    }

    return result;
}

ExposureTimestamp TimestampExtractor::extract_timestamp_from_embedded_y_strip(const uint8_t* y_strip,
                                                                             uint32_t height,
                                                                             uint32_t bytes_per_line) {
    ExposureTimestamp result = {0, 0, 0, false};
    if (!y_strip || height == 0) {
        return result;
    }

    // Strip is always the left EMBEDDED_DATA_WIDTH pixels of the luma plane (1 byte per pixel).
    const uint32_t min_bytes_per_line = EMBEDDED_DATA_WIDTH;
    const uint32_t stride_bytes =
        (bytes_per_line == 0 || bytes_per_line < min_bytes_per_line) ? min_bytes_per_line : bytes_per_line;

    uint8_t frame_buffer[1024];
    uint32_t frame_buffer_size = 0;
    uint8_t line_data[512];

    // Same sampling strategy as full-frame path: start near top and step by 8 rows.
    const int32_t start_row = 2;
    const uint32_t total_needed = GROUP_DATA_SIZE;

    for (uint32_t line_index = 0; line_index < total_needed && frame_buffer_size < total_needed; line_index++) {
        const int32_t row_index = start_row + static_cast<int32_t>(line_index * ENCODE_BLOCK_SIZE);
        if (row_index < 0 || row_index >= static_cast<int32_t>(height)) {
            break;
        }

        const uint8_t* row_ptr = y_strip + (static_cast<uint32_t>(row_index) * stride_bytes);
        memset(line_data, 0, sizeof(line_data));
        const uint32_t decoded_bytes = decode_line(row_ptr, EMBEDDED_DATA_WIDTH, /*bytes_per_pixel=*/1, line_data);
        if (decoded_bytes > 0) {
            memcpy(frame_buffer + frame_buffer_size, line_data, decoded_bytes);
            frame_buffer_size += decoded_bytes;
        }
    }

    if (frame_buffer_size >= GROUP_DATA_SIZE) {
        GroupHeader header;
        parse_group_header(frame_buffer, header);

        result.start_us = header.exp_time_start;
        result.end_us = header.exp_time_end;
        if (result.end_us < result.start_us) {
            result.end_us += (1ULL << 32);
        }
        result.sync_timestamp_us = result.end_us;
        result.valid = true;
    }

    return result;
}

uint64_t TimestampExtractor::extract_timestamp(const uint8_t* frame_data, uint32_t frame_size) {
    // Legacy interface - cannot extract from raw MJPEG without dimensions
    // Return 0 to indicate extraction not possible
    (void)frame_data;
    (void)frame_size;
    return 0;
}

uint64_t TimestampExtractor::extract_timestamp_from_mjpeg(const uint8_t* mjpeg_data, uint32_t mjpeg_size) {
    if (!mjpeg_data || mjpeg_size == 0) {
        return 0;
    }

    // Use FFmpeg to decode MJPEG and extract timestamp
    // We'll decode the entire frame but only extract the timestamp region
    AVFormatContext* format_ctx = nullptr;
    AVCodecContext* codec_ctx = nullptr;
    AVFrame* frame = nullptr;
    AVPacket* packet = nullptr;
    uint64_t result = 0;

    try {
        // Create format context for MJPEG
        format_ctx = avformat_alloc_context();
        if (!format_ctx) {
            LOG_ERROR("Failed to allocate format context for MJPEG timestamp extraction");
            return 0;
        }

        // Create custom buffer for MJPEG data
        uint8_t* buffer = (uint8_t*)av_malloc(mjpeg_size);
        if (!buffer) {
            LOG_ERROR("Failed to allocate buffer for MJPEG data");
            return 0;
        }
        memcpy(buffer, mjpeg_data, mjpeg_size);

        // Create AVIO context with custom buffer
        AVIOContext* avio_ctx = avio_alloc_context(buffer, mjpeg_size, 0, nullptr, nullptr, nullptr, nullptr);
        if (!avio_ctx) {
            av_free(buffer);
            LOG_ERROR("Failed to allocate AVIO context");
            return 0;
        }

        format_ctx->pb = avio_ctx;
        format_ctx->flags |= AVFMT_FLAG_CUSTOM_IO;

        // Open input (our custom buffer)
        if (avformat_open_input(&format_ctx, "mjpeg", nullptr, nullptr) < 0) {
            LOG_ERROR("Failed to open MJPEG input for timestamp extraction");
            goto cleanup;
        }

        // Find stream info
        if (avformat_find_stream_info(format_ctx, nullptr) < 0) {
            LOG_ERROR("Failed to find stream info in MJPEG");
            goto cleanup;
        }

        // Find video stream and decoder
        int video_stream_index = -1;
        for (unsigned int i = 0; i < format_ctx->nb_streams; i++) {
            if (format_ctx->streams[i]->codecpar->codec_type == AVMEDIA_TYPE_VIDEO) {
                video_stream_index = i;
                break;
            }
        }

        if (video_stream_index == -1) {
            LOG_ERROR("No video stream found in MJPEG");
            goto cleanup;
        }

        // Get decoder
        const AVCodec* codec = avcodec_find_decoder(AV_CODEC_ID_MJPEG);
        if (!codec) {
            LOG_ERROR("MJPEG decoder not found");
            goto cleanup;
        }

        // Create codec context
        codec_ctx = avcodec_alloc_context3(codec);
        if (!codec_ctx) {
            LOG_ERROR("Failed to allocate MJPEG decoder context");
            goto cleanup;
        }

        // Copy codec parameters
        if (avcodec_parameters_to_context(codec_ctx, format_ctx->streams[video_stream_index]->codecpar) < 0) {
            LOG_ERROR("Failed to copy codec parameters");
            goto cleanup;
        }

        // Open decoder
        if (avcodec_open2(codec_ctx, codec, nullptr) < 0) {
            LOG_ERROR("Failed to open MJPEG decoder");
            goto cleanup;
        }

        // Allocate frame and packet
        frame = av_frame_alloc();
        packet = av_packet_alloc();
        if (!frame || !packet) {
            LOG_ERROR("Failed to allocate frame or packet");
            goto cleanup;
        }

        // Read and decode the frame
        int ret = av_read_frame(format_ctx, packet);
        if (ret < 0) {
            LOG_ERROR("Failed to read frame from MJPEG");
            goto cleanup;
        }

        ret = avcodec_send_packet(codec_ctx, packet);
        if (ret < 0) {
            LOG_ERROR("Failed to send packet to MJPEG decoder");
            goto cleanup;
        }

        ret = avcodec_receive_frame(codec_ctx, frame);
        if (ret < 0) {
            LOG_ERROR("Failed to receive frame from MJPEG decoder");
            goto cleanup;
        }

        // Extract timestamp from decoded frame
        ExposureTimestamp ts = extract_timestamp(
            frame->data[0],  // Y plane
            frame->width,
            frame->height,
            1,  // Y plane is single channel
            static_cast<uint32_t>(frame->linesize[0])
        );

        if (ts.valid) {
            result = ts.sync_timestamp_us;
            // Note: detailed extraction log already printed by extract_timestamp()
        }

    } catch (...) {
        LOG_ERROR("Exception in MJPEG timestamp extraction");
        result = 0;
    }

cleanup:
    // Cleanup
    if (packet) av_packet_free(&packet);
    if (frame) av_frame_free(&frame);
    if (codec_ctx) avcodec_free_context(&codec_ctx);
    if (format_ctx) {
        if (format_ctx->pb) {
            if (format_ctx->pb->buffer) {
                av_free(format_ctx->pb->buffer);
            }
            avio_context_free(&format_ctx->pb);
        }
        avformat_close_input(&format_ctx);
    }

    return result;
}

std::vector<IMUData> TimestampExtractor::extract_imu_data(const uint8_t* frame_data,
                                                          uint32_t width, uint32_t height,
                                                          uint32_t bytes_per_pixel,
                                                          uint32_t bytes_per_line) {
    std::vector<IMUData> imu_samples;

    if (!frame_data || width == 0 || height == 0 || bytes_per_pixel == 0) {
        return imu_samples;
    }

    const uint32_t min_bytes_per_line = width * bytes_per_pixel;
    const uint32_t stride_bytes =
        (bytes_per_line == 0 || bytes_per_line < min_bytes_per_line) ? min_bytes_per_line : bytes_per_line;

    // Check if this frame has embedded data
    if (!has_embedded_timestamp(width)) {
        return imu_samples;
    }

    // Buffer for decoded data
    uint8_t frame_buffer[2048];
    uint32_t frame_buffer_size = 0;
    uint8_t line_data[512];

    // YUV frames are top-down (unlike BMP which is bottom-up)
    // Start from row 2 and go downward
    int32_t start_row = 2;

    // First pass: decode header to determine total data size
    uint32_t total_needed = GROUP_DATA_SIZE;  // Start with just header
    uint32_t line_index = 0;

    for (line_index = 0; frame_buffer_size < total_needed; line_index++) {
        // Go downward from start_row (top-down YUV frame)
        int32_t row_index = start_row + (line_index * ENCODE_BLOCK_SIZE);
        if (row_index < 0 || row_index >= (int32_t)height) {
            break;
        }

        // Read only from the left EMBEDDED_DATA_WIDTH pixels
        const uint8_t* row_ptr = frame_data + (static_cast<uint32_t>(row_index) * stride_bytes);
        memset(line_data, 0, sizeof(line_data));
        uint32_t decoded_bytes = decode_line(row_ptr, EMBEDDED_DATA_WIDTH, bytes_per_pixel, line_data);

        if (decoded_bytes > 0) {
            memcpy(frame_buffer + frame_buffer_size, line_data, decoded_bytes);
            frame_buffer_size += decoded_bytes;
        }

        // After first group, parse header to get actual total size
        if (frame_buffer_size >= GROUP_DATA_SIZE && total_needed == GROUP_DATA_SIZE) {
            GroupHeader header;
            parse_group_header(frame_buffer, header);

            // Calculate total groups needed
            uint32_t group_count = 1 + header.device_data_sizes[0] +
                                   header.device_data_sizes[1] +
                                   header.device_data_sizes[2] +
                                   header.device_data_sizes[3] +
                                   header.device_data_sizes[4];
            total_needed = GROUP_DATA_SIZE * group_count;

            if (total_needed > sizeof(frame_buffer)) {
                total_needed = sizeof(frame_buffer);
            }
        }
    }

    // Continue decoding remaining data
    for (; frame_buffer_size < total_needed; line_index++) {
        // Go downward from start_row (top-down YUV frame)
        int32_t row_index = start_row + (line_index * ENCODE_BLOCK_SIZE);
        if (row_index < 0 || row_index >= (int32_t)height) {
            break;
        }

        const uint8_t* row_ptr = frame_data + (static_cast<uint32_t>(row_index) * stride_bytes);
        memset(line_data, 0, sizeof(line_data));
        uint32_t decoded_bytes = decode_line(row_ptr, EMBEDDED_DATA_WIDTH, bytes_per_pixel, line_data);

        if (decoded_bytes > 0) {
            memcpy(frame_buffer + frame_buffer_size, line_data, decoded_bytes);
            frame_buffer_size += decoded_bytes;
        }
    }

    // Parse header and extract IMU data
    if (frame_buffer_size >= GROUP_DATA_SIZE) {
        GroupHeader header;
        parse_group_header(frame_buffer, header);

        uint32_t group_index = 1;  // Skip header group

        // Process each device type
        for (int dev = 0; dev < 5; dev++) {
            if (header.device_types[dev] == DEV_ICM42688) {
                // Extract ICM42688 IMU samples
                for (uint8_t i = 0; i < header.device_data_sizes[dev]; i++) {
                    uint32_t offset = group_index * GROUP_DATA_SIZE;
                    if (offset + GROUP_DATA_SIZE > frame_buffer_size) {
                        break;
                    }

                    const uint8_t* imu_data = frame_buffer + offset;

                    IMUData sample;
                    sample.timestamp_us = bytes_to_u32(imu_data);

                    // Extract raw 16-bit values and convert to physical units
                    int16_t raw_acc_x = (int16_t)bytes_to_u16(imu_data + 4);
                    int16_t raw_acc_y = (int16_t)bytes_to_u16(imu_data + 6);
                    int16_t raw_acc_z = (int16_t)bytes_to_u16(imu_data + 8);
                    int16_t raw_gyro_x = (int16_t)bytes_to_u16(imu_data + 10);
                    int16_t raw_gyro_y = (int16_t)bytes_to_u16(imu_data + 12);
                    int16_t raw_gyro_z = (int16_t)bytes_to_u16(imu_data + 14);

                    // Check for error condition (all -1 or gyro_x = -32768)
                    if ((raw_acc_x == -1 && raw_acc_y == -1 && raw_acc_z == -1) ||
                        raw_gyro_x == -32768) {
                        // Invalid sample, skip
                        group_index++;
                        continue;
                    }

                    sample.accel_x = raw_acc_x * ACC_SENSITIVITY_4G;
                    sample.accel_y = raw_acc_y * ACC_SENSITIVITY_4G;
                    sample.accel_z = raw_acc_z * ACC_SENSITIVITY_4G;
                    sample.gyro_x = raw_gyro_x * GYRO_SENSITIVITY_1000DPS;
                    sample.gyro_y = raw_gyro_y * GYRO_SENSITIVITY_1000DPS;
                    sample.gyro_z = raw_gyro_z * GYRO_SENSITIVITY_1000DPS;

                    imu_samples.push_back(sample);
                    group_index++;
                }
            } else {
                // Skip other device types
                group_index += header.device_data_sizes[dev];
            }
        }
    }

    if (!imu_samples.empty()) {
        LOG_DEBUG("Extracted " + std::to_string(imu_samples.size()) + " IMU samples from frame");
    }

    return imu_samples;
}

std::vector<IMUData> TimestampExtractor::extract_imu_data_from_embedded_y_strip(const uint8_t* y_strip,
                                                                                uint32_t height,
                                                                                uint32_t bytes_per_line) {
    std::vector<IMUData> imu_samples;
    if (!y_strip || height == 0) {
        return imu_samples;
    }

    const uint32_t min_bytes_per_line = EMBEDDED_DATA_WIDTH;
    const uint32_t stride_bytes =
        (bytes_per_line == 0 || bytes_per_line < min_bytes_per_line) ? min_bytes_per_line : bytes_per_line;

    uint8_t frame_buffer[2048];
    uint32_t frame_buffer_size = 0;
    uint8_t line_data[512];

    const int32_t start_row = 2;
    uint32_t total_needed = GROUP_DATA_SIZE;
    uint32_t line_index = 0;

    // First pass: decode header to determine total data size.
    for (line_index = 0; frame_buffer_size < total_needed; line_index++) {
        const int32_t row_index = start_row + static_cast<int32_t>(line_index * ENCODE_BLOCK_SIZE);
        if (row_index < 0 || row_index >= static_cast<int32_t>(height)) {
            break;
        }

        const uint8_t* row_ptr = y_strip + (static_cast<uint32_t>(row_index) * stride_bytes);
        memset(line_data, 0, sizeof(line_data));
        const uint32_t decoded_bytes = decode_line(row_ptr, EMBEDDED_DATA_WIDTH, /*bytes_per_pixel=*/1, line_data);
        if (decoded_bytes > 0) {
            memcpy(frame_buffer + frame_buffer_size, line_data, decoded_bytes);
            frame_buffer_size += decoded_bytes;
        }

        if (frame_buffer_size >= GROUP_DATA_SIZE && total_needed == GROUP_DATA_SIZE) {
            GroupHeader header;
            parse_group_header(frame_buffer, header);

            uint32_t group_count = 1 + header.device_data_sizes[0] +
                                   header.device_data_sizes[1] +
                                   header.device_data_sizes[2] +
                                   header.device_data_sizes[3] +
                                   header.device_data_sizes[4];
            total_needed = GROUP_DATA_SIZE * group_count;
            if (total_needed > sizeof(frame_buffer)) {
                total_needed = sizeof(frame_buffer);
            }
        }
    }

    // Continue decoding remaining data.
    for (; frame_buffer_size < total_needed; line_index++) {
        const int32_t row_index = start_row + static_cast<int32_t>(line_index * ENCODE_BLOCK_SIZE);
        if (row_index < 0 || row_index >= static_cast<int32_t>(height)) {
            break;
        }

        const uint8_t* row_ptr = y_strip + (static_cast<uint32_t>(row_index) * stride_bytes);
        memset(line_data, 0, sizeof(line_data));
        const uint32_t decoded_bytes = decode_line(row_ptr, EMBEDDED_DATA_WIDTH, /*bytes_per_pixel=*/1, line_data);
        if (decoded_bytes > 0) {
            memcpy(frame_buffer + frame_buffer_size, line_data, decoded_bytes);
            frame_buffer_size += decoded_bytes;
        }
    }

    if (frame_buffer_size >= GROUP_DATA_SIZE) {
        GroupHeader header;
        parse_group_header(frame_buffer, header);

        uint32_t group_index = 1;  // Skip header group
        for (int dev = 0; dev < 5; dev++) {
            if (header.device_types[dev] == DEV_ICM42688) {
                for (uint8_t i = 0; i < header.device_data_sizes[dev]; i++) {
                    const uint32_t offset = group_index * GROUP_DATA_SIZE;
                    if (offset + GROUP_DATA_SIZE > frame_buffer_size) {
                        break;
                    }

                    const uint8_t* imu_data = frame_buffer + offset;
                    IMUData sample;
                    sample.timestamp_us = bytes_to_u32(imu_data);

                    const int16_t raw_acc_x = (int16_t)bytes_to_u16(imu_data + 4);
                    const int16_t raw_acc_y = (int16_t)bytes_to_u16(imu_data + 6);
                    const int16_t raw_acc_z = (int16_t)bytes_to_u16(imu_data + 8);
                    const int16_t raw_gyro_x = (int16_t)bytes_to_u16(imu_data + 10);
                    const int16_t raw_gyro_y = (int16_t)bytes_to_u16(imu_data + 12);
                    const int16_t raw_gyro_z = (int16_t)bytes_to_u16(imu_data + 14);

                    if ((raw_acc_x == -1 && raw_acc_y == -1 && raw_acc_z == -1) ||
                        raw_gyro_x == -32768) {
                        group_index++;
                        continue;
                    }

                    sample.accel_x = raw_acc_x * ACC_SENSITIVITY_4G;
                    sample.accel_y = raw_acc_y * ACC_SENSITIVITY_4G;
                    sample.accel_z = raw_acc_z * ACC_SENSITIVITY_4G;
                    sample.gyro_x = raw_gyro_x * GYRO_SENSITIVITY_1000DPS;
                    sample.gyro_y = raw_gyro_y * GYRO_SENSITIVITY_1000DPS;
                    sample.gyro_z = raw_gyro_z * GYRO_SENSITIVITY_1000DPS;

                    imu_samples.push_back(sample);
                    group_index++;
                }
            } else {
                group_index += header.device_data_sizes[dev];
            }
        }
    }

    return imu_samples;
}

}
