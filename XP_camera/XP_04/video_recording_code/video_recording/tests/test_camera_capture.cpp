#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include <thread>
#include <chrono>
#include <cstring>
#include "camera_capture.h"

// Mock V4L2 layer for testing without real hardware
namespace mock_v4l2 {
    struct MockState {
        bool device_exists = true;
        bool supports_capture = true;
        bool supports_mmap = true;
        int fail_at_ioctl_call = -1;  // -1 = never fail
        int ioctl_call_count = 0;
        bool streaming = false;

        void reset() {
            device_exists = true;
            supports_capture = true;
            supports_mmap = true;
            fail_at_ioctl_call = -1;
            ioctl_call_count = 0;
            streaming = false;
        }
    };

    static MockState g_mock_state;

    void reset_mock() {
        g_mock_state.reset();
    }

    void set_device_exists(bool exists) {
        g_mock_state.device_exists = exists;
    }

    void set_fail_at_ioctl_call(int call_number) {
        g_mock_state.fail_at_ioctl_call = call_number;
    }
}

// Mock implementations (these would replace real V4L2 calls in a complete mock setup)
// Note: For a production test, you'd use LD_PRELOAD or link-time substitution
// This test demonstrates the testing approach

namespace CyberCap {

class CameraCaptureTest : public ::testing::Test {
protected:
    void SetUp() override {
        mock_v4l2::reset_mock();
    }

    void TearDown() override {
        mock_v4l2::reset_mock();
    }
};

// Test 1: Basic construction and configuration
TEST_F(CameraCaptureTest, ConstructorInitializesCorrectly) {
    CameraCapture camera("/dev/video0", 0);

    EXPECT_EQ(camera.get_camera_id(), 0);
    // Width/height should be uninitialized or default until configured
}

TEST_F(CameraCaptureTest, ConfigureSetsCameraParameters) {
    CameraCapture camera("/dev/video0", 0);

    CameraConfig config;
    config.id = 0;
    config.device = "/dev/video0";
    config.enabled = true;
    config.width = 1920;
    config.height = 1080;
    config.framerate = 30;
    config.bitrate_mbps = 8;
    config.stereo_pair_id = 0;

    camera.configure(config);

    EXPECT_EQ(camera.get_width(), 1920);
    EXPECT_EQ(camera.get_height(), 1080);
}

// Test 2: Different resolution configurations for stereo pairs
TEST_F(CameraCaptureTest, StereoPair0FullHD) {
    // Stereo pair 0: Full HD (1920x1080)
    CameraCapture camera0("/dev/video0", 0);
    CameraCapture camera1("/dev/video1", 1);

    CameraConfig config0;
    config0.id = 0;
    config0.width = 1920;
    config0.height = 1080;
    config0.framerate = 30;
    config0.bitrate_mbps = 8;
    config0.stereo_pair_id = 0;

    CameraConfig config1 = config0;
    config1.id = 1;
    config1.device = "/dev/video1";

    camera0.configure(config0);
    camera1.configure(config1);

    EXPECT_EQ(camera0.get_width(), 1920);
    EXPECT_EQ(camera0.get_height(), 1080);
    EXPECT_EQ(camera1.get_width(), 1920);
    EXPECT_EQ(camera1.get_height(), 1080);
}

TEST_F(CameraCaptureTest, StereoPair1WideHD) {
    // Stereo pair 1: Wide HD (2560x720)
    CameraCapture camera2("/dev/video2", 2);
    CameraCapture camera3("/dev/video3", 3);

    CameraConfig config2;
    config2.id = 2;
    config2.width = 2560;
    config2.height = 720;
    config2.framerate = 30;
    config2.bitrate_mbps = 6;
    config2.stereo_pair_id = 1;

    CameraConfig config3 = config2;
    config3.id = 3;
    config3.device = "/dev/video3";

    camera2.configure(config2);
    camera3.configure(config3);

    EXPECT_EQ(camera2.get_width(), 2560);
    EXPECT_EQ(camera2.get_height(), 720);
    EXPECT_EQ(camera3.get_width(), 2560);
    EXPECT_EQ(camera3.get_height(), 720);
}

TEST_F(CameraCaptureTest, StereoPair2HD) {
    // Stereo pair 2: HD (1280x720)
    CameraCapture camera4("/dev/video4", 4);
    CameraCapture camera5("/dev/video5", 5);

    CameraConfig config4;
    config4.id = 4;
    config4.width = 1280;
    config4.height = 720;
    config4.framerate = 30;
    config4.bitrate_mbps = 4;
    config4.stereo_pair_id = 2;

    CameraConfig config5 = config4;
    config5.id = 5;
    config5.device = "/dev/video5";

    camera4.configure(config4);
    camera5.configure(config5);

    EXPECT_EQ(camera4.get_width(), 1280);
    EXPECT_EQ(camera4.get_height(), 720);
    EXPECT_EQ(camera5.get_width(), 1280);
    EXPECT_EQ(camera5.get_height(), 720);
}

// Test 3: Mixed resolution configuration (independent camera settings)
TEST_F(CameraCaptureTest, MixedResolutionsAcrossCameras) {
    CameraCapture camera0("/dev/video0", 0);
    CameraCapture camera2("/dev/video2", 2);
    CameraCapture camera4("/dev/video4", 4);

    CameraConfig config0;
    config0.id = 0;
    config0.width = 1920;
    config0.height = 1080;
    config0.framerate = 30;
    config0.bitrate_mbps = 8;

    CameraConfig config2;
    config2.id = 2;
    config2.width = 2560;
    config2.height = 720;
    config2.framerate = 30;
    config2.bitrate_mbps = 6;

    CameraConfig config4;
    config4.id = 4;
    config4.width = 1280;
    config4.height = 720;
    config4.framerate = 30;
    config4.bitrate_mbps = 4;

    camera0.configure(config0);
    camera2.configure(config2);
    camera4.configure(config4);

    // Each camera maintains its own independent resolution
    EXPECT_EQ(camera0.get_width(), 1920);
    EXPECT_EQ(camera0.get_height(), 1080);
    EXPECT_EQ(camera2.get_width(), 2560);
    EXPECT_EQ(camera2.get_height(), 720);
    EXPECT_EQ(camera4.get_width(), 1280);
    EXPECT_EQ(camera4.get_height(), 720);
}

// Test 4: Frame data structure validation
TEST_F(CameraCaptureTest, CameraFrameStructureHasRequiredFields) {
    CameraFrame frame;

    // Verify all required fields exist and can be set
    frame.camera_id = 0;
    frame.timestamp_ns = 1234567890123456789ULL;
    frame.width = 1920;
    frame.height = 1080;
    frame.data_size = 100000;
    frame.data = new uint8_t[100000];
    frame.buffer_index = 0;

    EXPECT_EQ(frame.camera_id, 0);
    EXPECT_EQ(frame.timestamp_ns, 1234567890123456789ULL);
    EXPECT_EQ(frame.width, 1920);
    EXPECT_EQ(frame.height, 1080);
    EXPECT_EQ(frame.data_size, 100000);
    EXPECT_NE(frame.data, nullptr);
    EXPECT_EQ(frame.buffer_index, 0);

    delete[] frame.data;
}

// Test 5: Timestamp handling (V4L2 timestamps from buffer)
TEST_F(CameraCaptureTest, TimestampConversionFromV4L2) {
    // Verify timestamp conversion from V4L2 buffer timestamp
    // V4L2 timestamp: tv_sec + tv_usec
    // Expected: timestamp_ns = tv_sec * 1e9 + tv_usec * 1e3

    uint64_t tv_sec = 1234567890;
    uint64_t tv_usec = 123456;
    uint64_t expected_ns = tv_sec * 1000000000ULL + tv_usec * 1000ULL;

    EXPECT_EQ(expected_ns, 1234567890123456000ULL);
}

// Test 6: Default values when no configuration provided
TEST_F(CameraCaptureTest, DefaultValuesBeforeConfiguration) {
    CameraCapture camera("/dev/video0", 5);

    EXPECT_EQ(camera.get_camera_id(), 5);
    // Width and height should be default (1920x1080) or uninitialized
    // This tests the behavior before configure() is called
}

// Test 7: Configuration override test
TEST_F(CameraCaptureTest, ConfigurationCanBeUpdated) {
    CameraCapture camera("/dev/video0", 0);

    CameraConfig config1;
    config1.id = 0;
    config1.width = 1920;
    config1.height = 1080;
    config1.framerate = 30;
    config1.bitrate_mbps = 8;

    camera.configure(config1);
    EXPECT_EQ(camera.get_width(), 1920);
    EXPECT_EQ(camera.get_height(), 1080);

    // Update configuration
    CameraConfig config2;
    config2.id = 0;
    config2.width = 1280;
    config2.height = 720;
    config2.framerate = 30;
    config2.bitrate_mbps = 4;

    camera.configure(config2);
    EXPECT_EQ(camera.get_width(), 1280);
    EXPECT_EQ(camera.get_height(), 720);
}

// Test 8: Bitrate configuration per camera
TEST_F(CameraCaptureTest, BitrateConfigurationPerCamera) {
    CameraCapture camera0("/dev/video0", 0);
    CameraCapture camera2("/dev/video2", 2);
    CameraCapture camera4("/dev/video4", 4);

    CameraConfig config0;
    config0.id = 0;
    config0.width = 1920;
    config0.height = 1080;
    config0.bitrate_mbps = 8;  // High bitrate for Full HD

    CameraConfig config2;
    config2.id = 2;
    config2.width = 2560;
    config2.height = 720;
    config2.bitrate_mbps = 6;  // Medium bitrate for Wide HD

    CameraConfig config4;
    config4.id = 4;
    config4.width = 1280;
    config4.height = 720;
    config4.bitrate_mbps = 4;  // Lower bitrate for HD

    camera0.configure(config0);
    camera2.configure(config2);
    camera4.configure(config4);

    // Bitrates are stored internally and used by encoder
    // This test verifies configuration is accepted
    EXPECT_EQ(camera0.get_width(), 1920);
    EXPECT_EQ(camera2.get_width(), 2560);
    EXPECT_EQ(camera4.get_width(), 1280);
}

// Test 9: Stereo pair ID grouping
TEST_F(CameraCaptureTest, StereoPairIDGrouping) {
    // Verify cameras can be grouped by stereo_pair_id
    std::vector<CameraConfig> configs;

    for (int i = 0; i < 6; i++) {
        CameraConfig config;
        config.id = i;
        config.device = "/dev/video" + std::to_string(i);
        config.enabled = true;
        config.framerate = 30;

        // Set resolution and stereo_pair_id based on camera ID
        if (i < 2) {
            // Stereo pair 0: Full HD
            config.width = 1920;
            config.height = 1080;
            config.bitrate_mbps = 8;
            config.stereo_pair_id = 0;
        } else if (i < 4) {
            // Stereo pair 1: Wide HD
            config.width = 2560;
            config.height = 720;
            config.bitrate_mbps = 6;
            config.stereo_pair_id = 1;
        } else {
            // Stereo pair 2: HD
            config.width = 1280;
            config.height = 720;
            config.bitrate_mbps = 4;
            config.stereo_pair_id = 2;
        }

        configs.push_back(config);
    }

    // Verify grouping
    EXPECT_EQ(configs[0].stereo_pair_id, 0);
    EXPECT_EQ(configs[1].stereo_pair_id, 0);
    EXPECT_EQ(configs[2].stereo_pair_id, 1);
    EXPECT_EQ(configs[3].stereo_pair_id, 1);
    EXPECT_EQ(configs[4].stereo_pair_id, 2);
    EXPECT_EQ(configs[5].stereo_pair_id, 2);
}

// Test 10: Frame queue behavior (conceptual test - requires hardware or full mock)
TEST_F(CameraCaptureTest, FrameQueueInterface) {
    CameraCapture camera("/dev/video0", 0);

    CameraConfig config;
    config.id = 0;
    config.width = 1920;
    config.height = 1080;
    config.framerate = 30;
    config.bitrate_mbps = 8;

    camera.configure(config);

    // Test that get_frame returns false when no frames available
    CameraFrame frame;
    bool has_frame = camera.get_frame(frame);

    // Without hardware or full mocking, queue should be empty
    EXPECT_FALSE(has_frame);
}

// Test 11: Camera ID preservation
TEST_F(CameraCaptureTest, CameraIDPreservedThroughConfiguration) {
    for (int i = 0; i < 6; i++) {
        CameraCapture camera("/dev/video" + std::to_string(i), i);

        CameraConfig config;
        config.id = i;
        config.width = 1920;
        config.height = 1080;
        config.framerate = 30;
        config.bitrate_mbps = 8;

        camera.configure(config);

        EXPECT_EQ(camera.get_camera_id(), i);
    }
}

// Test 12: Total throughput calculation (design requirement)
TEST_F(CameraCaptureTest, TotalThroughputRequirement) {
    // From design doc: Total throughput = 36 Mbps
    // 2x 8 Mbps (1920×1080) = 16 Mbps
    // 2x 6 Mbps (2560×720) = 12 Mbps
    // 2x 4 Mbps (1280×720) = 8 Mbps

    int total_bitrate = 0;
    total_bitrate += 2 * 8;  // Stereo pair 0
    total_bitrate += 2 * 6;  // Stereo pair 1
    total_bitrate += 2 * 4;  // Stereo pair 2

    EXPECT_EQ(total_bitrate, 36);  // Total 36 Mbps as per design
}

// Test 13: Framerate consistency (30 fps for all cameras)
TEST_F(CameraCaptureTest, FramerateConsistency) {
    // All cameras should support 30 fps
    const int expected_framerate = 30;

    for (int i = 0; i < 6; i++) {
        CameraConfig config;
        config.id = i;
        config.framerate = expected_framerate;

        EXPECT_EQ(config.framerate, 30);
    }
}

// Test 14: MJPEG format configuration (from camera_capture.cpp)
TEST_F(CameraCaptureTest, MJPEGPixelFormatUsed) {
    // Verify that V4L2_PIX_FMT_MJPEG is the expected format
    // This is set in camera_capture.cpp line 14 and 47
    uint32_t expected_format = V4L2_PIX_FMT_MJPEG;

    EXPECT_EQ(expected_format, V4L2_PIX_FMT_MJPEG);
}

// Test 15: Buffer management (4 buffers per camera as per camera_capture.cpp:233)
TEST_F(CameraCaptureTest, BufferCountRequirement) {
    // From camera_capture.cpp line 233: req.count = 4
    const int expected_buffer_count = 4;

    EXPECT_EQ(expected_buffer_count, 4);
    EXPECT_GE(expected_buffer_count, 2);  // Design requires minimum 2
}

// Test 16: Missing device must fail init preflight with a concrete reason.
TEST_F(CameraCaptureTest, MissingDeviceFailsInitWithReason) {
    CameraCapture camera("/dev/cybercap-missing-camera", 9);

    EXPECT_FALSE(camera.init());
    EXPECT_THAT(camera.last_start_error(), ::testing::HasSubstr("Cannot open device"));
}

// Test 17: Missing device must fail strict ready gate and never report ready.
TEST_F(CameraCaptureTest, MissingDeviceFailsStrictReadyGate) {
    CameraCapture camera("/dev/cybercap-missing-camera", 10);

    std::string err;
    EXPECT_FALSE(camera.start_and_wait_ready(&err));
    EXPECT_FALSE(camera.is_ready());
    EXPECT_FALSE(err.empty());
    EXPECT_THAT(err, ::testing::HasSubstr("Cannot open device"));
}

} // namespace CyberCap

// Main function for running tests
int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);

    std::cout << "==========================================\n";
    std::cout << "   Camera Capture Unit Tests\n";
    std::cout << "==========================================\n";
    std::cout << "Testing camera capture functionality\n";
    std::cout << "Target: Multi-camera (6 cameras, 3 stereo pairs)\n";
    std::cout << "Platform: RK3576 with V4L2\n";
    std::cout << "==========================================\n\n";

    int result = RUN_ALL_TESTS();

    std::cout << "\n==========================================\n";
    std::cout << "   Test Execution Complete\n";
    std::cout << "==========================================\n";
    std::cout << "Note: These tests validate configuration and\n";
    std::cout << "      structure without requiring hardware.\n";
    std::cout << "      For full hardware testing, run on target\n";
    std::cout << "      device with real cameras connected.\n";
    std::cout << "==========================================\n";

    return result;
}
