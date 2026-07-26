#include <iostream>
#include <iomanip>
#include <thread>
#include <chrono>
#include <atomic>
#include <csignal>
#include <cstring>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/videodev2.h>
#include "camera_capture.h"
#include "logging.h"

// Signal handler for graceful exit
std::atomic<bool> g_running(true);

void signal_handler(int signal) {
    std::cout << "\nReceived signal " << signal << ", stopping..." << std::endl;
    g_running = false;
}

namespace CyberCap {

class CameraHardwareTest {
public:
    CameraHardwareTest() : total_frames_captured_(0) {}

    bool test_physical_camera() {
        std::cout << "\n========================================" << std::endl;
        std::cout << "  Hardware Camera Test" << std::endl;
        std::cout << "========================================" << std::endl;
        std::cout << "Device: /dev/video0" << std::endl;
        std::cout << "Resolution: 3840x1080 @ 30Hz" << std::endl;
        std::cout << "========================================\n" << std::endl;

        // Create camera capture instance
        CameraCapture camera("/dev/video0", 0);

        // Configure for 3840x1080 @ 30Hz
        CameraConfig config;
        config.id = 0;
        config.device = "/dev/video0";
        config.enabled = true;
        config.width = 3840;
        config.height = 1080;
        config.framerate = 30;
        config.bitrate_mbps = 10;  // Higher bitrate for ultra-wide resolution
        config.stereo_pair_id = 0;

        std::cout << "[1/5] Configuring camera..." << std::endl;
        camera.configure(config);
        std::cout << "      Configured: " << camera.get_width() << "x"
                  << camera.get_height() << std::endl;

        // Initialize camera
        std::cout << "\n[2/5] Initializing camera device..." << std::endl;
        if (!camera.init()) {
            std::cerr << "      FAILED: Could not initialize camera" << std::endl;
            std::cerr << "      Make sure /dev/video0 exists and is accessible" << std::endl;
            std::cerr << "      Try: ls -l /dev/video*" << std::endl;
            return false;
        }
        std::cout << "      SUCCESS: Camera initialized" << std::endl;

        // Start capture
        std::cout << "\n[3/5] Starting frame capture..." << std::endl;
        camera.start();
        std::cout << "      SUCCESS: Capture started" << std::endl;

        // Capture frames for 10 seconds
        std::cout << "\n[4/5] Capturing frames for 10 seconds..." << std::endl;
        std::cout << "      Press Ctrl+C to stop early\n" << std::endl;

        auto start_time = std::chrono::steady_clock::now();
        auto last_report_time = start_time;
        int frames_this_second = 0;
        uint64_t last_timestamp = 0;

        while (g_running) {
            auto current_time = std::chrono::steady_clock::now();
            auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(
                current_time - start_time).count();

            if (elapsed >= 10) {
                break;
            }

            CameraFrame frame;
            if (camera.get_frame(frame)) {
                total_frames_captured_++;
                frames_this_second++;

                // Calculate frame interval
                uint64_t frame_interval_us = 0;
                if (last_timestamp > 0) {
                    frame_interval_us = (frame.timestamp_ns - last_timestamp) / 1000;
                }
                last_timestamp = frame.timestamp_ns;

                // Report every second
                auto time_since_report = std::chrono::duration_cast<std::chrono::milliseconds>(
                    current_time - last_report_time).count();

                if (time_since_report >= 1000) {
                    double fps = frames_this_second / (time_since_report / 1000.0);
                    std::cout << "      [" << elapsed << "s] "
                              << "Frames: " << total_frames_captured_
                              << " | FPS: " << std::fixed << std::setprecision(1) << fps
                              << " | Size: " << frame.data_size << " bytes"
                              << " | Interval: " << frame_interval_us / 1000.0 << " ms"
                              << std::endl;

                    frames_this_second = 0;
                    last_report_time = current_time;
                }

                // Validate frame data
                if (frame.width != 3840 || frame.height != 1080) {
                    std::cerr << "      WARNING: Unexpected resolution: "
                              << frame.width << "x" << frame.height << std::endl;
                }

                // Return frame buffer to camera
                camera.return_frame(frame);

                // Clean up frame data
                if (frame.data) {
                    delete[] frame.data;
                }
            } else {
                // No frame available, sleep briefly
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        }

        // Stop capture
        std::cout << "\n[5/5] Stopping capture..." << std::endl;
        camera.stop();
        std::cout << "      SUCCESS: Capture stopped" << std::endl;

        // Print summary
        auto end_time = std::chrono::steady_clock::now();
        auto total_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
            end_time - start_time).count() / 1000.0;

        std::cout << "\n========================================" << std::endl;
        std::cout << "  Test Results" << std::endl;
        std::cout << "========================================" << std::endl;
        std::cout << "Total frames captured: " << total_frames_captured_ << std::endl;
        std::cout << "Duration: " << std::fixed << std::setprecision(2)
                  << total_duration << " seconds" << std::endl;
        std::cout << "Average FPS: " << std::fixed << std::setprecision(2)
                  << (total_frames_captured_ / total_duration) << std::endl;
        std::cout << "Expected FPS: 30" << std::endl;

        double fps_actual = total_frames_captured_ / total_duration;
        bool fps_ok = (fps_actual >= 25.0 && fps_actual <= 35.0);  // Allow 5 fps tolerance

        std::cout << "\nTest status: " << (fps_ok ? "PASSED ✓" : "FAILED ✗") << std::endl;
        std::cout << "========================================\n" << std::endl;

        return fps_ok && (total_frames_captured_ > 0);
    }

    bool test_camera_availability() {
        std::cout << "\n========================================" << std::endl;
        std::cout << "  Camera Device Check" << std::endl;
        std::cout << "========================================" << std::endl;

        // Check if /dev/video0 exists
        struct stat buffer;
        bool exists = (stat("/dev/video0", &buffer) == 0);

        std::cout << "/dev/video0 exists: " << (exists ? "YES ✓" : "NO ✗") << std::endl;

        if (exists) {
            std::cout << "Device permissions: ";
            (void)std::system("ls -l /dev/video0");
        } else {
            std::cout << "\nNo camera found at /dev/video0" << std::endl;
            std::cout << "Available video devices:" << std::endl;
            (void)std::system("ls -l /dev/video* 2>/dev/null || echo '  None found'");
        }

        std::cout << "========================================\n" << std::endl;
        return exists;
    }

    bool test_v4l2_capabilities() {
        std::cout << "\n========================================" << std::endl;
        std::cout << "  V4L2 Capabilities Check" << std::endl;
        std::cout << "========================================" << std::endl;

        int fd = open("/dev/video0", O_RDWR);
        if (fd < 0) {
            std::cerr << "Cannot open /dev/video0: " << strerror(errno) << std::endl;
            std::cout << "========================================\n" << std::endl;
            return false;
        }

        struct v4l2_capability cap;
        if (ioctl(fd, VIDIOC_QUERYCAP, &cap) < 0) {
            std::cerr << "VIDIOC_QUERYCAP failed: " << strerror(errno) << std::endl;
            close(fd);
            std::cout << "========================================\n" << std::endl;
            return false;
        }

        std::cout << "Driver: " << cap.driver << std::endl;
        std::cout << "Card: " << cap.card << std::endl;
        std::cout << "Bus: " << cap.bus_info << std::endl;
        std::cout << "Version: " << ((cap.version >> 16) & 0xFF) << "."
                  << ((cap.version >> 8) & 0xFF) << "."
                  << (cap.version & 0xFF) << std::endl;

        std::cout << "\nCapabilities:" << std::endl;
        std::cout << "  Video Capture: "
                  << ((cap.capabilities & V4L2_CAP_VIDEO_CAPTURE) ? "YES ✓" : "NO ✗")
                  << std::endl;
        std::cout << "  Streaming: "
                  << ((cap.capabilities & V4L2_CAP_STREAMING) ? "YES ✓" : "NO ✗")
                  << std::endl;

        // Query supported formats
        std::cout << "\nSupported pixel formats:" << std::endl;
        struct v4l2_fmtdesc fmt;
        fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        fmt.index = 0;

        while (ioctl(fd, VIDIOC_ENUM_FMT, &fmt) == 0) {
            std::cout << "  " << fmt.index << ": " << fmt.description
                      << " (0x" << std::hex << fmt.pixelformat << std::dec << ")"
                      << std::endl;
            fmt.index++;
        }

        // Query supported resolutions for MJPEG
        std::cout << "\nSupported resolutions for MJPEG:" << std::endl;
        struct v4l2_frmsizeenum frmsize;
        frmsize.pixel_format = V4L2_PIX_FMT_MJPEG;
        frmsize.index = 0;

        while (ioctl(fd, VIDIOC_ENUM_FRAMESIZES, &frmsize) == 0) {
            if (frmsize.type == V4L2_FRMSIZE_TYPE_DISCRETE) {
                std::cout << "  " << frmsize.discrete.width << "x"
                          << frmsize.discrete.height;

                // Check if this is our target resolution
                if (frmsize.discrete.width == 3840 && frmsize.discrete.height == 1080) {
                    std::cout << " ← TARGET RESOLUTION ✓";
                }
                std::cout << std::endl;
            }
            frmsize.index++;
        }

        close(fd);
        std::cout << "========================================\n" << std::endl;
        return true;
    }

private:
    int total_frames_captured_;
};

} // namespace CyberCap

int main(int argc, char** argv) {
    using namespace CyberCap;

    // Set up signal handler
    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    std::cout << "\n";
    std::cout << "==========================================\n";
    std::cout << "  Camera Hardware Integration Test\n";
    std::cout << "==========================================\n";
    std::cout << "This test requires a physical camera at\n";
    std::cout << "/dev/video0 with 3840x1080 support\n";
    std::cout << "==========================================\n";

    CameraHardwareTest test;

    // Step 1: Check camera availability
    if (!test.test_camera_availability()) {
        std::cerr << "\nERROR: Camera not found at /dev/video0" << std::endl;
        std::cerr << "Please connect a camera and try again." << std::endl;
        return 1;
    }

    // Step 2: Check V4L2 capabilities
    if (!test.test_v4l2_capabilities()) {
        std::cerr << "\nERROR: Could not query camera capabilities" << std::endl;
        return 1;
    }

    // Step 3: Run actual capture test
    bool success = test.test_physical_camera();

    if (success) {
        std::cout << "\n✓ All hardware tests PASSED" << std::endl;
        return 0;
    } else {
        std::cerr << "\n✗ Hardware tests FAILED" << std::endl;
        return 1;
    }
}
