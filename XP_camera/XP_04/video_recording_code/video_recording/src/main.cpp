#include "video_recorder.h"
#include "logging.h"
#include <iostream>
#include <csignal>
#include <cstdlib>
#include <unistd.h>

using namespace CyberCap;

volatile sig_atomic_t g_shutdown_requested = 0;

void signal_handler(int signal) {
    (void)signal;
    g_shutdown_requested = 1;
}

int main(int argc, char* argv[]) {
    try {
        std::cout << "=== Video Recording Process Starting ===" << std::endl;

        Logger::init("video_recording");
        std::cout << "Logger initialized" << std::endl;

        const char* record_log_file = std::getenv("CYBERCAP_RECORD_LOG_FILE");
        if (record_log_file && record_log_file[0]) {
            LOG_INFO("Record log base path set (per-segment logs will be used): " +
                     std::string(record_log_file));
        }

        // Parse command line arguments
        std::string config_path = "/etc/cyber-cap/device_config.yaml";
        bool debug_mode = false;

        for (int i = 1; i < argc; i++) {
            std::string arg = argv[i];
            if (arg == "-d" || arg == "--debug") {
                debug_mode = true;
            } else if (arg == "-h" || arg == "--help") {
                std::cout << "Usage: " << argv[0] << " [options] [config_path]\n"
                          << "Options:\n"
                          << "  -d, --debug    Enable debug logging\n"
                          << "  -h, --help     Show this help\n";
                return 0;
            } else {
                config_path = arg;
            }
        }

        if (debug_mode) {
            Logger::set_level(Logger::Level::DEBUG);
            LOG_DEBUG("Debug logging enabled");
        }

        std::cout << "Config path: " << config_path << std::endl;
        LOG_INFO("Using config file: " + config_path);

        auto recorder = std::make_unique<VideoRecorder>();

        std::signal(SIGINT, signal_handler);
        std::signal(SIGTERM, signal_handler);

        if (!recorder->init(config_path)) {
            LOG_CRITICAL("Failed to initialize video recorder");
            std::cerr << "ERROR: Failed to initialize video recorder" << std::endl;
            return 1;
        }

        LOG_INFO("Video recorder started");
        recorder->run();

        recorder->stop();
        LOG_INFO("Video recorder stopped");
        Logger::shutdown();

        return 0;
    } catch (const std::exception& e) {
        std::cerr << "FATAL ERROR: " << e.what() << std::endl;
        return 1;
    } catch (...) {
        std::cerr << "FATAL ERROR: Unknown exception" << std::endl;
        return 1;
    }
}
