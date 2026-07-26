#pragma once

#include <string>
#include <sqlite3.h>
#include <cstdint>

namespace CyberCap {

struct RecordingSession {
    std::string session_id;
    uint64_t start_time_ns;
    uint64_t end_time_ns;
    std::string trigger_source;
    std::string status;
};

struct FrameMetadata {
    int frame_id;
    std::string session_id;
    int camera_id;
    uint64_t timestamp_ns;
    uint64_t exposure_start_ns;
    uint64_t exposure_end_ns;
    uint64_t file_offset;
};

class FailSafeMetadata {
public:
    FailSafeMetadata(const std::string& db_path);
    ~FailSafeMetadata();

    bool init();
    bool create_session(const RecordingSession& session);
    bool update_session(const std::string& session_id, const std::string& status);
    bool log_frame(const FrameMetadata& frame);
    bool recover_orphaned_files();
    bool flush();
    bool checkpoint();

private:
    std::string db_path_;
    sqlite3* db_;
    std::string backup_log_path_;

    bool setup_database();
    bool write_backup_log(const FrameMetadata& frame);
};

}
