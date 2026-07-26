#pragma once

#include <cstdint>
#include <string>

namespace CyberCap {

struct McapFileMetadata;

// Read CPU serial from /proc/cpuinfo (expects a "Serial" field).
// Returns false if the field is missing/unreadable.
bool read_cpu_serial(std::string* out, std::string* warn);

// Parse an epoch millisecond timestamp from a session id.
// Supported formats:
//   - "<prefix>_<epoch_ms>"  (e.g., "D7A3_1700000000123")
//   - "<epoch_ms>"           (digits only)
bool parse_epoch_ms_from_session_id(const std::string& session_id, uint64_t* out_ms);

// Current UTC epoch milliseconds.
uint64_t utc_epoch_ms_now();

// Build a per-segment UUID v4 (random).
std::string build_recording_uuid();

// Build per-segment session index as a numeric string.
std::string build_recording_session(uint64_t session_index);

// Apply the recording_uuid field into MCAP file metadata.
// Key name is fixed as "recording_uuid".
void apply_recording_uuid(McapFileMetadata* meta, const std::string& value);

// Apply the recording_session field into MCAP file metadata.
// Key name is fixed as "recording_session".
void apply_recording_session(McapFileMetadata* meta, const std::string& value);

}  // namespace CyberCap
