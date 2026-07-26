#include "recording_uuid_session.h"

#include "mcap_file_metadata.h"

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cstdio>
#include <fstream>
#include <random>
#include <sstream>

namespace CyberCap {

namespace {

std::string trim_copy(const std::string& input) {
    size_t start = 0;
    while (start < input.size() && std::isspace(static_cast<unsigned char>(input[start]))) {
        ++start;
    }
    size_t end = input.size();
    while (end > start && std::isspace(static_cast<unsigned char>(input[end - 1]))) {
        --end;
    }
    return input.substr(start, end - start);
}

std::string to_lower_copy(const std::string& input) {
    std::string out = input;
    std::transform(out.begin(), out.end(), out.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return out;
}

bool parse_uint64_strict(const std::string& s, uint64_t* out) {
    if (!out) {
        return false;
    }
    if (s.empty()) {
        return false;
    }
    for (char c : s) {
        if (c < '0' || c > '9') {
            return false;
        }
    }
    try {
        *out = static_cast<uint64_t>(std::stoull(s));
        return true;
    } catch (...) {
        return false;
    }
}

}  // namespace

bool read_cpu_serial(std::string* out, std::string* warn) {
    if (!out) {
        return false;
    }
    std::ifstream f("/proc/cpuinfo");
    if (!f.is_open()) {
        if (warn) {
            *warn = "open /proc/cpuinfo failed";
        }
        return false;
    }

    std::string line;
    while (std::getline(f, line)) {
        const auto pos = line.find(':');
        if (pos == std::string::npos) {
            continue;
        }
        const std::string key = trim_copy(line.substr(0, pos));
        const std::string value = trim_copy(line.substr(pos + 1));
        if (key.empty() || value.empty()) {
            continue;
        }
        if (to_lower_copy(key) == "serial") {
            *out = value;
            return true;
        }
    }

    if (warn) {
        *warn = "Serial not found in /proc/cpuinfo";
    }
    return false;
}

bool parse_epoch_ms_from_session_id(const std::string& session_id, uint64_t* out_ms) {
    if (!out_ms) {
        return false;
    }

    std::string candidate = trim_copy(session_id);
    if (candidate.empty()) {
        return false;
    }

    // Prefer suffix after the last underscore to support "<prefix>_<epoch_ms>".
    const auto pos = candidate.rfind('_');
    if (pos != std::string::npos && pos + 1 < candidate.size()) {
        const std::string suffix = candidate.substr(pos + 1);
        return parse_uint64_strict(suffix, out_ms);
    }

    // Fallback: digits-only session_id.
    return parse_uint64_strict(candidate, out_ms);
}

uint64_t utc_epoch_ms_now() {
    const auto now = std::chrono::system_clock::now();
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch());
    return static_cast<uint64_t>(ms.count());
}

std::string build_recording_uuid() {
    std::random_device rd;
    std::mt19937 rng(rd());
    std::uniform_int_distribution<uint32_t> dist(0, 0xFFFFFFFFu);

    uint32_t a = dist(rng);
    uint32_t b = dist(rng);
    uint32_t c = dist(rng);
    uint32_t d = dist(rng);

    // UUID v4: set version (4) and variant (10xx)
    b = (b & 0xFFFF0FFFu) | 0x00004000u;
    c = (c & 0x3FFFFFFFu) | 0x80000000u;

    char buf[37];
    std::snprintf(buf, sizeof(buf),
        "%08x-%04x-%04x-%04x-%04x%08x",
        a,
        (b >> 16) & 0xFFFF, b & 0xFFFF,
        (c >> 16) & 0xFFFF, c & 0xFFFF,
        d);
    return std::string(buf);
}

std::string build_recording_session(uint64_t session_index) {
    return std::to_string(session_index);
}

void apply_recording_uuid(McapFileMetadata* meta, const std::string& value) {
    if (!meta) {
        return;
    }
    // Fixed key name per spec.
    meta->kv["recording_uuid"] = value;
}

void apply_recording_session(McapFileMetadata* meta, const std::string& value) {
    if (!meta) {
        return;
    }
    // Fixed key name per spec.
    meta->kv["recording_session"] = value;
}

}  // namespace CyberCap
