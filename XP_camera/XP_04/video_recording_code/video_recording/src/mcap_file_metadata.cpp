#include "mcap_file_metadata.h"

#include "logging.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <chrono>
#include <ctime>
#include <cmath>
#include <cctype>
#include <filesystem>
#include <optional>
#include <fstream>
#include <iomanip>
#include <random>
#include <sstream>
#include <string>
#include <vector>
#include <unistd.h>

namespace CyberCap {

namespace {

constexpr size_t kMaxFieldLen = 256;
constexpr int kMinHeightCm = 100;
constexpr int kMaxHeightCm = 250;

void append_warn(std::string* warn, const std::string& msg) {
    if (!warn) {
        return;
    }
    if (!warn->empty()) {
        warn->append("; ");
    }
    warn->append(msg);
}

std::string trim(const std::string& s) {
    size_t start = 0;
    while (start < s.size() && std::isspace(static_cast<unsigned char>(s[start]))) {
        start++;
    }
    size_t end = s.size();
    while (end > start && std::isspace(static_cast<unsigned char>(s[end - 1]))) {
        end--;
    }
    return s.substr(start, end - start);
}

std::string to_lower(const std::string& s) {
    std::string out = s;
    std::transform(out.begin(), out.end(), out.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return out;
}

std::string now_beijing_iso8601() {
    const auto now = std::chrono::system_clock::now();
    std::time_t t = std::chrono::system_clock::to_time_t(now);
    // Fixed UTC+8, independent from system TZ.
    t += 8 * 3600;
    std::tm tm_bj{};
    gmtime_r(&t, &tm_bj);

    char buf[32] = {0};
    std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%S+08:00", &tm_bj);
    return std::string(buf);
}

bool read_cpu_serial(std::string* out) {
    if (!out) {
        return false;
    }
    std::ifstream f("/proc/cpuinfo");
    if (!f.is_open()) {
        return false;
    }
    std::string line;
    while (std::getline(f, line)) {
        auto pos = line.find(':');
        if (pos == std::string::npos) {
            continue;
        }
        std::string key = trim(line.substr(0, pos));
        std::string value = trim(line.substr(pos + 1));
        if (key.empty() || value.empty()) {
            continue;
        }
        std::string key_lower = to_lower(key);
        if (key_lower == "serial") {
            *out = value;
            return true;
        }
    }
    return false;
}

std::string truncate_value(const std::string& value, const std::string& field, std::string* warn) {
    if (value.size() <= kMaxFieldLen) {
        return value;
    }
    append_warn(warn, field + " truncated to " + std::to_string(kMaxFieldLen));
    return value.substr(0, kMaxFieldLen);
}

struct UserProfileFields {
    std::optional<std::string> demand_id;
    std::optional<std::string> location;
    std::optional<std::string> scene;
    std::optional<std::string> task;
    std::optional<std::string> operator_name;
    std::optional<std::string> operator_phone;
    std::optional<int> height_cm;
    std::optional<std::string> collector_id;
    std::optional<std::string> vendor_id;
};

void append_unique(std::vector<std::string>* out, const std::string& value) {
    if (!out) {
        return;
    }
    if (std::find(out->begin(), out->end(), value) == out->end()) {
        out->push_back(value);
    }
}

std::string join_fields(const std::vector<std::string>& fields) {
    if (fields.empty()) {
        return "";
    }
    std::ostringstream oss;
    for (size_t i = 0; i < fields.size(); ++i) {
        if (i) {
            oss << ",";
        }
        oss << fields[i];
    }
    return oss.str();
}

void collect_missing_fields(const UserProfileFields& fields, std::vector<std::string>* out) {
    if (!out) {
        return;
    }
    if (!fields.demand_id.has_value()) {
        out->push_back("demand_id");
    }
    if (!fields.location.has_value()) {
        out->push_back("location");
    }
    if (!fields.scene.has_value()) {
        out->push_back("scene");
    }
    if (!fields.task.has_value()) {
        out->push_back("task");
    }
    if (!fields.operator_name.has_value()) {
        out->push_back("operator_name");
    }
    if (!fields.operator_phone.has_value()) {
        out->push_back("operator_phone");
    }
    if (!fields.height_cm.has_value()) {
        out->push_back("height");
    }
}

std::string key_for(const std::map<std::string, std::string>& map,
                    const std::string& canonical,
                    const std::string& default_key) {
    auto it = map.find(canonical);
    if (it == map.end() || it->second.empty()) {
        return default_key;
    }
    return it->second;
}

bool extract_string_field(const nlohmann::json& j, const std::string& key, std::string* out) {
    if (!out || !j.contains(key)) {
        return false;
    }
    const auto& v = j.at(key);
    if (v.is_string()) {
        *out = v.get<std::string>();
        return true;
    }
    if (v.is_number_integer()) {
        *out = std::to_string(v.get<int64_t>());
        return true;
    }
    if (v.is_number_float()) {
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(3) << v.get<double>();
        *out = oss.str();
        return true;
    }
    if (v.is_boolean()) {
        *out = v.get<bool>() ? "true" : "false";
        return true;
    }
    *out = v.dump();
    return true;
}

bool extract_height_cm(const nlohmann::json& j, const std::string& key, int* out) {
    if (!out || !j.contains(key)) {
        return false;
    }
    const auto& v = j.at(key);
    double value = 0.0;
    if (v.is_number()) {
        value = v.get<double>();
    } else if (v.is_string()) {
        try {
            value = std::stod(v.get<std::string>());
        } catch (...) {
            return false;
        }
    } else {
        return false;
    }
    if (!std::isfinite(value)) {
        return false;
    }
    int rounded = static_cast<int>(value);
    if (rounded < kMinHeightCm || rounded > kMaxHeightCm) {
        return false;
    }
    *out = rounded;
    return true;
}

bool load_user_profile_json(const std::string& path,
                            const std::map<std::string, std::string>& key_map,
                            UserProfileFields* out,
                            std::string* warn) {
    if (!out) {
        return false;
    }

    std::ifstream f(path);
    if (!f.is_open()) {
        append_warn(warn, "user_profile_path not found: " + path);
        return false;
    }

    std::stringstream buffer;
    buffer << f.rdbuf();
    std::string content = buffer.str();
    if (content.empty()) {
        append_warn(warn, "user_profile_path empty: " + path);
        return false;
    }

    nlohmann::json j;
    try {
        j = nlohmann::json::parse(content);
    } catch (const std::exception& e) {
        append_warn(warn, std::string("user_profile_path parse error: ") + e.what());
        return false;
    }
    if (!j.is_object()) {
        append_warn(warn, "user_profile_path JSON is not object");
        return false;
    }

    const std::string k_demand_id = key_for(key_map, "demand_id", "demand_id");
    const std::string k_location = key_for(key_map, "location", "location");
    const std::string k_scene = key_for(key_map, "scene", "scene");
    const std::string k_task = key_for(key_map, "task", "task");
    const std::string k_operator_name = key_for(key_map, "operator_name", "operator_name");
    const std::string k_operator_phone = key_for(key_map, "operator_phone", "operator_phone");
    const std::string k_height = key_for(key_map, "height_cm", "height");
    const std::string k_collector_id = key_for(key_map, "collector_id", "collector_id");
    const std::string k_vendor_id = key_for(key_map, "vendor_id", "vendor_id");

    std::string tmp;
    if (extract_string_field(j, k_demand_id, &tmp)) {
        tmp = trim(tmp);
        if (!tmp.empty()) out->demand_id = tmp;
    }
    if (extract_string_field(j, k_location, &tmp)) {
        tmp = trim(tmp);
        if (!tmp.empty()) out->location = tmp;
    }
    if (extract_string_field(j, k_scene, &tmp)) {
        tmp = trim(tmp);
        if (!tmp.empty()) out->scene = tmp;
    }
    if (extract_string_field(j, k_task, &tmp)) {
        tmp = trim(tmp);
        if (!tmp.empty()) out->task = tmp;
    }
    if (extract_string_field(j, k_operator_name, &tmp)) {
        tmp = trim(tmp);
        if (!tmp.empty()) out->operator_name = tmp;
    }
    if (extract_string_field(j, k_operator_phone, &tmp)) {
        tmp = trim(tmp);
        if (!tmp.empty()) out->operator_phone = tmp;
    }
    if (extract_string_field(j, k_collector_id, &tmp)) {
        tmp = trim(tmp);
        if (!tmp.empty()) out->collector_id = tmp;
    }
    if (extract_string_field(j, k_vendor_id, &tmp)) {
        tmp = trim(tmp);
        if (!tmp.empty()) out->vendor_id = tmp;
    }

    int height = 0;
    if (extract_height_cm(j, k_height, &height)) {
        out->height_cm = height;
    }

    return true;
}

struct RandomContext {
    std::mt19937 rng;
};

RandomContext make_random(const McapFileMetadataConfig& cfg) {
    uint32_t seed = 0;
    if (cfg.random_seed != 0) {
        seed = static_cast<uint32_t>(cfg.random_seed);
    } else {
        std::random_device rd;
        const auto now = std::chrono::steady_clock::now().time_since_epoch().count();
        seed = static_cast<uint32_t>(rd()) ^ static_cast<uint32_t>(now) ^ static_cast<uint32_t>(::getpid());
    }
    RandomContext ctx{std::mt19937(seed)};
    return ctx;
}

std::string random_hex(RandomContext& ctx, size_t len) {
    static const char* kHex = "0123456789abcdef";
    std::uniform_int_distribution<int> dist(0, 15);
    std::string out;
    out.reserve(len);
    for (size_t i = 0; i < len; ++i) {
        out.push_back(kHex[dist(ctx.rng)]);
    }
    return out;
}

std::string random_phone(RandomContext& ctx) {
    static const char* prefixes[] = {"13", "14", "15", "16", "17", "18", "19"};
    std::uniform_int_distribution<int> p(0, 6);
    std::uniform_int_distribution<int> d(0, 9);
    std::string out = prefixes[p(ctx.rng)];
    for (int i = 0; i < 9; ++i) {
        out.push_back(static_cast<char>('0' + d(ctx.rng)));
    }
    return out;
}

std::string random_scene(RandomContext& ctx) {
    static const char* scenes[] = {"indoor", "outdoor", "factory", "street", "office"};
    std::uniform_int_distribution<int> s(0, 4);
    return scenes[s(ctx.rng)];
}

std::string random_task(RandomContext& ctx) {
    static const char* tasks[] = {"inspection", "patrol", "survey", "maintenance"};
    std::uniform_int_distribution<int> s(0, 3);
    return tasks[s(ctx.rng)];
}

std::string random_operator_name(RandomContext& ctx) {
    std::uniform_int_distribution<int> d(0, 999);
    std::ostringstream oss;
    oss << "operator_" << std::setw(3) << std::setfill('0') << d(ctx.rng);
    return oss.str();
}

std::string random_location(RandomContext& ctx) {
    std::uniform_real_distribution<double> lat(20.0, 45.0);
    std::uniform_real_distribution<double> lon(100.0, 125.0);
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(4)
        << "lat:" << lat(ctx.rng) << ",lon:" << lon(ctx.rng);
    return oss.str();
}

int random_height_cm(RandomContext& ctx) {
    std::uniform_int_distribution<int> h(150, 190);
    return h(ctx.rng);
}

void fill_missing_random(UserProfileFields* fields, RandomContext& ctx, std::string* warn) {
    if (!fields) {
        return;
    }
    if (!fields->demand_id.has_value()) {
        fields->demand_id = "demand_" + random_hex(ctx, 8);
        append_warn(warn, "demand_id missing -> random");
    }
    if (!fields->location.has_value()) {
        fields->location = random_location(ctx);
        append_warn(warn, "location missing -> random");
    }
    if (!fields->scene.has_value()) {
        fields->scene = random_scene(ctx);
        append_warn(warn, "scene missing -> random");
    }
    if (!fields->task.has_value()) {
        fields->task = random_task(ctx);
        append_warn(warn, "task missing -> random");
    }
    if (!fields->operator_name.has_value()) {
        fields->operator_name = random_operator_name(ctx);
        append_warn(warn, "operator_name missing -> random");
    }
    if (!fields->operator_phone.has_value()) {
        fields->operator_phone = random_phone(ctx);
        append_warn(warn, "operator_phone missing -> random");
    }
    if (!fields->height_cm.has_value()) {
        fields->height_cm = random_height_cm(ctx);
        append_warn(warn, "height missing -> random");
    }
}

void fill_missing_null_or_zero(UserProfileFields* fields, std::string* warn) {
    if (!fields) {
        return;
    }
    if (!fields->demand_id.has_value()) {
        fields->demand_id = "null";
        append_warn(warn, "demand_id missing -> null");
    }
    if (!fields->location.has_value()) {
        fields->location = "null";
        append_warn(warn, "location missing -> null");
    }
    if (!fields->scene.has_value()) {
        fields->scene = "null";
        append_warn(warn, "scene missing -> null");
    }
    if (!fields->task.has_value()) {
        fields->task = "null";
        append_warn(warn, "task missing -> null");
    }
    if (!fields->operator_name.has_value()) {
        fields->operator_name = "null";
        append_warn(warn, "operator_name missing -> null");
    }
    if (!fields->operator_phone.has_value()) {
        fields->operator_phone = "null";
        append_warn(warn, "operator_phone missing -> null");
    }
    if (!fields->height_cm.has_value()) {
        // Keep numeric field as 0 for downstream systems expecting a number-like string.
        fields->height_cm = 0;
        append_warn(warn, "height missing -> 0");
    }
}

}  // namespace

bool build_mcap_file_metadata(const DeviceConfig& config,
                              McapFileMetadata* out,
                              std::string* warn) {
    if (!out) {
        return false;
    }

    const McapFileMetadataConfig& cfg = config.recording.mcap_file_metadata;

    const std::string policy = to_lower(cfg.missing_policy);
    const bool policy_random = (policy == "random");
    const bool policy_fail = (policy == "fail");
    const bool policy_null_or_zero = (policy == "null_or_zero");
    const bool policy_use_history = (policy == "use_history");
    std::optional<RandomContext> rand_ctx;

    out->kv.clear();
    out->name = cfg.metadata_name.empty() ? "cybercap.custom" : cfg.metadata_name;
    std::vector<std::string> random_fields;

    const std::string date = now_beijing_iso8601();
    out->kv["date"] = date;

    std::string serial_id;
    if (!config.serial_id.empty()) {
        serial_id = config.serial_id;
    } else if (!read_cpu_serial(&serial_id)) {
        if (policy == "fail") {
            append_warn(warn, "serial_id missing (/proc/cpuinfo Serial)");
            return false;
        }
        if (policy_null_or_zero) {
            serial_id = "null";
            append_warn(warn, "serial_id missing -> null");
        } else {
            if (!rand_ctx.has_value()) {
                rand_ctx.emplace(make_random(cfg));
            }
            serial_id = "serial_" + random_hex(*rand_ctx, 16);
            append_warn(warn, "serial_id missing -> random");
            append_unique(&random_fields, "serial_id");
        }
    }
    out->kv["serial_id"] = serial_id;

    if (!config.id.empty()) {
        out->kv["device_id"] = config.id;
    }
    if (!config.readable_name.empty()) {
        out->kv["readable_name"] = config.readable_name;
    }

    UserProfileFields fields;
    std::string profile_warn;
    bool profile_ok = load_user_profile_json(cfg.user_profile_path, cfg.json_key_map, &fields, &profile_warn);
    if (!profile_ok) {
        append_warn(warn, profile_warn.empty() ? "user_profile invalid" : profile_warn);
        if (cfg.require_user_profile_before_start) {
            append_warn(warn, "require_user_profile_before_start: user_profile invalid");
            return false;
        }
    }

    std::vector<std::string> missing_fields;
    collect_missing_fields(fields, &missing_fields);
    if (!missing_fields.empty()) {
        if (cfg.require_user_profile_before_start) {
            append_warn(warn, "require_user_profile_before_start: user_profile missing required fields");
            return false;
        }
        if (policy_fail) {
            append_warn(warn, "user_profile missing required fields");
            return false;
        }
        if (policy_null_or_zero || policy_use_history) {
            fill_missing_null_or_zero(&fields, warn);
        } else {
            for (const auto& field : missing_fields) {
                append_unique(&random_fields, field);
            }
            if (!rand_ctx.has_value()) {
                rand_ctx.emplace(make_random(cfg));
            }
            fill_missing_random(&fields, *rand_ctx, warn);
        }
    }

    out->kv["demand_id"] = truncate_value(fields.demand_id.value_or(""), "demand_id", warn);
    out->kv["location"] = truncate_value(fields.location.value_or(""), "location", warn);
    out->kv["scene"] = truncate_value(fields.scene.value_or(""), "scene", warn);
    out->kv["task"] = truncate_value(fields.task.value_or(""), "task", warn);
    out->kv["operator_name"] = truncate_value(fields.operator_name.value_or(""), "operator_name", warn);
    out->kv["operator_phone"] = truncate_value(fields.operator_phone.value_or(""), "operator_phone", warn);
    if (fields.height_cm.has_value()) {
        out->kv["height"] = std::to_string(fields.height_cm.value());
    } else {
        out->kv["height"] = "";
    }
    out->kv["collector_id"] = truncate_value(fields.collector_id.value_or(""), "collector_id", warn);
    out->kv["vendor_id"] = truncate_value(fields.vendor_id.value_or(""), "vendor_id", warn);
    if (!cfg.missing_policy.empty()) {
        out->kv["missing_policy"] = cfg.missing_policy;
    }
    out->kv["random_filled"] = random_fields.empty() ? "false" : "true";
    out->kv["random_fields"] = join_fields(random_fields);

    return true;
}

}  // namespace CyberCap
