#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>

#include "mcap_file_metadata.h"

namespace CyberCap {
namespace {

std::string make_temp_path(const std::string& suffix) {
    const std::filesystem::path base = std::filesystem::temp_directory_path();
    const auto stamp = std::to_string(
        std::chrono::steady_clock::now().time_since_epoch().count());
    return (base / ("cybercap_meta_" + stamp + suffix)).string();
}

bool write_text_file(const std::string& path, const std::string& content) {
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    if (!out.is_open()) {
        return false;
    }
    out << content;
    out.flush();
    return out.good();
}

DeviceConfig make_base_config(const std::string& policy, const std::string& profile_path) {
    DeviceConfig cfg;
    cfg.id = "D7A3";
    cfg.readable_name = "CyberCap";
    cfg.recording.mcap_file_metadata.enabled = true;
    cfg.recording.mcap_file_metadata.metadata_name = "cybercap.custom";
    cfg.recording.mcap_file_metadata.user_profile_path = profile_path;
    cfg.recording.mcap_file_metadata.require_user_profile_before_start = false;
    cfg.recording.mcap_file_metadata.missing_policy = policy;
    return cfg;
}

TEST(McapFileMetadataPolicy, NullOrZeroWhenProfileMissing) {
    const std::string profile_path = make_temp_path("_missing.json");
    auto cfg = make_base_config("null_or_zero", profile_path);

    McapFileMetadata meta;
    std::string warn;
    ASSERT_TRUE(build_mcap_file_metadata(cfg, &meta, &warn));

    EXPECT_EQ(meta.kv.at("demand_id"), "null");
    EXPECT_EQ(meta.kv.at("location"), "null");
    EXPECT_EQ(meta.kv.at("scene"), "null");
    EXPECT_EQ(meta.kv.at("task"), "null");
    EXPECT_EQ(meta.kv.at("operator_name"), "null");
    EXPECT_EQ(meta.kv.at("operator_phone"), "null");
    EXPECT_EQ(meta.kv.at("height"), "0");
    EXPECT_EQ(meta.kv.at("missing_policy"), "null_or_zero");
    EXPECT_EQ(meta.kv.at("random_filled"), "false");
    EXPECT_TRUE(meta.kv.at("random_fields").empty());
}

TEST(McapFileMetadataPolicy, NullOrZeroKeepsProvidedFields) {
    const std::string profile_path = make_temp_path(".json");
    ASSERT_TRUE(write_text_file(profile_path, R"({"demand_id":"req_123","height":176})"));
    auto cfg = make_base_config("null_or_zero", profile_path);

    McapFileMetadata meta;
    std::string warn;
    ASSERT_TRUE(build_mcap_file_metadata(cfg, &meta, &warn));

    EXPECT_EQ(meta.kv.at("demand_id"), "req_123");
    EXPECT_EQ(meta.kv.at("height"), "176");
    EXPECT_EQ(meta.kv.at("location"), "null");
    EXPECT_EQ(meta.kv.at("scene"), "null");
    EXPECT_EQ(meta.kv.at("task"), "null");
    EXPECT_EQ(meta.kv.at("operator_name"), "null");
    EXPECT_EQ(meta.kv.at("operator_phone"), "null");
    EXPECT_EQ(meta.kv.at("random_filled"), "false");
    EXPECT_TRUE(meta.kv.at("random_fields").empty());

    std::error_code ec;
    std::filesystem::remove(profile_path, ec);
}

}  // namespace
}  // namespace CyberCap
