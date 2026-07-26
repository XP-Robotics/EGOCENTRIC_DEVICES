#include <gtest/gtest.h>

#include "mcap_file_metadata.h"
#include "recording_uuid_session.h"

namespace CyberCap {
namespace {

TEST(RecordingUuidSession, BuildUuidIsValidV4) {
    const std::string uuid = build_recording_uuid();
    ASSERT_EQ(uuid.size(), 36u);
    EXPECT_EQ(uuid[8], '-');
    EXPECT_EQ(uuid[13], '-');
    EXPECT_EQ(uuid[14], '4');   // version nibble
    EXPECT_EQ(uuid[18], '-');
    EXPECT_EQ(uuid[23], '-');
    // variant: character at position 19 must be 8, 9, a, or b
    char variant = uuid[19];
    EXPECT_TRUE(variant == '8' || variant == '9' || variant == 'a' || variant == 'b');

    // Two calls must produce different UUIDs.
    EXPECT_NE(build_recording_uuid(), uuid);
}

TEST(RecordingUuidSession, BuildSessionIsNumeric) {
    EXPECT_EQ(build_recording_session(0), "0");
    EXPECT_EQ(build_recording_session(1), "1");
    EXPECT_EQ(build_recording_session(42), "42");
}

TEST(RecordingUuidSession, ParseEpochMsFromSessionId) {
    uint64_t ms = 0;
    EXPECT_TRUE(parse_epoch_ms_from_session_id("D7A3_1700000000123", &ms));
    EXPECT_EQ(ms, 1700000000123ULL);

    EXPECT_TRUE(parse_epoch_ms_from_session_id("1700000000123", &ms));
    EXPECT_EQ(ms, 1700000000123ULL);

    EXPECT_FALSE(parse_epoch_ms_from_session_id("D7A3_abc", &ms));
    EXPECT_FALSE(parse_epoch_ms_from_session_id("D7A3_", &ms));
    EXPECT_FALSE(parse_epoch_ms_from_session_id("", &ms));
}

TEST(RecordingUuidSession, ApplyRecordingUuidAndSession) {
    McapFileMetadata meta;
    meta.name = "cybercap.custom";
    meta.kv["foo"] = "bar";

    apply_recording_uuid(&meta, "550e8400-e29b-41d4-a716-446655440000");
    apply_recording_session(&meta, "0");

    ASSERT_TRUE(meta.kv.find("recording_uuid") != meta.kv.end());
    ASSERT_TRUE(meta.kv.find("recording_session") != meta.kv.end());
    EXPECT_EQ(meta.kv["recording_uuid"], "550e8400-e29b-41d4-a716-446655440000");
    EXPECT_EQ(meta.kv["recording_session"], "0");
    EXPECT_EQ(meta.kv["foo"], "bar");
}

}  // namespace
}  // namespace CyberCap
