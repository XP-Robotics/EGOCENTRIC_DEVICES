# Video Recording Tests

# Find Google Test
find_package(GTest REQUIRED)
include_directories(${GTEST_INCLUDE_DIRS})

# FFmpeg libraries (needed for timestamp_extractor)
if(CYBERCAP_FFMPEG_STATIC)
    set(VIDEO_RECORDING_TEST_FFMPEG_INCLUDE_DIRS ${CYBERCAP_FFMPEG_INCLUDE_DIRS})
    set(VIDEO_RECORDING_TEST_FFMPEG_LIBS ${CYBERCAP_FFMPEG_LIBRARIES} ${CYBERCAP_FFMPEG_SYSTEM_LIBS})
else()
    pkg_check_modules(FFMPEG REQUIRED libavformat libavcodec libavutil libswscale)
    set(VIDEO_RECORDING_TEST_FFMPEG_INCLUDE_DIRS ${FFMPEG_INCLUDE_DIRS})
    set(VIDEO_RECORDING_TEST_FFMPEG_LIBS ${FFMPEG_LIBRARIES})
endif()

add_executable(test_camera_capture
    test_camera_capture.cpp
    ../src/camera_capture.cpp
    ../src/timestamp_extractor.cpp
)

target_include_directories(test_camera_capture PRIVATE
    ${CMAKE_SOURCE_DIR}/src/video_recording/include
    ${CMAKE_SOURCE_DIR}/src/common/include
    ${GTEST_INCLUDE_DIRS}
    ${VIDEO_RECORDING_TEST_FFMPEG_INCLUDE_DIRS}
)

target_link_libraries(test_camera_capture PRIVATE
    common
    ${GTEST_LIBRARIES}
    ${GTEST_MAIN_LIBRARIES}
    pthread
    ${VIDEO_RECORDING_TEST_FFMPEG_LIBS}
)

add_test(NAME test_camera_capture COMMAND test_camera_capture)

# Hardware integration test (requires physical camera)
add_executable(test_camera_hardware
    test_camera_hardware.cpp
    ../src/camera_capture.cpp
    ../src/timestamp_extractor.cpp
)

target_include_directories(test_camera_hardware PRIVATE
    ${CMAKE_SOURCE_DIR}/src/video_recording/include
    ${CMAKE_SOURCE_DIR}/src/common/include
    ${VIDEO_RECORDING_TEST_FFMPEG_INCLUDE_DIRS}
)

target_link_libraries(test_camera_hardware PRIVATE
    common
    pthread
    ${VIDEO_RECORDING_TEST_FFMPEG_LIBS}
)

# Note: This test is not added to CTest since it requires hardware
# Run manually: ./bin/test_camera_hardware

add_executable(test_timestamp_extractor test_timestamp_extractor.cpp)
target_link_libraries(test_timestamp_extractor PRIVATE common)
add_test(NAME test_timestamp_extractor COMMAND test_timestamp_extractor)

add_executable(test_metadata_recovery test_metadata_recovery.cpp)
target_link_libraries(test_metadata_recovery PRIVATE common)
add_test(NAME test_metadata_recovery COMMAND test_metadata_recovery)

add_executable(test_recording_uuid_session
    test_recording_uuid_session.cpp
    ../src/recording_uuid_session.cpp
)

target_include_directories(test_recording_uuid_session PRIVATE
    ${CMAKE_SOURCE_DIR}/src/video_recording/include
    ${CMAKE_SOURCE_DIR}/src/common/include
    ${GTEST_INCLUDE_DIRS}
)

target_link_libraries(test_recording_uuid_session PRIVATE
    common
    ${GTEST_LIBRARIES}
    ${GTEST_MAIN_LIBRARIES}
    pthread
)

add_test(NAME test_recording_uuid_session COMMAND test_recording_uuid_session)

add_executable(test_mcap_file_metadata_policy
    test_mcap_file_metadata_policy.cpp
    ../src/mcap_file_metadata.cpp
)

target_include_directories(test_mcap_file_metadata_policy PRIVATE
    ${CMAKE_SOURCE_DIR}/src/video_recording/include
    ${CMAKE_SOURCE_DIR}/src/common/include
    ${GTEST_INCLUDE_DIRS}
)

target_link_libraries(test_mcap_file_metadata_policy PRIVATE
    common
    ${GTEST_LIBRARIES}
    ${GTEST_MAIN_LIBRARIES}
    pthread
)

add_test(NAME test_mcap_file_metadata_policy COMMAND test_mcap_file_metadata_policy)

# MCAP output format test with REAL camera input (validates Foxglove compatibility)
# Captures from actual camera, encodes H.265, writes to MCAP
# Find MCAP headers
find_path(MCAP_INCLUDE_DIR NAMES mcap/writer.hpp PATHS /usr/local/include /usr/include)

if(MCAP_INCLUDE_DIR)
    # Find compression libraries required by MCAP
    pkg_check_modules(LZ4 REQUIRED liblz4)
    pkg_check_modules(ZSTD REQUIRED libzstd)

    add_executable(test_mcap_output
        test_mcap_output.cpp
        ../src/foxglove_schemas.cpp
        ../src/camera_capture.cpp
        ../src/timestamp_extractor.cpp
        ../src/mcap_impl.cpp
    )

    target_include_directories(test_mcap_output PRIVATE
        ${CMAKE_SOURCE_DIR}/src/video_recording/include
        ${CMAKE_SOURCE_DIR}/src/common/include
        ${MCAP_INCLUDE_DIR}
        ${VIDEO_RECORDING_TEST_FFMPEG_INCLUDE_DIRS}
        ${LZ4_INCLUDE_DIRS}
        ${ZSTD_INCLUDE_DIRS}
    )

    target_link_libraries(test_mcap_output PRIVATE
        common
        ${VIDEO_RECORDING_TEST_FFMPEG_LIBS}
        ${LZ4_LIBRARIES}
        ${ZSTD_LIBRARIES}
        pthread
    )

    # Note: Not added to CTest since it requires real camera hardware
    # Run manually: ./bin/test_mcap_output [config_path] [output_dir] [num_frames]
    message(STATUS "MCAP output test enabled (requires real camera)")
else()
    message(STATUS "MCAP headers not found - skipping test_mcap_output")
endif()
