add_executable(video_recording
    src/main.cpp
    src/video_recorder.cpp
    src/camera_capture.cpp
    src/audio_capture.cpp
    src/timestamp_extractor.cpp
    src/timebase.cpp
    src/video_encoder.cpp
    src/publish_time_first_frame_aligner.cpp
    src/warmup_frame_gate.cpp
    src/mcap_file_metadata.cpp
    src/recording_uuid_session.cpp
    src/fail_safe_metadata.cpp
    src/foxglove_schemas.cpp
    src/mcap_impl.cpp
)

target_include_directories(video_recording PRIVATE
    ${CMAKE_SOURCE_DIR}/src/video_recording/include
)

# GStreamer is optional for now (scaffolding)
pkg_check_modules(GSTREAMER gstreamer-1.0)
if(GSTREAMER_FOUND)
    message("GStreamer found: video encoding will use GStreamer")
else()
    message("GStreamer not found: video encoding will use placeholder")
endif()

target_link_libraries(video_recording PRIVATE
    common
    Threads::Threads
)

# ALSA for USB microphone capture (RawAudio)
# NOTE: On Debian/Ubuntu, runtime package provides libasound.so.2, but the dev package
# (libasound2-dev) provides headers and the libasound.so symlink needed for -lasound.
find_path(ALSA_INCLUDE_DIR NAMES alsa/asoundlib.h)
find_library(ALSA_LIBRARY
    NAMES asound libasound.so.2
    PATHS /usr/lib /usr/local/lib /lib /usr/lib/aarch64-linux-gnu /lib/aarch64-linux-gnu
)
if(ALSA_INCLUDE_DIR AND ALSA_LIBRARY)
    target_include_directories(video_recording PRIVATE ${ALSA_INCLUDE_DIR})
    target_link_libraries(video_recording PRIVATE ${ALSA_LIBRARY})
else()
    message(FATAL_ERROR
        "ALSA headers/libraries not found (required for USB microphone audio recording).\n"
        "Debian/Ubuntu: sudo apt-get install -y libasound2-dev\n"
        "Detected: ALSA_INCLUDE_DIR='${ALSA_INCLUDE_DIR}', ALSA_LIBRARY='${ALSA_LIBRARY}'"
    )
endif()

if(GSTREAMER_FOUND)
    target_link_libraries(video_recording PRIVATE ${GSTREAMER_LIBRARIES})
    target_include_directories(video_recording PRIVATE ${GSTREAMER_INCLUDE_DIRS})
endif()

pkg_check_modules(SQLITE3 REQUIRED sqlite3)
target_link_libraries(video_recording PRIVATE ${SQLITE3_LIBRARIES})
target_include_directories(video_recording PRIVATE ${SQLITE3_INCLUDE_DIRS})

# FFmpeg libraries for hardware-accelerated encoding via rkmpp
# 说明：板端优先静态链接自编 FFmpeg（FFMPEG_ROOT 下的 libav*.a），避免链接到系统 libavcodec.so 导致找不到 hevc_rkmpp。
if(CYBERCAP_FFMPEG_STATIC)
    target_include_directories(video_recording PRIVATE ${CYBERCAP_FFMPEG_INCLUDE_DIRS})
    target_link_libraries(video_recording PRIVATE ${CYBERCAP_FFMPEG_LIBRARIES} ${CYBERCAP_FFMPEG_SYSTEM_LIBS})
else()
    # 动态链接：使用系统 pkg-config（通常为 /usr/lib/aarch64-linux-gnu/libav*.so）
    pkg_check_modules(FFMPEG REQUIRED libavformat libavcodec libavutil libswscale)
    target_link_libraries(video_recording PRIVATE ${FFMPEG_LIBRARIES})
    target_include_directories(video_recording PRIVATE ${FFMPEG_INCLUDE_DIRS})
endif()

# MCAP library for container format (header-only)
find_path(MCAP_INCLUDE_DIR NAMES mcap/writer.hpp PATHS /usr/local/include /usr/include)

if(MCAP_INCLUDE_DIR)
    message(STATUS "Found MCAP headers: ${MCAP_INCLUDE_DIR}")
    target_include_directories(video_recording PRIVATE ${MCAP_INCLUDE_DIR})
    
    # MCAP is header-only but may need these libraries
    # Try to find them, but don't fail if not present
    find_library(MCAP_LIBRARY NAMES mcap)
    if(MCAP_LIBRARY)
        message(STATUS "Found MCAP library: ${MCAP_LIBRARY}")
        target_link_libraries(video_recording PRIVATE ${MCAP_LIBRARY})
    else()
        message(STATUS "MCAP library not found - using header-only mode")
    endif()
else()
    message(FATAL_ERROR "MCAP headers not found. Run scripts/install_mcap.sh to install.")
endif()

# LZ4 compression for MCAP (optional but recommended)
find_library(LZ4_LIBRARY NAMES lz4)
if(LZ4_LIBRARY)
    message(STATUS "Found LZ4: ${LZ4_LIBRARY}")
    target_link_libraries(video_recording PRIVATE ${LZ4_LIBRARY})
endif()

# Zstd compression for MCAP (optional but recommended)
find_library(ZSTD_LIBRARY NAMES zstd)
if(ZSTD_LIBRARY)
    message(STATUS "Found Zstd: ${ZSTD_LIBRARY}")
    target_link_libraries(video_recording PRIVATE ${ZSTD_LIBRARY})
endif()

# Note: Hardware acceleration is handled via FFmpeg's rkmpp codecs
# Install ffmpeg-rockchip (https://github.com/nyanmisaka/ffmpeg-rockchip) for HW accel
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
    message(STATUS "Building for aarch64 - FFmpeg rkmpp codecs will be used if available")

    # RGA hardware scaler for Rockchip platforms
    # 用于加速 MJPEG 解码后的 crop/convert（尤其是 YUVJ420P -> NV12），降低丢帧风险。
    # 优先使用开发目录下的静态库（参考 DataCollectGlass），找不到则回退系统安装的 librga。
    set(RKRGA_ROOT "/home/cyber/dev/rkrga_build" CACHE PATH "Path to Rockchip RGA build root (contains librga.a/so and include/)")
    option(CYBERCAP_RGA_STATIC "Prefer static librga.a when available (falls back to librga.so)" ON)

    # 自动寻找板端常用路径（与 DataCollectGlass 保持一致）
    if(NOT EXISTS "${RKRGA_ROOT}")
        foreach(_candidate "${RKRGA_ROOT}" "/home/cat/dev/rkrga_build")
            if(EXISTS "${_candidate}")
                set(RKRGA_ROOT "${_candidate}" CACHE PATH "Path to Rockchip RGA build root (contains librga.a/so and include/)" FORCE)
                message(STATUS "RKRGA_ROOT 自动设置为 ${RKRGA_ROOT}")
                break()
            endif()
        endforeach()
    endif()

    set(CYBERCAP_RGA_LIB "")
    set(CYBERCAP_RGA_INCLUDE_DIR "")
    if(EXISTS "${RKRGA_ROOT}/include/rga/rga.h" AND EXISTS "${RKRGA_ROOT}/include/rga/im2d.h")
        if(CYBERCAP_RGA_STATIC AND EXISTS "${RKRGA_ROOT}/librga.a")
            set(CYBERCAP_RGA_LIB "${RKRGA_ROOT}/librga.a")
        elseif(EXISTS "${RKRGA_ROOT}/librga.so")
            set(CYBERCAP_RGA_LIB "${RKRGA_ROOT}/librga.so")
        endif()
        if(CYBERCAP_RGA_LIB)
            set(CYBERCAP_RGA_INCLUDE_DIR "${RKRGA_ROOT}/include")
            message(STATUS "Using librga from RKRGA_ROOT: ${CYBERCAP_RGA_LIB}")
        endif()
    endif()

    # 回退：系统安装路径（/usr/lib, /usr/include）
    if(NOT CYBERCAP_RGA_LIB)
        # 若顶层 CMake 已探测到 librga（用于 FFmpeg 静态链接的系统依赖），这里直接复用，
        # 避免子目录因 find_* 搜索路径/策略差异而误判。
        if(DEFINED RGA_LIBRARY AND EXISTS "${RGA_LIBRARY}")
            set(CYBERCAP_RGA_LIB "${RGA_LIBRARY}")
        else()
            find_library(CYBERCAP_RGA_LIB NAMES rga)
        endif()

        # 头文件快速路径：板端常见安装布局（你当前就是 /usr/include/rga/*.h）。
        # 注意：不要依赖 find_path 的默认策略，部分环境（交叉编译/自定义 toolchain）会把 /usr/include 排除掉。
        if(NOT CYBERCAP_RGA_INCLUDE_DIR)
            if(EXISTS "/usr/include/rga/rga.h" AND EXISTS "/usr/include/rga/im2d.h")
                set(CYBERCAP_RGA_INCLUDE_DIR "/usr/include")
            elseif(EXISTS "/usr/include/rga.h" AND EXISTS "/usr/include/im2d.h")
                set(CYBERCAP_RGA_INCLUDE_DIR "/usr/include")
            elseif(EXISTS "/usr/local/include/rga/rga.h" AND EXISTS "/usr/local/include/rga/im2d.h")
                set(CYBERCAP_RGA_INCLUDE_DIR "/usr/local/include")
            elseif(EXISTS "/usr/local/include/rga.h" AND EXISTS "/usr/local/include/im2d.h")
                set(CYBERCAP_RGA_INCLUDE_DIR "/usr/local/include")
            endif()
        endif()

        # 兼容两种常见安装布局：
        # - /usr/include/rga/rga.h, /usr/include/rga/im2d.h
        # - /usr/include/rga.h, /usr/include/im2d.h
        if(NOT CYBERCAP_RGA_INCLUDE_DIR)
            find_path(CYBERCAP_RGA_INCLUDE_DIR NAMES rga/rga.h rga/im2d.h PATHS /usr/include /usr/local/include)
            if(NOT CYBERCAP_RGA_INCLUDE_DIR)
                find_path(CYBERCAP_RGA_INCLUDE_DIR NAMES rga.h im2d.h PATHS /usr/include /usr/local/include)
            endif()
        endif()
        if(CYBERCAP_RGA_LIB AND CYBERCAP_RGA_INCLUDE_DIR)
            message(STATUS "Found librga: ${CYBERCAP_RGA_LIB}")
            message(STATUS "RGA include dir: ${CYBERCAP_RGA_INCLUDE_DIR}")
        endif()
    endif()

    if(CYBERCAP_RGA_LIB AND CYBERCAP_RGA_INCLUDE_DIR)
        target_link_libraries(video_recording PRIVATE ${CYBERCAP_RGA_LIB})
        # 参考 DataCollectGlass：同时加入 ${RKRGA_ROOT} 与 ${RKRGA_ROOT}/include，避免不同构建产物的 include 布局差异
        if(CYBERCAP_RGA_INCLUDE_DIR STREQUAL "${RKRGA_ROOT}/include")
            target_include_directories(video_recording PRIVATE ${RKRGA_ROOT} ${CYBERCAP_RGA_INCLUDE_DIR})
        else()
            target_include_directories(video_recording PRIVATE ${CYBERCAP_RGA_INCLUDE_DIR})
        endif()
        target_compile_definitions(video_recording PRIVATE CYBERCAP_ENABLE_RGA=1)

        # librga 静态链接通常需要显式依赖 libdrm
        find_library(DRM_LIBRARY NAMES drm)
        if(DRM_LIBRARY)
            target_link_libraries(video_recording PRIVATE ${DRM_LIBRARY})
        endif()
    else()
        message(STATUS "librga not found - using software sws_scale for format conversion "
                       "(CYBERCAP_RGA_LIB=${CYBERCAP_RGA_LIB}, CYBERCAP_RGA_INCLUDE_DIR=${CYBERCAP_RGA_INCLUDE_DIR})")
    endif()
else()
    message(STATUS "Building for ${CMAKE_SYSTEM_PROCESSOR} - FFmpeg software codecs will be used")
endif()

install(TARGETS video_recording DESTINATION bin)
