#include "video_encoder.h"
#include "logging.h"
#include <fstream>
#include <sstream>
#include <chrono>
#include <iomanip>
#include <filesystem>
#include <cstring>
#include <cstdlib>
#include <ctime>
#include <cstdarg>
#include <cstdio>
#include <cerrno>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>
#include <future>
#include <vector>
#include <algorithm>
#include <cctype>
#include <limits>

// Include FFmpeg headers (needed by encoder)
extern "C" {
#include <libavcodec/avcodec.h>
#include <libavcodec/bsf.h>
#include <libavutil/opt.h>
#include <libavutil/log.h>
#include <libavutil/imgutils.h>
#include <libavutil/mem.h>
#include <libavutil/pixfmt.h>
#include <libavutil/pixdesc.h>
#include <libavutil/hwcontext.h>
#include <libavutil/hwcontext_drm.h>
#include <libswscale/swscale.h>
}

// 过滤 FFmpeg 的刷屏日志（降低 I/O 开销，避免吞吐被日志拖垮）
static std::atomic<uint64_t> g_ffmpeg_suppressed_mjpeg_app_fields{0};
static std::atomic<uint64_t> g_ffmpeg_suppressed_swscale_deprecated_pixfmt{0};

static void ffmpeg_log_callback(void* ptr, int level, const char* fmt, va_list vl) {
    if (level > av_log_get_level()) {
        return;
    }

    // 先格式化一份用于关键字过滤；注意不要消费原始 va_list
    char buf[1024];
    va_list vl_copy;
    va_copy(vl_copy, vl);
    vsnprintf(buf, sizeof(buf), fmt, vl_copy);
    va_end(vl_copy);

    if (strstr(buf, "unable to decode APP fields") != nullptr) {
        g_ffmpeg_suppressed_mjpeg_app_fields.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    if (strstr(buf, "deprecated pixel format used") != nullptr) {
        g_ffmpeg_suppressed_swscale_deprecated_pixfmt.fetch_add(1, std::memory_order_relaxed);
        return;
    }

    // 其它日志保持默认输出（便于定位真正的错误）
    av_log_default_callback(ptr, level, fmt, vl);
}

// 注意：mjpeg_rkmpp 在部分平台上存在 DMA/CMA buffer pool 紧张的问题（多路并发时更明显）。
// 本工程通过“按相机可控开关 + 必要时 hwdownload 后立即释放 HW frame”的方式，尽量降低持有 HW buffer 的时长，
// 以便在多路场景下逐步验证可用性。

static bool env_flag_enabled(const char* name) {
    const char* v = std::getenv(name);
    return (v != nullptr) && !(v[0] == '0' && v[1] == '\0');
}

static int env_int(const char* name, int default_value) {
    const char* v = std::getenv(name);
    if (!v || v[0] == '\0') {
        return default_value;
    }

    char* end = nullptr;
    const long val = std::strtol(v, &end, 10);
    if (end == v) {
        return default_value;
    }
    if (val > std::numeric_limits<int>::max()) {
        return std::numeric_limits<int>::max();
    }
    if (val < std::numeric_limits<int>::min()) {
        return std::numeric_limits<int>::min();
    }
    return static_cast<int>(val);
}

static uint64_t env_u64_base0(const char* name, uint64_t default_value) {
    const char* v = std::getenv(name);
    if (!v || v[0] == '\0') {
        return default_value;
    }

    char* end = nullptr;
    const unsigned long long val = std::strtoull(v, &end, 0);  // base 0: supports 0x..
    if (end == v) {
        return default_value;
    }
    return static_cast<uint64_t>(val);
}

static AVPixelFormat env_pix_fmt(const char* name) {
    const char* v = std::getenv(name);
    if (!v || v[0] == '\0') {
        return AV_PIX_FMT_NONE;
    }

    // av_get_pix_fmt expects canonical names like "nv12", "nv21", "yuv420p".
    std::string s(v);
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return av_get_pix_fmt(s.c_str());
}

static std::string normalize_policy_token(std::string policy) {
    std::transform(policy.begin(), policy.end(), policy.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

    const auto begin = policy.find_first_not_of(" \t\r\n");
    if (begin == std::string::npos) {
        return {};
    }
    const auto end = policy.find_last_not_of(" \t\r\n");
    return policy.substr(begin, end - begin + 1);
}

static bool parse_policy_camera_id(std::string token, int* out_camera_id) {
    if (!out_camera_id) {
        return false;
    }

    if (token.size() > 5 && token.compare(token.size() - 5, 5, "_only") == 0) {
        token = token.substr(0, token.size() - 5);
    }

    if (token.rfind("camera", 0) == 0) {
        token = token.substr(6);
    } else if (token.rfind("cam", 0) == 0) {
        token = token.substr(3);
    }

    if (token.empty()) {
        return false;
    }
    for (char c : token) {
        if (!std::isdigit(static_cast<unsigned char>(c))) {
            return false;
        }
    }

    try {
        *out_camera_id = std::stoi(token);
    } catch (...) {
        return false;
    }
    return *out_camera_id >= 0;
}

static bool should_rotate_after_crop_for_camera(const std::string& policy_raw, int camera_id) {
    const std::string policy = normalize_policy_token(policy_raw);
    if (policy.empty() ||
        policy == "off" || policy == "false" || policy == "0" ||
        policy == "none" || policy == "disable" || policy == "disabled") {
        return false;
    }
    if (policy == "all" || policy == "on" || policy == "true" || policy == "1") {
        return true;
    }

    int configured_id = -1;
    if (parse_policy_camera_id(policy, &configured_id)) {
        return configured_id == camera_id;
    }
    return false;
}

// Note: CPU affinity was tested but made performance worse on big.LITTLE architectures

// RGA hardware scaler for Rockchip platforms
#if defined(__aarch64__) && defined(CYBERCAP_ENABLE_RGA)
// 兼容两种常见的 librga 头文件安装布局：
// - /usr/include/rga/rga.h, /usr/include/rga/im2d.h
// - /usr/include/rga.h, /usr/include/im2d.h
#if defined(__has_include)
#  if __has_include(<rga/rga.h>) && __has_include(<rga/im2d.h>)
#    include <rga/rga.h>
#    include <rga/im2d.h>
#  elif __has_include(<rga.h>) && __has_include(<im2d.h>)
#    include <rga.h>
#    include <im2d.h>
#  else
#    error "已启用 CYBERCAP_ENABLE_RGA，但未找到 RGA 头文件（rga.h/im2d.h）"
#  endif
#else
// 兜底：旧编译器不支持 __has_include 时，默认使用带 rga/ 前缀的布局
#  include <rga/rga.h>
#  include <rga/im2d.h>
#endif
#define USE_RGA 1

// Mutex for RGA access - RGA is a shared hardware resource
static std::mutex g_rga_mutex;
static bool g_rga_available = true;
// NOTE:
// IM_HAL_TRANSFORM_ROT_180 is typically an enum constant from im2d.h, not a preprocessor macro.
// So `#if defined(IM_HAL_TRANSFORM_ROT_180)` will always evaluate to false and incorrectly disable
// RGA rotate-180. We bind it directly here to keep rotate-on-RGA enabled on rkrga builds.
static constexpr int kRgaRotate180Usage = static_cast<int>(IM_HAL_TRANSFORM_ROT_180);

// 将 AVFrame 的 planar YUV 重新打包为 RGA 期望的紧凑布局（Y + U + V 连续），用于绕开
// FFmpeg 对每个 plane 单独对齐导致的 stride 不匹配问题（否则 RGA 会按自己的 stride 推导读错色度）。
struct RgaPlanarScratch {
    uint8_t* data = nullptr;
    size_t size = 0;
    int width = 0;
    int height = 0;
    int wstride = 0;
    int hstride = 0;
    int format = -1;

    ~RgaPlanarScratch() {
        if (data) {
            av_free(data);
            data = nullptr;
        }
    }
};

static int align_up_int(int v, int align) {
    if (align <= 0) return v;
    return ((v + align - 1) / align) * align;
}

static bool rga_pack_planar_yuv_for_im2d(const AVFrame* src,
                                        const AVPixFmtDescriptor* desc,
                                        RgaPlanarScratch& scratch) {
    if (!src || !desc) {
        return false;
    }
    if (!src->data[0] || !src->data[1] || !src->data[2]) {
        return false;
    }

    const int width = src->width;
    const int height = src->height;
    const int log2_chroma_w = desc->log2_chroma_w;
    const int log2_chroma_h = desc->log2_chroma_h;

    // RGA 对 YUV 要求至少 2 像素对齐；这里按 16 对齐（常见 stride 要求，且不会增加我们的固定宽度场景开销）。
    const int wstride = align_up_int(width, 16);
    const int hstride = height;

    const int chroma_wstride = wstride >> log2_chroma_w;
    const int chroma_hstride = hstride >> log2_chroma_h;
    const int chroma_width = width >> log2_chroma_w;
    const int chroma_height = height >> log2_chroma_h;

    if (wstride <= 0 || hstride <= 0 || chroma_wstride <= 0 || chroma_hstride <= 0 ||
        chroma_width <= 0 || chroma_height <= 0) {
        return false;
    }

    const size_t y_size = static_cast<size_t>(wstride) * static_cast<size_t>(hstride);
    const size_t u_size = static_cast<size_t>(chroma_wstride) * static_cast<size_t>(chroma_hstride);
    const size_t v_size = u_size;
    const size_t total = y_size + u_size + v_size;

    // 仅在分辨率/格式变化或缓冲不足时重新分配。
    if (!scratch.data || scratch.size < total ||
        scratch.width != width || scratch.height != height ||
        scratch.wstride != wstride || scratch.hstride != hstride ||
        scratch.format != src->format) {
        if (scratch.data) {
            av_free(scratch.data);
            scratch.data = nullptr;
        }
        scratch.data = static_cast<uint8_t*>(av_malloc(total));
        if (!scratch.data) {
            scratch.size = 0;
            return false;
        }
        scratch.size = total;
        scratch.width = width;
        scratch.height = height;
        scratch.wstride = wstride;
        scratch.hstride = hstride;
        scratch.format = src->format;
    }

    uint8_t* dst_y = scratch.data;
    uint8_t* dst_u = dst_y + y_size;
    uint8_t* dst_v = dst_u + u_size;

    // Copy Y plane
    const int src_y_ls = src->linesize[0];
    for (int y = 0; y < height; ++y) {
        std::memcpy(dst_y + static_cast<size_t>(y) * wstride,
                    src->data[0] + static_cast<size_t>(y) * src_y_ls,
                    static_cast<size_t>(width));
    }

    // Copy U/V planes
    const int src_u_ls = src->linesize[1];
    const int src_v_ls = src->linesize[2];
    for (int y = 0; y < chroma_height; ++y) {
        std::memcpy(dst_u + static_cast<size_t>(y) * chroma_wstride,
                    src->data[1] + static_cast<size_t>(y) * src_u_ls,
                    static_cast<size_t>(chroma_width));
        std::memcpy(dst_v + static_cast<size_t>(y) * chroma_wstride,
                    src->data[2] + static_cast<size_t>(y) * src_v_ls,
                    static_cast<size_t>(chroma_width));
    }

    return true;
}

// Convert FFmpeg pixel format to RGA format
static RgaSURF_FORMAT ffmpeg_to_rga_format(int av_format) {
    switch (av_format) {
        case AV_PIX_FMT_YUV420P:
        case AV_PIX_FMT_YUVJ420P:
            return RK_FORMAT_YCbCr_420_P;
        case AV_PIX_FMT_NV12:
            return RK_FORMAT_YCbCr_420_SP;
        case AV_PIX_FMT_NV21:
            return RK_FORMAT_YCrCb_420_SP;
        case AV_PIX_FMT_NV16:
            return RK_FORMAT_YCbCr_422_SP;
#ifdef AV_PIX_FMT_NV61
        case AV_PIX_FMT_NV61:
            return RK_FORMAT_YCrCb_422_SP;
#endif
#ifdef AV_PIX_FMT_NV24
        case AV_PIX_FMT_NV24:
            return RK_FORMAT_YCbCr_444_SP;
#endif
#ifdef AV_PIX_FMT_NV42
        case AV_PIX_FMT_NV42:
            return RK_FORMAT_YCrCb_444_SP;
#endif
        case AV_PIX_FMT_YUV422P:
        case AV_PIX_FMT_YUVJ422P:
            return RK_FORMAT_YCbCr_422_P;
        case AV_PIX_FMT_RGB24:
            return RK_FORMAT_RGB_888;
        case AV_PIX_FMT_BGR24:
            return RK_FORMAT_BGR_888;
        case AV_PIX_FMT_RGBA:
            return RK_FORMAT_RGBA_8888;
        case AV_PIX_FMT_BGRA:
            return RK_FORMAT_BGRA_8888;
        case AV_PIX_FMT_GRAY8:
            return RK_FORMAT_Y8;
        default:
            return RK_FORMAT_UNKNOWN;
    }
}

// Some FFmpeg builds don't define these pixel formats. Provide guarded helpers so we can
// still compile and keep the runtime logic simple.
static inline bool pixfmt_is_nv61(AVPixelFormat fmt) {
#ifdef AV_PIX_FMT_NV61
    return fmt == AV_PIX_FMT_NV61;
#else
    (void)fmt;
    return false;
#endif
}

static inline bool pixfmt_is_nv24(AVPixelFormat fmt) {
#ifdef AV_PIX_FMT_NV24
    return fmt == AV_PIX_FMT_NV24;
#else
    (void)fmt;
    return false;
#endif
}

static inline bool pixfmt_is_nv42(AVPixelFormat fmt) {
#ifdef AV_PIX_FMT_NV42
    return fmt == AV_PIX_FMT_NV42;
#else
    (void)fmt;
    return false;
#endif
}

// Check if FFmpeg pixel format is planar (separate Y, U, V planes)
// NOTE: im2d 的 wrapbuffer_virtualaddr 只接受一个基地址 + wstride/hstride；
//       对 planar YUV，我们需要保证内存布局符合 RGA 的推导规则，必要时先重新打包。
static bool is_planar_format(int av_format) {
    switch (av_format) {
        case AV_PIX_FMT_YUV420P:
        case AV_PIX_FMT_YUVJ420P:
        case AV_PIX_FMT_YUV422P:
        case AV_PIX_FMT_YUVJ422P:
        case AV_PIX_FMT_YUV444P:
        case AV_PIX_FMT_YUVJ444P:
            return true;  // Planar: Y, U, V at separate memory locations
        case AV_PIX_FMT_NV12:
        case AV_PIX_FMT_NV21:
        case AV_PIX_FMT_NV16:
            return false; // Semi-planar: Y plane, then interleaved UV
#ifdef AV_PIX_FMT_NV61
        case AV_PIX_FMT_NV61:
            return false;
#endif
#ifdef AV_PIX_FMT_NV24
        case AV_PIX_FMT_NV24:
            return false;
#endif
#ifdef AV_PIX_FMT_NV42
        case AV_PIX_FMT_NV42:
            return false;
#endif
        case AV_PIX_FMT_RGB24:
        case AV_PIX_FMT_BGR24:
        case AV_PIX_FMT_RGBA:
        case AV_PIX_FMT_BGRA:
        case AV_PIX_FMT_GRAY8:
            return false; // Packed formats
        default:
            return true;  // Assume planar for unknown formats (safer)
    }
}

// RGA 回退原因（用于统计/定位：为什么没有走到硬件 crop/convert）。
enum class RgaFailReason {
    None = 0,
    RgaUnavailable,
    UnsupportedFormat,
    DstPlanarUnsupported,
    SrcPackFailed,
    WrapBufferFailed,
    ProcessFailed,
    Other,
};

// RGA convert 耗时拆分：用于判断 convert 高是由于
// - planar->contiguous 打包（CPU memcpy）
// - 多路相机争用 RGA（等待 g_rga_mutex）
// - RGA 本身执行（improcess/imcvtcolor）
struct RgaTimingBreakdown {
    bool pack_used = false;
    uint64_t pack_us = 0;
    uint64_t lock_wait_us = 0;
    uint64_t exec_us = 0;
};

static const char* rga_fail_reason_str(RgaFailReason r) {
    switch (r) {
        case RgaFailReason::None: return "none";
        case RgaFailReason::RgaUnavailable: return "rga_unavailable";
        case RgaFailReason::UnsupportedFormat: return "unsupported_format";
        case RgaFailReason::DstPlanarUnsupported: return "dst_planar_unsupported";
        case RgaFailReason::SrcPackFailed: return "src_pack_failed";
        case RgaFailReason::WrapBufferFailed: return "wrapbuffer_failed";
        case RgaFailReason::ProcessFailed: return "improcess_failed";
        default: return "other";
    }
}

static inline void set_rga_fail(RgaFailReason* out_reason, int* out_status,
                               RgaFailReason reason, int status = 0) {
    if (out_reason) {
        *out_reason = reason;
    }
    if (out_status) {
        *out_status = status;
    }
}

static constexpr uint32_t fourcc_code(char a, char b, char c, char d) {
    return (static_cast<uint32_t>(static_cast<uint8_t>(a)) |
            (static_cast<uint32_t>(static_cast<uint8_t>(b)) << 8) |
            (static_cast<uint32_t>(static_cast<uint8_t>(c)) << 16) |
            (static_cast<uint32_t>(static_cast<uint8_t>(d)) << 24));
}

static const char* drm_fourcc_to_str(uint32_t fmt, char out[5]) {
    out[0] = static_cast<char>(fmt & 0xff);
    out[1] = static_cast<char>((fmt >> 8) & 0xff);
    out[2] = static_cast<char>((fmt >> 16) & 0xff);
    out[3] = static_cast<char>((fmt >> 24) & 0xff);
    out[4] = '\0';
    for (int i = 0; i < 4; ++i) {
        const unsigned char c = static_cast<unsigned char>(out[i]);
        if (c < 0x20 || c > 0x7e) {
            out[i] = '.';
        }
    }
    return out;
}

static RgaSURF_FORMAT drm_fourcc_to_rga_format(uint32_t drm_fmt) {
    switch (drm_fmt) {
        case fourcc_code('N', 'V', '1', '2'):
            return RK_FORMAT_YCbCr_420_SP;
        case fourcc_code('N', 'V', '2', '1'):
            return RK_FORMAT_YCrCb_420_SP;
        case fourcc_code('N', 'V', '1', '6'):
            return RK_FORMAT_YCbCr_422_SP;
        case fourcc_code('N', 'V', '6', '1'):
            return RK_FORMAT_YCrCb_422_SP;
        case fourcc_code('N', 'V', '2', '4'):
            return RK_FORMAT_YCbCr_444_SP;
        case fourcc_code('N', 'V', '4', '2'):
            return RK_FORMAT_YCrCb_444_SP;
        case fourcc_code('Y', 'U', 'Y', 'V'):
            return RK_FORMAT_YUYV_422;
        case fourcc_code('U', 'Y', 'V', 'Y'):
            return RK_FORMAT_UYVY_422;
        case fourcc_code('Y', 'V', 'Y', 'U'):
            return RK_FORMAT_YVYU_422;
        case fourcc_code('V', 'Y', 'U', 'Y'):
            return RK_FORMAT_VYUY_422;
        default:
            return RK_FORMAT_UNKNOWN;
    }
}

static bool drm_prime_get_fd_pitch_hstride_and_format(const AVFrame* frame,
                                                      int* out_fd,
                                                      int* out_pitch,
                                                      int* out_hstride,
                                                      uint32_t* out_drm_format) {
    if (!frame || !out_fd || !out_pitch || !out_hstride || !out_drm_format) {
        return false;
    }
    if (frame->format != AV_PIX_FMT_DRM_PRIME || !frame->data[0]) {
        return false;
    }

    const auto* desc = reinterpret_cast<const AVDRMFrameDescriptor*>(frame->data[0]);
    if (!desc || desc->nb_layers < 1 || desc->nb_objects < 1) {
        return false;
    }

    const AVDRMLayerDescriptor& layer = desc->layers[0];
    if (layer.nb_planes < 1) {
        return false;
    }

    const int obj_index = layer.planes[0].object_index;
    if (obj_index < 0 || obj_index >= desc->nb_objects) {
        return false;
    }

    // Only support the common case where all planes share the same dma-buf fd.
    for (int p = 0; p < layer.nb_planes; ++p) {
        if (layer.planes[p].object_index != obj_index) {
            return false;
        }
    }

    const int pitch = layer.planes[0].pitch;
    if (pitch <= 0) {
        return false;
    }
    if (layer.planes[0].offset != 0) {
        return false;
    }
    if (layer.nb_planes >= 2 && layer.planes[1].pitch != pitch) {
        return false;
    }

    // For NV12/NV16 style formats, UV plane offset tells the actual Y plane height stride.
    int hstride = frame->height;
    if (layer.nb_planes >= 2) {
        const uint32_t uv_off = layer.planes[1].offset;
        if (uv_off > 0 && (uv_off % static_cast<uint32_t>(pitch)) == 0) {
            const int hs = static_cast<int>(uv_off / static_cast<uint32_t>(pitch));
            if (hs >= frame->height) {
                hstride = hs;
            }
        }
    }

    *out_fd = desc->objects[obj_index].fd;
    *out_pitch = pitch;
    *out_hstride = hstride;
    *out_drm_format = layer.format;
    return (*out_fd >= 0) && (*out_pitch > 0) && (*out_hstride > 0);
}

// RGA crop/convert from DRM_PRIME (dma-buf) -> CPU frame (virtual address).
// Kept for Plan-B ROI/diagnostics; may be unused depending on build flags.
[[maybe_unused]] static bool rga_scale_convert_drm_to_cpu(
    AVFrame* src_hw_frame, AVFrame* dst_frame,
    int crop_x, int crop_width,
    RgaFailReason* out_fail_reason,
    int* out_fail_status,
    RgaTimingBreakdown* out_timing)
{
    set_rga_fail(out_fail_reason, out_fail_status, RgaFailReason::None, 0);
    if (out_timing) {
        *out_timing = RgaTimingBreakdown{};
    }
    if (!g_rga_available) {
        set_rga_fail(out_fail_reason, out_fail_status, RgaFailReason::RgaUnavailable, 0);
        return false;
    }
    if (!src_hw_frame || !dst_frame) {
        set_rga_fail(out_fail_reason, out_fail_status, RgaFailReason::Other, 0);
        return false;
    }

    int src_fd = -1;
    int src_pitch = 0;
    int src_hstride = 0;
    uint32_t src_drm_fmt = 0;
    if (!drm_prime_get_fd_pitch_hstride_and_format(src_hw_frame,
                                                   &src_fd, &src_pitch, &src_hstride,
                                                   &src_drm_fmt)) {
        set_rga_fail(out_fail_reason, out_fail_status, RgaFailReason::WrapBufferFailed, 0);
        return false;
    }

    const RgaSURF_FORMAT rga_src_fmt = drm_fourcc_to_rga_format(src_drm_fmt);
    const RgaSURF_FORMAT rga_dst_fmt = ffmpeg_to_rga_format(dst_frame->format);
    if (rga_src_fmt == RK_FORMAT_UNKNOWN || rga_dst_fmt == RK_FORMAT_UNKNOWN) {
        set_rga_fail(out_fail_reason, out_fail_status, RgaFailReason::UnsupportedFormat, 0);
        return false;
    }
    if (is_planar_format(dst_frame->format)) {
        set_rga_fail(out_fail_reason, out_fail_status, RgaFailReason::DstPlanarUnsupported, 0);
        return false;
    }

    // Calculate actual source region (after cropping)
    int src_x = crop_x;
    int src_y = 0;
    int src_w = (crop_width > 0) ? crop_width : src_hw_frame->width;
    int src_h = src_hw_frame->height;

    // Destination dimensions
    int dst_w = dst_frame->width;
    int dst_h = dst_frame->height;

    // RGA requires 2-pixel alignment for YUV formats
    src_x = src_x & ~1;
    src_w = src_w & ~1;
    dst_w = dst_w & ~1;

    const int src_wstride = src_pitch;  // bytes == pixels for YUV8 plane0
    const int dst_wstride = dst_frame->linesize[0];  // NV12/NV16: bytes == pixels
    const int dst_hstride = dst_frame->height;

    const auto lock_wait_start = std::chrono::steady_clock::now();
    std::unique_lock<std::mutex> lock(g_rga_mutex);
    const auto lock_wait_end = std::chrono::steady_clock::now();
    if (out_timing) {
        out_timing->lock_wait_us = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(lock_wait_end - lock_wait_start).count());
    }

    rga_buffer_t src_buf = wrapbuffer_fd_t(src_fd,
                                           src_hw_frame->width, src_hw_frame->height,
                                           src_wstride, src_hstride,
                                           rga_src_fmt);
    rga_buffer_t dst_buf = wrapbuffer_virtualaddr_t((void*)dst_frame->data[0],
                                                    dst_w, dst_h,
                                                    dst_wstride, dst_hstride,
                                                    rga_dst_fmt);
    if (src_buf.width == 0 || dst_buf.width == 0) {
        set_rga_fail(out_fail_reason, out_fail_status, RgaFailReason::WrapBufferFailed, 0);
        return false;
    }

    const im_rect src_rect = {src_x, src_y, src_w, src_h};
    const im_rect dst_rect = {0, 0, dst_w, dst_h};
    const int usage = IM_COLOR_SPACE_DEFAULT | IM_SYNC;

    const bool needs_scaling = (src_w != dst_w || src_h != dst_h);
    IM_STATUS status;

    const auto exec_start = std::chrono::steady_clock::now();
    if (needs_scaling || src_x > 0) {
        rga_buffer_t pat_buf = {};
        im_rect pat_rect = {};
        status = improcess(src_buf, dst_buf, pat_buf, src_rect, dst_rect, pat_rect, usage);
    } else {
        status = imcvtcolor(src_buf, dst_buf, rga_src_fmt, rga_dst_fmt);
    }
    const auto exec_end = std::chrono::steady_clock::now();
    if (out_timing) {
        out_timing->exec_us = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(exec_end - exec_start).count());
    }

    if (status != IM_STATUS_SUCCESS) {
        set_rga_fail(out_fail_reason, out_fail_status, RgaFailReason::ProcessFailed, status);
        return false;
    }

    return true;
}

// RGA crop/convert from DRM_PRIME (dma-buf) -> DRM_PRIME (dma-buf).
static bool rga_scale_convert_drm_to_drm(
    AVFrame* src_hw_frame, AVFrame* dst_hw_frame,
    int crop_x, int crop_width,
    bool rotate_180,
    RgaFailReason* out_fail_reason,
    int* out_fail_status,
    RgaTimingBreakdown* out_timing)
{
    set_rga_fail(out_fail_reason, out_fail_status, RgaFailReason::None, 0);
    if (out_timing) {
        *out_timing = RgaTimingBreakdown{};
    }
    if (!g_rga_available) {
        set_rga_fail(out_fail_reason, out_fail_status, RgaFailReason::RgaUnavailable, 0);
        return false;
    }
    if (!src_hw_frame || !dst_hw_frame) {
        set_rga_fail(out_fail_reason, out_fail_status, RgaFailReason::Other, 0);
        return false;
    }

    int src_fd = -1;
    int src_pitch = 0;
    int src_hstride = 0;
    uint32_t src_drm_fmt = 0;
    if (!drm_prime_get_fd_pitch_hstride_and_format(src_hw_frame,
                                                   &src_fd, &src_pitch, &src_hstride,
                                                   &src_drm_fmt)) {
        set_rga_fail(out_fail_reason, out_fail_status, RgaFailReason::WrapBufferFailed, 0);
        return false;
    }

    int dst_fd = -1;
    int dst_pitch = 0;
    int dst_hstride = 0;
    uint32_t dst_drm_fmt = 0;
    if (!drm_prime_get_fd_pitch_hstride_and_format(dst_hw_frame,
                                                   &dst_fd, &dst_pitch, &dst_hstride,
                                                   &dst_drm_fmt)) {
        set_rga_fail(out_fail_reason, out_fail_status, RgaFailReason::WrapBufferFailed, 0);
        return false;
    }

    const RgaSURF_FORMAT rga_src_fmt = drm_fourcc_to_rga_format(src_drm_fmt);
    const RgaSURF_FORMAT rga_dst_fmt = drm_fourcc_to_rga_format(dst_drm_fmt);
    if (rga_src_fmt == RK_FORMAT_UNKNOWN || rga_dst_fmt == RK_FORMAT_UNKNOWN) {
        set_rga_fail(out_fail_reason, out_fail_status, RgaFailReason::UnsupportedFormat, 0);
        return false;
    }

    int src_x = crop_x;
    int src_y = 0;
    int src_w = (crop_width > 0) ? crop_width : src_hw_frame->width;
    int src_h = src_hw_frame->height;

    int dst_w = dst_hw_frame->width;
    int dst_h = dst_hw_frame->height;

    src_x = src_x & ~1;
    src_w = src_w & ~1;
    dst_w = dst_w & ~1;

    const int src_wstride = src_pitch;
    const int dst_wstride = dst_pitch;

    const auto lock_wait_start = std::chrono::steady_clock::now();
    std::unique_lock<std::mutex> lock(g_rga_mutex);
    const auto lock_wait_end = std::chrono::steady_clock::now();
    if (out_timing) {
        out_timing->lock_wait_us = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(lock_wait_end - lock_wait_start).count());
    }

    rga_buffer_t src_buf = wrapbuffer_fd_t(src_fd,
                                           src_hw_frame->width, src_hw_frame->height,
                                           src_wstride, src_hstride,
                                           rga_src_fmt);
    rga_buffer_t dst_buf = wrapbuffer_fd_t(dst_fd,
                                           dst_w, dst_h,
                                           dst_wstride, dst_hstride,
                                           rga_dst_fmt);
    if (src_buf.width == 0 || dst_buf.width == 0) {
        set_rga_fail(out_fail_reason, out_fail_status, RgaFailReason::WrapBufferFailed, 0);
        return false;
    }

    const im_rect src_rect = {src_x, src_y, src_w, src_h};
    const im_rect dst_rect = {0, 0, dst_w, dst_h};
    int usage = IM_COLOR_SPACE_DEFAULT | IM_SYNC;
    if (rotate_180) {
        if (kRgaRotate180Usage == 0) {
            set_rga_fail(out_fail_reason, out_fail_status, RgaFailReason::UnsupportedFormat, 0);
            return false;
        }
        usage |= kRgaRotate180Usage;
    }
    const bool needs_scaling = (src_w != dst_w || src_h != dst_h);

    IM_STATUS status;
    const auto exec_start = std::chrono::steady_clock::now();
    if (needs_scaling || src_x > 0) {
        rga_buffer_t pat_buf = {};
        im_rect pat_rect = {};
        status = improcess(src_buf, dst_buf, pat_buf, src_rect, dst_rect, pat_rect, usage);
    } else {
        status = imcvtcolor(src_buf, dst_buf, rga_src_fmt, rga_dst_fmt);
    }
    const auto exec_end = std::chrono::steady_clock::now();
    if (out_timing) {
        out_timing->exec_us = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(exec_end - exec_start).count());
    }

    if (status != IM_STATUS_SUCCESS) {
        set_rga_fail(out_fail_reason, out_fail_status, RgaFailReason::ProcessFailed, status);
        return false;
    }

    return true;
}

// Perform hardware-accelerated format conversion using RGA
// NOTE:
// - 支持 YUV420P/YUVJ420P/YUV422P/YUVJ422P/NV12/NV21 等常见格式；
// - 对 planar YUV（FFmpeg MJPEG 软件解码常见输出 YUVJ420P）会先打包为 RGA 期望布局，再走硬件转换；
// - 失败时会自动回退到 sws_scale。
static bool rga_scale_convert(
    AVFrame* src_frame, AVFrame* dst_frame,
    int crop_x, int crop_width,
    bool rotate_180,
    RgaFailReason* out_fail_reason,
    int* out_fail_status,
    RgaTimingBreakdown* out_timing)
{
    set_rga_fail(out_fail_reason, out_fail_status, RgaFailReason::None, 0);
    if (out_timing) {
        *out_timing = RgaTimingBreakdown{};
    }
    if (!g_rga_available) {
        set_rga_fail(out_fail_reason, out_fail_status, RgaFailReason::RgaUnavailable, 0);
        return false;
    }

    RgaSURF_FORMAT rga_src_fmt = ffmpeg_to_rga_format(src_frame->format);
    RgaSURF_FORMAT rga_dst_fmt = ffmpeg_to_rga_format(dst_frame->format);

    if (rga_src_fmt == RK_FORMAT_UNKNOWN || rga_dst_fmt == RK_FORMAT_UNKNOWN) {
        set_rga_fail(out_fail_reason, out_fail_status, RgaFailReason::UnsupportedFormat, 0);
        return false;  // Unsupported format, fall back to sws_scale
    }
    // 目前仅对“目标为 NV12/NV21 等非-planar 格式”启用 RGA 路径；
    // planar 目标（如 libx265 的 YUV420P）其内存 layout/stride 约束更复杂，优先走 sws_scale 兜底。
    if (is_planar_format(dst_frame->format)) {
        set_rga_fail(out_fail_reason, out_fail_status, RgaFailReason::DstPlanarUnsupported, 0);
        return false;
    }

    // IMPORTANT:
    // We observed a color regression starting from commit 9940e2d ("use rga?") where planar MJPEG
    // decode outputs (e.g., yuvj420p/yuvj422p) were packed and fed into RGA. This can produce
    // "green-ish / wrong chroma" frames if the assumed planar layout/stride doesn't match librga.
    // To keep the pipeline correct by default, planar->RGA is disabled unless explicitly enabled.
    const bool disable_planar = env_flag_enabled("CYBERCAP_RGA_DISABLE_PLANAR");
    const bool enable_planar = env_flag_enabled("CYBERCAP_RGA_ENABLE_PLANAR");
    if (is_planar_format(src_frame->format) && (disable_planar || !enable_planar)) {
        static std::atomic<bool> logged{false};
        if (!logged.exchange(true, std::memory_order_relaxed)) {
            LOG_WARN("RGA planar input disabled by default (color regression guard). "
                     "Falling back to sws_scale for planar formats. "
                     "Set CYBERCAP_RGA_ENABLE_PLANAR=1 to re-enable (experimental).");
        }
        set_rga_fail(out_fail_reason, out_fail_status, RgaFailReason::UnsupportedFormat, 0);
        return false;
    }

    // Calculate actual source region (after cropping)
    int src_x = crop_x;
    int src_y = 0;
    int src_w = (crop_width > 0) ? crop_width : src_frame->width;
    int src_h = src_frame->height;

    // Destination dimensions
    int dst_w = dst_frame->width;
    int dst_h = dst_frame->height;

    // RGA requires 2-pixel alignment for YUV formats
    src_x = src_x & ~1;  // Align to 2
    src_w = src_w & ~1;
    dst_w = dst_w & ~1;

    // 对 planar YUV：优先把 FFmpeg frame 打包成 RGA 期望布局（避免 stride/plane padding 不一致导致颜色错位）。
    // 对 NV12/NV21/packed：直接使用原始 data[0]。
    const uint8_t* src_ptr = src_frame->data[0];
    int src_wstride = src_frame->width;
    int src_hstride = src_frame->height;
    thread_local RgaPlanarScratch tl_planar_scratch;
    if (is_planar_format(src_frame->format)) {
        const AVPixelFormat src_fmt = static_cast<AVPixelFormat>(src_frame->format);
        const AVPixFmtDescriptor* desc = av_pix_fmt_desc_get(src_fmt);
        if (!desc || !(desc->flags & AV_PIX_FMT_FLAG_PLANAR)) {
            set_rga_fail(out_fail_reason, out_fail_status, RgaFailReason::Other, 0);
            return false;
        }

        const auto pack_start = std::chrono::steady_clock::now();
        const bool pack_ok = rga_pack_planar_yuv_for_im2d(src_frame, desc, tl_planar_scratch);
        const auto pack_end = std::chrono::steady_clock::now();
        if (out_timing) {
            out_timing->pack_used = true;
            out_timing->pack_us = static_cast<uint64_t>(
                std::chrono::duration_cast<std::chrono::microseconds>(pack_end - pack_start).count());
        }
        if (!pack_ok) {
            set_rga_fail(out_fail_reason, out_fail_status, RgaFailReason::SrcPackFailed, 0);
            return false;
        }
        src_ptr = tl_planar_scratch.data;
        src_wstride = tl_planar_scratch.wstride;
        src_hstride = tl_planar_scratch.hstride;
    } else {
        // YUV semi-planar / packed formats：wstride 用 linesize（bytes == pixels for YUV8）
        src_wstride = src_frame->linesize[0];
        src_hstride = src_frame->height;
    }

    // Serialize RGA access - RGA is a shared hardware resource
    const auto lock_wait_start = std::chrono::steady_clock::now();
    std::unique_lock<std::mutex> lock(g_rga_mutex);
    const auto lock_wait_end = std::chrono::steady_clock::now();
    if (out_timing) {
        out_timing->lock_wait_us = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(lock_wait_end - lock_wait_start).count());
    }

    // Set up source buffer with FULL frame dimensions (RGA will crop from it)
    // NOTE: 直接调用 *_t API，避免 wrapbuffer_virtualaddr 宏在不同版本/编译选项下的兼容性问题。
    rga_buffer_t src_buf = wrapbuffer_virtualaddr_t(
        (void*)src_ptr,
        src_frame->width, src_frame->height,
        src_wstride, src_hstride,
        rga_src_fmt);

    // Set up destination buffer
    const int dst_wstride = dst_frame->linesize[0];  // NV12：bytes==pixels
    const int dst_hstride = dst_frame->height;
    rga_buffer_t dst_buf = wrapbuffer_virtualaddr_t(
        (void*)dst_frame->data[0],
        dst_w, dst_h,
        dst_wstride, dst_hstride,
        rga_dst_fmt);

    if (src_buf.width == 0 || dst_buf.width == 0) {
        set_rga_fail(out_fail_reason, out_fail_status, RgaFailReason::WrapBufferFailed, 0);
        return false;
    }

    // Define source crop rectangle
    im_rect src_rect = {src_x, src_y, src_w, src_h};
    // Define destination rectangle (full destination)
    im_rect dst_rect = {0, 0, dst_w, dst_h};

    // Build usage flags for the operation
    int usage = IM_COLOR_SPACE_DEFAULT | IM_SYNC;
    if (rotate_180) {
        if (kRgaRotate180Usage == 0) {
            set_rga_fail(out_fail_reason, out_fail_status, RgaFailReason::UnsupportedFormat, 0);
            return false;
        }
        usage |= kRgaRotate180Usage;
    }

    // Check if we need scaling
    bool needs_scaling = (src_w != dst_w || src_h != dst_h);

    IM_STATUS status;

    const auto exec_start = std::chrono::steady_clock::now();
    if (needs_scaling || src_x > 0) {
        // Use improcess for combined crop + scale + color convert
        // improcess(src, dst, pat, src_rect, dst_rect, pat_rect, usage)
        rga_buffer_t pat_buf = {};  // No pattern buffer needed
        im_rect pat_rect = {};

        status = improcess(src_buf, dst_buf, pat_buf, src_rect, dst_rect, pat_rect, usage);
    } else {
        // Simple color conversion without crop/scale
        status = imcvtcolor(src_buf, dst_buf, rga_src_fmt, rga_dst_fmt);
    }
    const auto exec_end = std::chrono::steady_clock::now();
    if (out_timing) {
        out_timing->exec_us = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(exec_end - exec_start).count());
    }

    if (status != IM_STATUS_SUCCESS) {
        set_rga_fail(out_fail_reason, out_fail_status, RgaFailReason::ProcessFailed, status);
        // Log error once - don't spam the logs
        static bool logged_error = false;
        if (!logged_error) {
            const char* err_str = imStrError(status);
            LOG_WARN("RGA operation failed: " + std::string(err_str ? err_str : "unknown") +
                     " (status=" + std::to_string(status) + "), using sws_scale");
            logged_error = true;
        }
        return false;
    }

    // 仅首次成功时提示一次，方便板端确认是否真正走到 RGA 路径（不刷屏）。
    static std::atomic<bool> logged_ok{false};
    if (!logged_ok.exchange(true, std::memory_order_relaxed)) {
        LOG_INFO("RGA fast path enabled: using hardware crop/convert");
    }

    return true;
}

#else
#define USE_RGA 0
#endif

namespace CyberCap {

// 复用 swsContext：只有当 src/dst 参数变化时才重建，避免每帧 sws_getContext 导致吞吐骤降
static bool ensure_sws_context(CameraTrack& track,
                               int src_w, int src_h, AVPixelFormat src_fmt,
                               int dst_w, int dst_h, AVPixelFormat dst_fmt) {
    const bool params_match =
        track.sws_ctx &&
        track.sws_src_width == src_w &&
        track.sws_src_height == src_h &&
        track.sws_src_format == static_cast<int>(src_fmt) &&
        track.sws_dst_width == dst_w &&
        track.sws_dst_height == dst_h &&
        track.sws_dst_format == static_cast<int>(dst_fmt);

    if (params_match) {
        return true;
    }

    if (track.sws_ctx) {
        sws_freeContext(track.sws_ctx);
        track.sws_ctx = nullptr;
    }

    track.sws_ctx = sws_getContext(
        src_w, src_h, src_fmt,
        dst_w, dst_h, dst_fmt,
        SWS_FAST_BILINEAR, nullptr, nullptr, nullptr);

    if (!track.sws_ctx) {
        LOG_ERROR("Failed to create swsContext (src=" + std::to_string(src_w) + "x" +
                  std::to_string(src_h) + ", fmt=" + std::to_string(static_cast<int>(src_fmt)) +
                  " -> dst=" + std::to_string(dst_w) + "x" + std::to_string(dst_h) +
                  ", fmt=" + std::to_string(static_cast<int>(dst_fmt)) + ")");
        return false;
    }

    track.sws_src_width = src_w;
    track.sws_src_height = src_h;
    track.sws_src_format = static_cast<int>(src_fmt);
    track.sws_dst_width = dst_w;
    track.sws_dst_height = dst_h;
    track.sws_dst_format = static_cast<int>(dst_fmt);
    return true;
}

// AnnexB quick check + HEVC NAL header sanity.
// This avoids false positives when the buffer is actually length-prefixed (mp4-style) and
// the first 3 bytes of the NAL length happen to be 00 00 01.
static bool starts_with_annexb_start_code_hevc_sane(const uint8_t* data, size_t size) {
    if (!data || size < 6) {
        return false;
    }

    size_t nal = 0;
    if (data[0] == 0x00 && data[1] == 0x00 && data[2] == 0x01) {
        nal = 3;
    } else if (data[0] == 0x00 && data[1] == 0x00 && data[2] == 0x00 && data[3] == 0x01) {
        nal = 4;
    } else {
        return false;
    }

    if (nal + 2 > size) {
        return false;
    }

    const uint8_t h0 = data[nal];
    const uint8_t h1 = data[nal + 1];

    // HEVC NAL header:
    // - forbidden_zero_bit must be 0
    // - temporal_id_plus1 (lowest 3 bits of byte 1) must be non-zero
    if (h0 & 0x80) {
        return false;
    }
    if ((h1 & 0x07) == 0) {
        return false;
    }

    return true;
}

static std::string pix_fmt_name_or_unknown(int fmt) {
    const char* name = av_get_pix_fmt_name(static_cast<AVPixelFormat>(fmt));
    return name ? std::string(name) : std::string("unknown");
}

static bool dump_frame_packed(const std::string& path, const AVFrame* frame) {
    if (!frame || frame->width <= 0 || frame->height <= 0) {
        return false;
    }

    const AVPixelFormat fmt = static_cast<AVPixelFormat>(frame->format);
    const int buf_size = av_image_get_buffer_size(fmt, frame->width, frame->height, 1);
    if (buf_size <= 0) {
        return false;
    }

    std::vector<uint8_t> buf(static_cast<size_t>(buf_size));
    const int copied = av_image_copy_to_buffer(
        buf.data(), buf_size,
        (const uint8_t* const*)frame->data, frame->linesize,
        fmt, frame->width, frame->height, 1);
    if (copied < 0) {
        return false;
    }

    std::ofstream f(path, std::ios::binary | std::ios::out | std::ios::trunc);
    if (!f.is_open()) {
        return false;
    }
    f.write(reinterpret_cast<const char*>(buf.data()), static_cast<std::streamsize>(copied));
    return f.good();
}

// Debug/compat: swap NV12 <-> NV21 by swapping interleaved UV bytes in-place.
static void swap_nv12_uv_inplace(AVFrame* frame) {
    if (!frame || frame->format != AV_PIX_FMT_NV12 || !frame->data[1]) {
        return;
    }

    const int uv_h = frame->height / 2;
    const int uv_w = frame->width & ~1;  // 2-byte pairs
    for (int y = 0; y < uv_h; ++y) {
        uint8_t* row = frame->data[1] + static_cast<size_t>(y) * frame->linesize[1];
        for (int x = 0; x + 1 < uv_w; x += 2) {
            const uint8_t t = row[x];
            row[x] = row[x + 1];
            row[x + 1] = t;
        }
    }
}

static void rotate_plane_u8_180(uint8_t* plane, int linesize, int width, int height) {
    if (!plane || linesize <= 0 || width <= 0 || height <= 0) {
        return;
    }

    const int half_h = height / 2;
    for (int y = 0; y < half_h; ++y) {
        uint8_t* top = plane + static_cast<size_t>(y) * linesize;
        uint8_t* bottom = plane + static_cast<size_t>(height - 1 - y) * linesize;
        for (int x = 0; x < width; ++x) {
            const int xr = width - 1 - x;
            const uint8_t tmp = top[x];
            top[x] = bottom[xr];
            bottom[xr] = tmp;
        }
    }

    if ((height & 1) != 0) {
        uint8_t* mid = plane + static_cast<size_t>(half_h) * linesize;
        for (int x = 0; x < width / 2; ++x) {
            const int xr = width - 1 - x;
            const uint8_t tmp = mid[x];
            mid[x] = mid[xr];
            mid[xr] = tmp;
        }
    }
}

static void rotate_plane_uv_pairs_180(uint8_t* plane, int linesize, int width_bytes, int height) {
    if (!plane || linesize <= 0 || width_bytes <= 1 || height <= 0) {
        return;
    }

    const int pair_bytes = width_bytes & ~1;  // Ensure full UV pairs.
    const int pair_count = pair_bytes / 2;
    if (pair_count <= 0) {
        return;
    }

    const int half_h = height / 2;
    for (int y = 0; y < half_h; ++y) {
        uint8_t* top = plane + static_cast<size_t>(y) * linesize;
        uint8_t* bottom = plane + static_cast<size_t>(height - 1 - y) * linesize;
        for (int p = 0; p < pair_count; ++p) {
            const int top_idx = p * 2;
            const int bottom_idx = (pair_count - 1 - p) * 2;
            const uint8_t tmp_u = top[top_idx];
            const uint8_t tmp_v = top[top_idx + 1];
            top[top_idx] = bottom[bottom_idx];
            top[top_idx + 1] = bottom[bottom_idx + 1];
            bottom[bottom_idx] = tmp_u;
            bottom[bottom_idx + 1] = tmp_v;
        }
    }

    if ((height & 1) != 0) {
        uint8_t* mid = plane + static_cast<size_t>(half_h) * linesize;
        for (int p = 0; p < pair_count / 2; ++p) {
            const int left_idx = p * 2;
            const int right_idx = (pair_count - 1 - p) * 2;
            const uint8_t tmp_u = mid[left_idx];
            const uint8_t tmp_v = mid[left_idx + 1];
            mid[left_idx] = mid[right_idx];
            mid[left_idx + 1] = mid[right_idx + 1];
            mid[right_idx] = tmp_u;
            mid[right_idx + 1] = tmp_v;
        }
    }
}

static bool rotate_frame_180_inplace(AVFrame* frame) {
    if (!frame || frame->width <= 0 || frame->height <= 0) {
        return false;
    }

    const AVPixelFormat fmt = static_cast<AVPixelFormat>(frame->format);
    const int width = frame->width;
    const int height = frame->height;

    switch (fmt) {
        case AV_PIX_FMT_NV12:
        case AV_PIX_FMT_NV21:
            if (!frame->data[0] || !frame->data[1]) {
                return false;
            }
            rotate_plane_u8_180(frame->data[0], frame->linesize[0], width, height);
            rotate_plane_uv_pairs_180(frame->data[1], frame->linesize[1], width, height / 2);
            return true;

        case AV_PIX_FMT_YUV420P:
        case AV_PIX_FMT_YUVJ420P: {
            if (!frame->data[0] || !frame->data[1] || !frame->data[2]) {
                return false;
            }
            const int cw = (width + 1) >> 1;
            const int ch = (height + 1) >> 1;
            rotate_plane_u8_180(frame->data[0], frame->linesize[0], width, height);
            rotate_plane_u8_180(frame->data[1], frame->linesize[1], cw, ch);
            rotate_plane_u8_180(frame->data[2], frame->linesize[2], cw, ch);
            return true;
        }

        default:
            return false;
    }
}

// Minimal HEVC AnnexB parser: detect if a buffer contains VPS/SPS/PPS NAL units.
// NAL unit types (HEVC):
//   32 = VPS, 33 = SPS, 34 = PPS
static bool hevc_annexb_has_vps_sps_pps(const uint8_t* data, size_t size) {
    if (!data || size < 6) {
        return false;
    }

    auto find_start_code = [&](size_t from) -> size_t {
        for (size_t i = from; i + 3 < size; ++i) {
            if (data[i] == 0x00 && data[i + 1] == 0x00) {
                if (data[i + 2] == 0x01) {
                    return i;
                }
                if (i + 4 < size && data[i + 2] == 0x00 && data[i + 3] == 0x01) {
                    return i;
                }
            }
        }
        return static_cast<size_t>(-1);
    };

    bool has_vps = false;
    bool has_sps = false;
    bool has_pps = false;

    size_t pos = 0;
    while (true) {
        const size_t sc = find_start_code(pos);
        if (sc == static_cast<size_t>(-1)) {
            break;
        }
        const size_t sc_len = (data[sc + 2] == 0x01) ? 3 : 4;
        const size_t nal_start = sc + sc_len;
        if (nal_start >= size) {
            break;
        }

        const uint8_t nal_header0 = data[nal_start];
        const uint8_t nal_type = (nal_header0 >> 1) & 0x3F;
        if (nal_type == 32) has_vps = true;
        else if (nal_type == 33) has_sps = true;
        else if (nal_type == 34) has_pps = true;
        if (has_vps && has_sps && has_pps) {
            return true;
        }

        pos = nal_start + 1;
    }

    return has_vps && has_sps && has_pps;
}

static bool init_hevc_mp4toannexb_bsf(CameraTrack& track) {
    if (!track.encoder_ctx || track.hevc_bsf_ctx) {
        return false;
    }
    if (track.encoder_ctx->codec_id != AV_CODEC_ID_HEVC) {
        return false;
    }

    const char* encoder_name = (track.encoder_ctx->codec && track.encoder_ctx->codec->name)
                                   ? track.encoder_ctx->codec->name
                                   : "";

    // 默认只对 hevc_rkmpp 开启：其输出经常是 length-prefixed 或参数集在 extradata，Foxglove 需要 AnnexB + VPS/SPS/PPS。
    // 如需强制对所有 HEVC encoder 开启，可设置 CYBERCAP_FORCE_HEVC_MP4TOANNEXB=1（实验性）。
    const char* force_env = std::getenv("CYBERCAP_FORCE_HEVC_MP4TOANNEXB");
    const bool force = (force_env != nullptr) && !(force_env[0] == '0' && force_env[1] == '\0');
    if (!force && std::strcmp(encoder_name, "hevc_rkmpp") != 0) {
        return false;
    }

    const AVBitStreamFilter* bsf = av_bsf_get_by_name("hevc_mp4toannexb");
    if (!bsf) {
        LOG_WARN("FFmpeg bitstream filter hevc_mp4toannexb not available; Foxglove may fail to decode HEVC");
        return false;
    }

    AVBSFContext* bsf_ctx = nullptr;
    int ret = av_bsf_alloc(bsf, &bsf_ctx);
    if (ret < 0 || !bsf_ctx) {
        LOG_WARN("Failed to allocate hevc_mp4toannexb bitstream filter (ret=" + std::to_string(ret) + ")");
        return false;
    }

    ret = avcodec_parameters_from_context(bsf_ctx->par_in, track.encoder_ctx);
    if (ret < 0) {
        LOG_WARN("Failed to init hevc_mp4toannexb: avcodec_parameters_from_context failed (ret=" + std::to_string(ret) + ")");
        av_bsf_free(&bsf_ctx);
        return false;
    }
    bsf_ctx->time_base_in = track.encoder_ctx->time_base;

    ret = av_bsf_init(bsf_ctx);
    if (ret < 0) {
        char errbuf[256];
        av_strerror(ret, errbuf, sizeof(errbuf));
        LOG_WARN("Failed to init hevc_mp4toannexb: " + std::string(errbuf));
        av_bsf_free(&bsf_ctx);
        return false;
    }

    track.hevc_bsf_ctx = bsf_ctx;
    LOG_INFO("Camera " + std::to_string(track.camera_id) +
             " enabled HEVC bitstream filter: hevc_mp4toannexb (encoder=" + std::string(encoder_name) +
             (force ? ", forced" : "") + ")");
    return true;
}

VideoEncoder::VideoEncoder(const std::string& output_dir,
                           SyncMode sync_mode,
                           const std::string& mjpeg_hw_decode_policy,
                           const std::string& crop_rotate_180_policy)
    : output_dir_(output_dir),
      encoding_(false),
      frame_count_(0),
      bytes_written_(0),
      sync_mode_(sync_mode),
      mcap_writer_(nullptr),
      imu_channel_id_(0),
      mjpeg_hw_decode_policy_(mjpeg_hw_decode_policy),
      crop_rotate_180_policy_(crop_rotate_180_policy) {
}

VideoEncoder::~VideoEncoder() {
    stop_encoding();
}

bool VideoEncoder::init() {
    LOG_INFO("Initializing video encoder with FFmpeg + rkmpp hardware acceleration");

    // Create output directory if it doesn't exist
    try {
        std::filesystem::create_directories(output_dir_);
        LOG_INFO("Output directory: " + output_dir_);
    } catch (const std::exception& e) {
        LOG_ERROR("Failed to create output directory: " + std::string(e.what()));
        return false;
    }

    // Check if directory is writable
    if (access(output_dir_.c_str(), W_OK) != 0) {
        LOG_ERROR("Output directory not writable: " + output_dir_);
        return false;
    }

    // 设置 FFmpeg 日志回调：过滤已知刷屏信息，避免 I/O 开销拖慢实时编码
    av_log_set_level(AV_LOG_WARNING);
    av_log_set_callback(ffmpeg_log_callback);
    LOG_INFO("FFmpeg logging configured: level=WARNING, suppressing known spam (mjpeg APP fields, swscale deprecated pixfmt)");

    // Check for available hardware codecs
    const AVCodec* hevc_encoder = avcodec_find_encoder_by_name("hevc_rkmpp");
    const AVCodec* mjpeg_decoder = avcodec_find_decoder_by_name("mjpeg_rkmpp");

    if (hevc_encoder) {
        LOG_INFO("Found hevc_rkmpp hardware encoder");
    } else {
        LOG_WARN("hevc_rkmpp not found, will fall back to libx265");
    }

    if (mjpeg_decoder) {
        LOG_INFO("Found mjpeg_rkmpp hardware decoder");
    } else {
        LOG_WARN("mjpeg_rkmpp not found, will fall back to mjpeg software decoder");
    }

#if USE_RGA
    LOG_INFO("RGA enabled: hardware crop/convert will be used when possible");
    LOG_INFO("RGA rotate180 usage flag: " + std::to_string(kRgaRotate180Usage));
    if (env_flag_enabled("CYBERCAP_DISABLE_RGA")) {
        g_rga_available = false;
        LOG_WARN("CYBERCAP_DISABLE_RGA=1: disabling RGA fast path, forcing sws_scale");
    }
#else
    LOG_INFO("RGA not enabled: using sws_scale for crop/convert");
#endif

    // Initialize timestamp extractor for embedded timestamp extraction
    timestamp_extractor_ = std::make_unique<TimestampExtractor>();
    if (!timestamp_extractor_->init()) {
        LOG_ERROR("Failed to initialize timestamp extractor");
        return false;
    }
    LOG_INFO("Timestamp extractor initialized");

    LOG_INFO("Video encoder initialized successfully");
    LOG_INFO("Codec: HEVC (H.265) via FFmpeg rkmpp");
    LOG_INFO("Container: MCAP (H.265 + IMU, video=foxglove.CompressedVideo protobuf)");
    LOG_INFO("Pipeline: MJPEG -> YUV (FFmpeg decode) -> Extract TS+IMU -> Crop/Convert -> HEVC (FFmpeg encode) -> Protobuf -> MCAP");

    return true;
}

void VideoEncoder::set_audio_config(const AudioConfig& cfg) {
    audio_config_ = cfg;
    audio_configured_ = true;
    if (audio_config_.max_queue_chunks > 0) {
        audio_max_queue_chunks_ = static_cast<size_t>(audio_config_.max_queue_chunks);
    }
    if (!audio_config_.format.empty()) {
        std::string fmt = audio_config_.format;
        std::transform(fmt.begin(), fmt.end(), fmt.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        audio_config_.format = fmt;
    }
}

void VideoEncoder::set_synchronization_config(const SynchronizationConfig& cfg) {
    sync_cfg_ = cfg;
}

bool VideoEncoder::start_encoding(const std::string& session_id, const std::vector<CameraConfig>& cameras,
                                  const McapFileMetadata* file_metadata) {
    current_session_id_ = session_id;
    current_output_file_ = generate_output_filename(session_id) + ".mcap";
    frame_count_.store(0, std::memory_order_relaxed);
    bytes_written_.store(0, std::memory_order_relaxed);
    dropped_frames_.store(0, std::memory_order_relaxed);
    dropped_bytes_.store(0, std::memory_order_relaxed);
    audio_sequence_.store(0, std::memory_order_relaxed);
    audio_dropped_chunks_.store(0, std::memory_order_relaxed);
    file_metadata_valid_ = false;
    file_metadata_ = McapFileMetadata{};
    if (file_metadata && !file_metadata->kv.empty()) {
        file_metadata_ = *file_metadata;
        file_metadata_valid_ = true;
    }
    {
        std::lock_guard<std::mutex> lock(audio_mutex_);
        audio_queue_.clear();
    }
    camera_tracks_.clear();

    // Count enabled cameras BEFORE initializing tracks
    enabled_camera_count_ = 0;
    int total_input_fps = 0;
    std::vector<int> enabled_camera_ids;
    for (const auto& cam : cameras) {
        if (cam.enabled) {
            enabled_camera_count_++;
            enabled_camera_ids.push_back(cam.id);
            if (cam.framerate > 0) {
                total_input_fps += cam.framerate;
            }
        }
    }

    // 为编码输入队列设置上限，避免编码跟不上时 RAM 无界增长。
    // 目标：按“总输入 FPS × 2 秒”保留少量缓冲。
    if (total_input_fps <= 0) {
        // 配置缺失时的兜底。
        total_input_fps = std::max(30, enabled_camera_count_ * 30);
    }
    max_queue_frames_ = std::max<size_t>(60, static_cast<size_t>(total_input_fps * 2));

    LOG_INFO("Started encoding session: " + session_id);
    LOG_INFO("Output MCAP file: " + current_output_file_);
    LOG_INFO("Camera count: " + std::to_string(enabled_camera_count_) +
             " (mjpeg_hw_decode_policy=" + mjpeg_hw_decode_policy_ + ")");
    LOG_INFO("编码输入队列上限: " + std::to_string(max_queue_frames_) +
             " 帧（约 2 秒缓冲，输入 " + std::to_string(total_input_fps) + " fps）");

    // Initialize MCAP writer
    if (!initialize_mcap()) {
        LOG_ERROR("Failed to initialize MCAP writer");
        return false;
    }

    // Timebase: epochize V4L2 timestamps for MCAP/Foxglove (avoid 1970 when driver uses CLOCK_MONOTONIC).
    if (env_flag_enabled("CYBERCAP_MCAP_DISABLE_EPOCHIZE")) {
        mcap_time_.disable();
        LOG_WARN("CYBERCAP_MCAP_DISABLE_EPOCHIZE=1: using raw V4L2 timestamps in MCAP (Foxglove timeline may show 1970)");
    } else {
        if (!mcap_time_.initialize()) {
            mcap_time_.disable();
            LOG_WARN("Failed to init McapTimestampConverter; using raw V4L2 timestamps in MCAP (Foxglove timeline may show 1970)");
        } else {
            LOG_INFO("MCAP timebase: offset_ns=" + std::to_string(mcap_time_.offset_ns()) +
                     " (realtime_ns=" + std::to_string(mcap_time_.realtime_at_start_ns()) +
                     ", monotonic_ns=" + std::to_string(mcap_time_.monotonic_at_start_ns()) + ")");
            if (!mcap_time_.realtime_valid()) {
                LOG_WARN("CLOCK_REALTIME seems unset (realtime_ns=" + std::to_string(mcap_time_.realtime_at_start_ns()) +
                         "); Foxglove may still show 1970. Consider enabling RTC/NTP before recording.");
            }
        }
    }

    // publishTime policy: keep logTime stable; optionally store embedded time in publishTime for offline alignment.
    use_embedded_publish_time_ = !env_flag_enabled("CYBERCAP_MCAP_DISABLE_EMBEDDED_PUBLISH_TIME");
    embedded_publish_time_anchored_ = env_flag_enabled("CYBERCAP_MCAP_EMBEDDED_PUBLISH_TIME_ANCHORED");
    if (!use_embedded_publish_time_) {
        LOG_WARN("CYBERCAP_MCAP_DISABLE_EMBEDDED_PUBLISH_TIME=1: keeping MCAP publishTime == logTime "
                 "(embedded time is still available in timestamp_map)");
    } else if (embedded_publish_time_anchored_) {
        LOG_INFO("MCAP publishTime: using embedded timestamps ANCHORED to logTime (epoch-ish ns)");
    } else {
        LOG_INFO("MCAP publishTime: using RAW embedded timestamps (ns, not Unix epoch)");
    }

    // First-frame publishTime alignment (cam0 as master). Only meaningful in tight mode.
    bool publish_align_enabled = sync_cfg_.enabled && (sync_cfg_.mode == SYNC_MODE_TIGHT);
    if (sync_cfg_.enabled && sync_cfg_.mode != SYNC_MODE_TIGHT) {
        LOG_WARN("PublishTime align requested but sync mode is not 'tight'; bypassing alignment");
        publish_align_enabled = false;
    }
    if (publish_align_enabled && sync_cfg_.tolerance_ms <= 0) {
        LOG_WARN("PublishTime align requested but tolerance_ms <= 0; bypassing alignment");
        publish_align_enabled = false;
    }
    if (publish_align_enabled && embedded_publish_time_anchored_) {
        LOG_WARN("PublishTime align disabled: embedded publishTime is anchored per-camera "
                 "(CYBERCAP_MCAP_EMBEDDED_PUBLISH_TIME_ANCHORED=1)");
        publish_align_enabled = false;
    }
    const uint64_t publish_align_tolerance_us =
        (sync_cfg_.tolerance_ms > 0) ? static_cast<uint64_t>(sync_cfg_.tolerance_ms) * 1000ULL : 0ULL;
    int publish_align_timeout_ms = env_int("CYBERCAP_SYNC_FIRST_FRAME_TIMEOUT_MS", 3000);
    if (publish_align_timeout_ms < 0) {
        publish_align_timeout_ms = 0;
    }
    publish_align_.reset(enabled_camera_ids,
                         /*master_id=*/0,
                         publish_align_tolerance_us,
                         static_cast<uint64_t>(publish_align_timeout_ms),
                         publish_align_enabled,
                         sync_cfg_.log_sync_stats);

    // Start audio writer thread after MCAP timebase is initialized.
    start_audio_worker();

    // Store camera topics and initialize ALL camera tracks
    const bool disable_crop =
        env_flag_enabled("CYBERCAP_DISABLE_CROP") || env_flag_enabled("CYBERCAP_SKIP_CROP") ||
        env_flag_enabled("CYBERCAP_SKIP_CROP_CONVERT");
    if (disable_crop) {
        LOG_WARN("CYBERCAP_DISABLE_CROP=1: disabling embedded-strip crop; encoder output keeps full input width");
    }
    const std::string rotate_policy = normalize_policy_token(crop_rotate_180_policy_);
    const bool rotate_policy_off =
        rotate_policy.empty() ||
        rotate_policy == "off" || rotate_policy == "false" || rotate_policy == "0" ||
        rotate_policy == "none" || rotate_policy == "disable" || rotate_policy == "disabled";
    const bool rotate_policy_all =
        rotate_policy == "all" || rotate_policy == "on" || rotate_policy == "true" || rotate_policy == "1";
    int rotate_policy_camera_id = -1;
    const bool rotate_policy_single = parse_policy_camera_id(rotate_policy, &rotate_policy_camera_id);
    if (!rotate_policy_off && !rotate_policy_all && !rotate_policy_single) {
        LOG_WARN("Invalid crop_rotate_180_policy='" + crop_rotate_180_policy_ +
                 "', fallback to off");
    } else if (rotate_policy_all) {
        LOG_INFO("Crop rotate 180 enabled for all cameras");
    } else if (rotate_policy_single) {
        LOG_INFO("Crop rotate 180 enabled for camera " + std::to_string(rotate_policy_camera_id));
    }
    for (const auto& cam : cameras) {
        if (!cam.enabled) continue;

        // Store camera topic for MCAP channel creation
        camera_topics_[cam.id] = cam.topic;

        // Calculate cropped dimensions for encoder output (embedded timestamp data will be cropped).
        // NOTE: decoder must still use the original input dimensions (cam.width/cam.height).
        int encode_width = cam.width;
        int encode_height = cam.height;

        if (!disable_crop && timestamp_extractor_) {
            uint32_t target_width = TimestampExtractor::get_target_width(cam.width);
            if (target_width != (uint32_t)cam.width) {
                LOG_INFO("Camera " + std::to_string(cam.id) + " will be cropped from " +
                         std::to_string(cam.width) + "x" + std::to_string(cam.height) + " to " +
                         std::to_string(target_width) + "x" + std::to_string(cam.height));
                encode_width = target_width;
            }
        }

        const bool rotate_after_crop_180 =
            !disable_crop && should_rotate_after_crop_for_camera(crop_rotate_180_policy_, cam.id);

        if (!initialize_camera_track(cam.id,
                                     cam.width, cam.height,
                                     encode_width, encode_height,
                                     cam.framerate, cam.bitrate_mbps,
                                     rotate_after_crop_180)) {
            LOG_ERROR("Failed to initialize camera " + std::to_string(cam.id) + " track");
            // Continue with other cameras
        }
    }

    std::string audio_note;
    if (audio_configured_ && audio_config_.enabled) {
        audio_note = " + 1 audio channel";
    }
    LOG_INFO("MCAP initialized with " + std::to_string(camera_tracks_.size()) +
             " video channels + 1 IMU channel" + audio_note);

    encoding_ = true;

    // 方案A：按相机并行（per-camera worker）
    for (auto& [camera_id, track] : camera_tracks_) {
        track.worker_thread = std::thread(&VideoEncoder::camera_worker_loop, this, camera_id);
    }
    return true;
}

void VideoEncoder::stop_encoding() {
    if (!encoding_) {
        return;
    }

    LOG_INFO("Stopping encoder...");
    encoding_ = false;

    // 唤醒所有 worker，让其在队列清空后退出。
    for (auto& [camera_id, track] : camera_tracks_) {
        track.queue_cv.notify_all();
    }

    for (auto& [camera_id, track] : camera_tracks_) {
        if (track.worker_thread.joinable()) {
            track.worker_thread.join();
        }
    }

    stop_audio_worker();

    // Finalize all outputs
    finalize_output();

    LOG_INFO("Stopped encoding");
    LOG_INFO("Total frames encoded: " + std::to_string(frame_count_.load(std::memory_order_relaxed)));
}

bool VideoEncoder::sync_output_file() {
    if (current_output_file_.empty()) {
        LOG_WARN("sync_output_file skipped: current output file is empty");
        return false;
    }

    std::filesystem::path output_path(current_output_file_);
    std::error_code ec;
    if (!std::filesystem::exists(output_path, ec)) {
        const std::string reason = ec ? ec.message() : "file not found";
        LOG_WARN("sync_output_file skipped: " + current_output_file_ + " (" + reason + ")");
        return false;
    }

    const auto sync_start = std::chrono::steady_clock::now();
    bool file_synced = false;
    bool dir_synced = false;

    int file_flags = O_RDONLY;
#ifdef O_CLOEXEC
    file_flags |= O_CLOEXEC;
#endif
    const int file_fd = ::open(current_output_file_.c_str(), file_flags);
    if (file_fd < 0) {
        LOG_ERROR("Failed to open MCAP for fsync: " + current_output_file_ +
                  " errno=" + std::to_string(errno) + " (" + std::strerror(errno) + ")");
    } else {
        if (::fsync(file_fd) == 0) {
            file_synced = true;
        } else {
            LOG_ERROR("fsync(MCAP) failed: " + current_output_file_ +
                      " errno=" + std::to_string(errno) + " (" + std::strerror(errno) + ")");
        }
        ::close(file_fd);
    }

    std::filesystem::path parent = output_path.parent_path();
    if (parent.empty()) {
        parent = ".";
    }
    const std::string parent_dir = parent.string();

    int dir_flags = O_RDONLY;
#ifdef O_CLOEXEC
    dir_flags |= O_CLOEXEC;
#endif
#ifdef O_DIRECTORY
    dir_flags |= O_DIRECTORY;
#endif

    const int dir_fd = ::open(parent_dir.c_str(), dir_flags);
    if (dir_fd < 0) {
        LOG_ERROR("Failed to open output directory for fsync: " + parent_dir +
                  " errno=" + std::to_string(errno) + " (" + std::strerror(errno) + ")");
    } else {
        if (::fsync(dir_fd) == 0) {
            dir_synced = true;
        } else {
            LOG_ERROR("fsync(directory) failed: " + parent_dir +
                      " errno=" + std::to_string(errno) + " (" + std::strerror(errno) + ")");
        }
        ::close(dir_fd);
    }

    const auto sync_elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - sync_start).count();

    if (file_synced && dir_synced) {
        LOG_INFO("MCAP persisted: file+dir fsync completed in " + std::to_string(sync_elapsed_ms) +
                 "ms path=" + current_output_file_);
        return true;
    }

    LOG_WARN("MCAP persist incomplete: file_sync=" + std::string(file_synced ? "ok" : "fail") +
             " dir_sync=" + std::string(dir_synced ? "ok" : "fail") +
             " elapsed=" + std::to_string(sync_elapsed_ms) + "ms path=" + current_output_file_);
    return false;
}

void VideoEncoder::encode_frame(const CameraFrame& frame) {
    // 约定：CameraFrame::data 在 CameraCapture 里通过 new[] 分配，
    // 必须由编码管线负责释放（编码完成后释放；或在丢帧/拒收时立即释放）。
    if (!encoding_) {
        if (frame.data) {
            delete[] frame.data;
        }
        return;
    }

    auto it = camera_tracks_.find(frame.camera_id);
    if (it == camera_tracks_.end()) {
        LOG_WARN("No track for camera " + std::to_string(frame.camera_id) + ", dropping frame");
        if (frame.data) {
            delete[] frame.data;
        }
        dropped_frames_.fetch_add(1, std::memory_order_relaxed);
        dropped_bytes_.fetch_add(frame.data_size, std::memory_order_relaxed);
        return;
    }

    auto& track = it->second;
    {
        std::lock_guard<std::mutex> lock(track.queue_mutex);

        const size_t limit = (track.max_queue_frames > 0) ? track.max_queue_frames : max_queue_frames_;
        while (track.frame_queue.size() >= limit) {
            CameraFrame old = track.frame_queue.front();
            track.frame_queue.pop_front();
            if (old.data) {
                dropped_bytes_.fetch_add(old.data_size, std::memory_order_relaxed);
                delete[] old.data;
                old.data = nullptr;
            }
            dropped_frames_.fetch_add(1, std::memory_order_relaxed);
        }

        track.frame_queue.push_back(frame);
    }

    track.queue_cv.notify_one();
}

void VideoEncoder::camera_worker_loop(int camera_id) {
    auto it = camera_tracks_.find(camera_id);
    if (it == camera_tracks_.end()) {
        return;
    }
    auto& track = it->second;

    LOG_INFO("Camera " + std::to_string(camera_id) + " encoder worker started");

    uint64_t last_log_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    uint64_t last_log_frame_count = 0;
    uint64_t last_log_bytes = bytes_written_.load(std::memory_order_relaxed);
    uint64_t last_log_dropped_frames = dropped_frames_.load(std::memory_order_relaxed);
    uint64_t last_log_dropped_bytes = dropped_bytes_.load(std::memory_order_relaxed);
    uint64_t last_suppressed_mjpeg = 0;
    uint64_t last_suppressed_swscale = 0;
    uint64_t last_stat_decode_us = 0;
    uint64_t last_stat_hwdownload_us = 0;
    uint64_t last_stat_hwdecode_frames = 0;
    uint64_t last_stat_swdecode_frames = 0;
    uint64_t last_stat_ts_us = 0;
    uint64_t last_stat_convert_us = 0;
    uint64_t last_stat_encode_us = 0;
    uint64_t last_stat_drain_us = 0;
    uint64_t last_stat_mcap_write_us = 0;
    uint64_t last_stat_convert_frames = 0;
    uint64_t last_stat_rga_ok_frames = 0;
    uint64_t last_stat_rga_fallback_frames = 0;
    uint64_t last_stat_rga_pack_frames = 0;
    uint64_t last_stat_rga_pack_us = 0;
    uint64_t last_stat_rga_lock_wait_us = 0;
    uint64_t last_stat_rga_exec_us = 0;
    uint64_t last_stat_rga_fallback_unsupported_format = 0;
    uint64_t last_stat_rga_fallback_dst_planar = 0;
    uint64_t last_stat_rga_fallback_src_pack_failed = 0;
    uint64_t last_stat_rga_fallback_wrapbuffer_failed = 0;
    uint64_t last_stat_rga_fallback_improcess_failed = 0;
    uint64_t last_stat_rga_fallback_other = 0;

    while (true) {
        CameraFrame frame;
        {
            std::unique_lock<std::mutex> lock(track.queue_mutex);
            track.queue_cv.wait(lock, [&track, this] {
                return !track.frame_queue.empty() || !encoding_.load(std::memory_order_relaxed);
            });

            if (!encoding_.load(std::memory_order_relaxed) && track.frame_queue.empty()) {
                break;
            }

            frame = track.frame_queue.front();
            track.frame_queue.pop_front();
        }

        if (!process_and_write_frame(frame)) {
            LOG_ERROR("Failed to process/write frame for camera " + std::to_string(camera_id));
            continue;
        }

        frame_count_.fetch_add(1, std::memory_order_relaxed);
        track.input_frame_count++;

        // Log performance metrics every 30 frames (~1 second at 30fps)
        if (track.input_frame_count % 30 == 0) {
            auto now = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count();
            auto elapsed_ms = now - last_log_time;
            auto frames_encoded = track.input_frame_count - last_log_frame_count;
            auto bytes_now = bytes_written_.load(std::memory_order_relaxed);
            auto bytes_written = bytes_now - last_log_bytes;

            size_t queue_depth = 0;
            {
                std::lock_guard<std::mutex> qlock(track.queue_mutex);
                queue_depth = track.frame_queue.size();
            }

            if (elapsed_ms > 0) {
                double fps = (frames_encoded * 1000.0) / elapsed_ms;
                double bitrate_mbps = (bytes_written * 8.0) / (elapsed_ms / 1000.0) / 1000000.0;

                std::stringstream fps_str, bitrate_str;
                fps_str << std::fixed << std::setprecision(1) << fps;
                bitrate_str << std::fixed << std::setprecision(2) << bitrate_mbps;

                LOG_INFO("Camera " + std::to_string(camera_id) + " Encoding: " +
                         std::to_string(track.input_frame_count) + " frames | " +
                         "fps=" + fps_str.str() +
                         ", queue=" + std::to_string(queue_depth) +
                         ", bitrate=" + bitrate_str.str() + " Mbps (" +
                         std::to_string(bytes_written) + " bytes)");

                // 分段耗时（便于定位 decode/convert/encode/write 哪一段是瓶颈）
                if (frames_encoded > 0) {
                    const uint64_t decode_us = track.stat_decode_us - last_stat_decode_us;
                    const uint64_t hwdownload_us = track.stat_hwdownload_us - last_stat_hwdownload_us;
                    const uint64_t hwdecode_frames = track.stat_hwdecode_frames - last_stat_hwdecode_frames;
                    const uint64_t swdecode_frames = track.stat_swdecode_frames - last_stat_swdecode_frames;
                    const uint64_t ts_us = track.stat_ts_us - last_stat_ts_us;
                    const uint64_t convert_us = track.stat_convert_us - last_stat_convert_us;
                    const uint64_t encode_us = track.stat_encode_us - last_stat_encode_us;
                    const uint64_t drain_us = track.stat_drain_us - last_stat_drain_us;
                    const uint64_t write_us = track.stat_mcap_write_us - last_stat_mcap_write_us;

                    const double inv = 1.0 / static_cast<double>(frames_encoded);
                    auto fmt_ms = [](uint64_t us, double inv_frames) {
                        std::stringstream ss;
                        ss << std::fixed << std::setprecision(2) << (static_cast<double>(us) * inv_frames / 1000.0);
                        return ss.str();
                    };
                    LOG_INFO("Camera " + std::to_string(camera_id) +
                             " Stage avg (ms/frame): decode=" + fmt_ms(decode_us, inv) +
                             ", hwdownload=" + fmt_ms(hwdownload_us, inv) +
                             " (hw=" + std::to_string(hwdecode_frames) +
                             ", sw=" + std::to_string(swdecode_frames) + ")" +
                             ", ts=" + fmt_ms(ts_us, inv) +
                             ", convert=" + fmt_ms(convert_us, inv) +
                             ", enc_send=" + fmt_ms(encode_us, inv) +
                             ", drain=" + fmt_ms(drain_us, inv) +
                             ", mcap_write=" + fmt_ms(write_us, inv));

                    // RGA 使用统计：确认 convert 阶段是否稳定走硬件路径（以及回退原因）。
                    const uint64_t convert_frames = track.stat_convert_frames - last_stat_convert_frames;
                    const uint64_t rga_ok_frames = track.stat_rga_ok_frames - last_stat_rga_ok_frames;
                    const uint64_t rga_fallback_frames = track.stat_rga_fallback_frames - last_stat_rga_fallback_frames;
                    if (convert_frames > 0) {
                        const uint64_t sws_frames = (convert_frames > rga_ok_frames) ? (convert_frames - rga_ok_frames) : 0;
                        std::stringstream ratio_ss;
                        ratio_ss << std::fixed << std::setprecision(1)
                                 << (static_cast<double>(rga_ok_frames) * 100.0 / static_cast<double>(convert_frames));
                        LOG_INFO("Camera " + std::to_string(camera_id) +
                                 " RGA usage: convert_frames=" + std::to_string(convert_frames) +
                                 ", rga_ok=" + std::to_string(rga_ok_frames) +
                                 ", sws=" + std::to_string(sws_frames) +
                                 ", rga_fallback=" + std::to_string(rga_fallback_frames) +
                                 ", ok_ratio=" + ratio_ss.str() + "%");

                        if (rga_fallback_frames > 0) {
                            const uint64_t fb_unsupported =
                                track.stat_rga_fallback_unsupported_format - last_stat_rga_fallback_unsupported_format;
                            const uint64_t fb_dst_planar =
                                track.stat_rga_fallback_dst_planar - last_stat_rga_fallback_dst_planar;
                            const uint64_t fb_pack =
                                track.stat_rga_fallback_src_pack_failed - last_stat_rga_fallback_src_pack_failed;
                            const uint64_t fb_wrap =
                                track.stat_rga_fallback_wrapbuffer_failed - last_stat_rga_fallback_wrapbuffer_failed;
                            const uint64_t fb_improcess =
                                track.stat_rga_fallback_improcess_failed - last_stat_rga_fallback_improcess_failed;
                            const uint64_t fb_other =
                                track.stat_rga_fallback_other - last_stat_rga_fallback_other;
                            LOG_INFO("Camera " + std::to_string(camera_id) +
                                     " RGA fallback reasons: unsupported=" + std::to_string(fb_unsupported) +
                                     ", dst_planar=" + std::to_string(fb_dst_planar) +
                                     ", pack_fail=" + std::to_string(fb_pack) +
                                     ", wrap_fail=" + std::to_string(fb_wrap) +
                                     ", improcess_fail=" + std::to_string(fb_improcess) +
                                     ", other=" + std::to_string(fb_other));
                        }

                        // convert 拆分（只统计 RGA 路径上的 pack / mutex wait / exec）
                        const uint64_t rga_frames = rga_ok_frames + rga_fallback_frames;
                        const uint64_t pack_frames = track.stat_rga_pack_frames - last_stat_rga_pack_frames;
                        const uint64_t pack_us_bd = track.stat_rga_pack_us - last_stat_rga_pack_us;
                        const uint64_t lock_wait_us_bd = track.stat_rga_lock_wait_us - last_stat_rga_lock_wait_us;
                        const uint64_t exec_us_bd = track.stat_rga_exec_us - last_stat_rga_exec_us;
                        if (rga_frames > 0) {
                            const double inv_rga = 1.0 / static_cast<double>(rga_frames);
                            const double inv_pack = (pack_frames > 0)
                                                        ? (1.0 / static_cast<double>(pack_frames))
                                                        : 0.0;
                            std::stringstream pack_ratio_ss;
                            pack_ratio_ss << std::fixed << std::setprecision(1)
                                          << (static_cast<double>(pack_frames) * 100.0 / static_cast<double>(rga_frames));
                            const std::string pack_ms_per_rga = fmt_ms(pack_us_bd, inv_rga);
                            const std::string pack_ms_per_packed = (pack_frames > 0) ? fmt_ms(pack_us_bd, inv_pack) : "0.00";

                            LOG_INFO("Camera " + std::to_string(camera_id) +
                                     " RGA breakdown avg (ms/frame): pack=" + pack_ms_per_rga +
                                     " (packed=" + std::to_string(pack_frames) + "/" + std::to_string(rga_frames) +
                                     ", ratio=" + pack_ratio_ss.str() + "%, pack_if_used=" + pack_ms_per_packed +
                                     "), lock_wait=" + fmt_ms(lock_wait_us_bd, inv_rga) +
                                     ", exec=" + fmt_ms(exec_us_bd, inv_rga));
                        }
                    }

                    last_stat_decode_us = track.stat_decode_us;
                    last_stat_hwdownload_us = track.stat_hwdownload_us;
                    last_stat_hwdecode_frames = track.stat_hwdecode_frames;
                    last_stat_swdecode_frames = track.stat_swdecode_frames;
                    last_stat_ts_us = track.stat_ts_us;
                    last_stat_convert_us = track.stat_convert_us;
                    last_stat_encode_us = track.stat_encode_us;
                    last_stat_drain_us = track.stat_drain_us;
                    last_stat_mcap_write_us = track.stat_mcap_write_us;
                    last_stat_convert_frames = track.stat_convert_frames;
                    last_stat_rga_ok_frames = track.stat_rga_ok_frames;
                    last_stat_rga_fallback_frames = track.stat_rga_fallback_frames;
                    last_stat_rga_pack_frames = track.stat_rga_pack_frames;
                    last_stat_rga_pack_us = track.stat_rga_pack_us;
                    last_stat_rga_lock_wait_us = track.stat_rga_lock_wait_us;
                    last_stat_rga_exec_us = track.stat_rga_exec_us;
                    last_stat_rga_fallback_unsupported_format = track.stat_rga_fallback_unsupported_format;
                    last_stat_rga_fallback_dst_planar = track.stat_rga_fallback_dst_planar;
                    last_stat_rga_fallback_src_pack_failed = track.stat_rga_fallback_src_pack_failed;
                    last_stat_rga_fallback_wrapbuffer_failed = track.stat_rga_fallback_wrapbuffer_failed;
                    last_stat_rga_fallback_improcess_failed = track.stat_rga_fallback_improcess_failed;
                    last_stat_rga_fallback_other = track.stat_rga_fallback_other;
                }

                // 仅做统计输出（已在 FFmpeg log callback 中过滤刷屏信息）
                // 多线程下避免重复刷日志：只让 camera_id=0 打印统计。
                if (camera_id == 0) {
                    const uint64_t mjpeg_now =
                        g_ffmpeg_suppressed_mjpeg_app_fields.load(std::memory_order_relaxed);
                    const uint64_t swscale_now =
                        g_ffmpeg_suppressed_swscale_deprecated_pixfmt.load(std::memory_order_relaxed);
                    const uint64_t mjpeg_diff = mjpeg_now - last_suppressed_mjpeg;
                    const uint64_t swscale_diff = swscale_now - last_suppressed_swscale;
                    if (mjpeg_diff || swscale_diff) {
                        LOG_INFO("FFmpeg warnings suppressed: mjpeg_app_fields=" + std::to_string(mjpeg_diff) +
                                 ", swscale_deprecated_pixfmt=" + std::to_string(swscale_diff));
                        last_suppressed_mjpeg = mjpeg_now;
                        last_suppressed_swscale = swscale_now;
                    }
                }

                // Warn if encoding is too slow (<25fps at 30fps target)
                if (fps < 25.0) {
                    LOG_WARN("Camera " + std::to_string(camera_id) + " encoding below target (" +
                             fps_str.str() + " fps < 30 fps target) - pipeline bottleneck detected");
                }

                // Report dropped frames/bytes diff (全局)
                const uint64_t dropped_frames_now = dropped_frames_.load(std::memory_order_relaxed);
                const uint64_t dropped_bytes_now = dropped_bytes_.load(std::memory_order_relaxed);
                const uint64_t dropped_frames_diff = dropped_frames_now - last_log_dropped_frames;
                const uint64_t dropped_bytes_diff = dropped_bytes_now - last_log_dropped_bytes;
                if (dropped_frames_diff > 0) {
                    LOG_WARN("编码输入队列溢出：本周期丢弃 " + std::to_string(dropped_frames_diff) +
                             " 帧（" + std::to_string(dropped_bytes_diff) +
                             " bytes），累计丢弃=" + std::to_string(dropped_frames_now));
                    last_log_dropped_frames = dropped_frames_now;
                    last_log_dropped_bytes = dropped_bytes_now;
                }

                last_log_time = now;
                last_log_frame_count = track.input_frame_count;
                last_log_bytes = bytes_now;
            }
        }
    }

    LOG_INFO("Camera " + std::to_string(camera_id) + " encoder worker finished");
}

std::string VideoEncoder::generate_output_filename(const std::string& session_id) {
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << output_dir_ << "/device_" << session_id << "_"
       << std::put_time(std::localtime(&time_t), "%Y%m%d_%H%M%S");
    return ss.str();
}

bool VideoEncoder::initialize_mcap() {
    mcap_writer_ = std::make_unique<mcap::McapWriter>();
    
    mcap::McapWriterOptions options("");
    // H.265 本身已经压缩，Zstd 往往收益极小但会白耗 CPU（尤其是多路 30fps 场景）。
    // 方案A：默认禁用 MCAP chunk 压缩，以换取吞吐。
    options.compression = mcap::Compression::None;
    // Smaller chunks flush to disk more frequently, so the MCAP file grows during recording
    // (and crash recovery loses less data if the process is killed).
    options.chunkSize = 256 * 1024;  // 256KB chunks
    
    auto status = mcap_writer_->open(current_output_file_, options);
    if (!status.ok()) {
        LOG_ERROR("Failed to open MCAP file: " + current_output_file_ + " - " + status.message);
        return false;
    }

    if (file_metadata_valid_) {
        mcap::Metadata meta;
        meta.name = file_metadata_.name.empty() ? "cybercap.custom" : file_metadata_.name;
        meta.metadata = file_metadata_.kv;
        std::lock_guard<std::mutex> lock(mcap_write_mutex_);
        auto meta_status = mcap_writer_->write(meta);
        if (!meta_status.ok()) {
            LOG_ERROR("Failed to write MCAP file metadata: " + meta_status.message);
        } else {
            LOG_INFO("MCAP file metadata written: name=" + meta.name + ", fields=" +
                     std::to_string(meta.metadata.size()));
        }
    }

    // Register IMU schema (standard ROS sensor_msgs/Imu)
    mcap::Schema imu_schema(
        "sensor_msgs/Imu",
        "jsonschema",
        SensorMsgsImu::get_schema()
    );
    mcap_writer_->addSchema(imu_schema);

    // Create IMU channel
    mcap::Channel imu_channel(
        "/imu/front",
        "json",
        imu_schema.id
    );
    mcap_writer_->addChannel(imu_channel);
    imu_channel_id_ = imu_channel.id;

    // Register video schema (Foxglove 官方 Protobuf：messageEncoding=protobuf)
    // Schema.encoding="protobuf" 时，Schema.data 必须是 FileDescriptorSet（二进制）
    // 见：https://mcap.dev/spec/registry#protobuf
    mcap::Schema video_schema(
        "foxglove.CompressedVideo",
        "protobuf",
        FoxgloveCompressedVideo::get_protobuf_descriptor_set()
    );
    mcap_writer_->addSchema(video_schema);
    video_schema_id_ = video_schema.id;

    // Register per-frame timestamp mapping schema (用于后处理对齐：v4l2 timeline <-> embedded/QR timestamp)
    // NOTE: 这是小消息（每帧几十字节），JSON schema 足够且实现简单；视频数据占比远高于该开销。
    mcap::Schema ts_map_schema(
        "cyber_cap.VideoTimestampMap",
        "jsonschema",
        "{"
            "\"type\":\"object\","
            "\"title\":\"cyber_cap.VideoTimestampMap\","
            "\"properties\":{"
                "\"camera_id\":{\"type\":\"integer\"},"
                "\"frame_id\":{\"type\":\"string\"},"
                "\"video_sequence\":{\"type\":\"integer\"},"
                "\"v4l2_timestamp_ns\":{\"type\":\"integer\"},"
                "\"mcap_timestamp_ns\":{\"type\":\"integer\"},"
                "\"embedded_timestamp_us\":{\"type\":\"integer\"},"
                "\"embedded_timestamp_valid\":{\"type\":\"boolean\"}"
            "},"
            "\"required\":["
                "\"camera_id\","
                "\"frame_id\","
                "\"video_sequence\","
                "\"v4l2_timestamp_ns\","
                "\"mcap_timestamp_ns\","
                "\"embedded_timestamp_us\","
                "\"embedded_timestamp_valid\""
            "]"
        "}"
    );
    mcap_writer_->addSchema(ts_map_schema);
    timestamp_map_schema_id_ = ts_map_schema.id;

    if (audio_configured_ && audio_config_.enabled) {
        if (!initialize_audio_channel()) {
            LOG_ERROR("Failed to initialize audio channel");
            return false;
        }
    }

    // Video channels will be added per camera in initialize_camera_track
    LOG_INFO("MCAP writer initialized: " + current_output_file_);
    return true;
}

bool VideoEncoder::initialize_audio_channel() {
    if (!mcap_writer_) {
        return false;
    }
    if (!audio_config_.format.empty() && audio_config_.format != "pcm-s16") {
        LOG_WARN("RawAudio only supports pcm-s16; override format=" + audio_config_.format);
        audio_config_.format = "pcm-s16";
    }

    mcap::Schema audio_schema(
        "foxglove.RawAudio",
        "protobuf",
        FoxgloveRawAudio::get_protobuf_descriptor_set()
    );
    mcap_writer_->addSchema(audio_schema);
    audio_schema_id_ = audio_schema.id;

    mcap::Channel audio_channel(
        "/audio/usb_mic/raw",
        "protobuf",
        audio_schema_id_
    );
    mcap_writer_->addChannel(audio_channel);
    audio_channel_id_ = audio_channel.id;

    LOG_INFO("Audio channel initialized: /audio/usb_mic/raw");
    return true;
}

void VideoEncoder::start_audio_worker() {
    if (!audio_configured_ || !audio_config_.enabled) {
        return;
    }
    if (audio_running_.load(std::memory_order_relaxed)) {
        return;
    }
    if (audio_channel_id_ == 0) {
        LOG_WARN("Audio channel not initialized; audio worker will not start");
        return;
    }
    audio_running_.store(true, std::memory_order_relaxed);
    audio_thread_ = std::thread(&VideoEncoder::audio_worker_loop, this);
}

void VideoEncoder::stop_audio_worker() {
    if (!audio_running_.exchange(false, std::memory_order_relaxed)) {
        return;
    }
    audio_cv_.notify_all();
    if (audio_thread_.joinable()) {
        audio_thread_.join();
    }
    {
        std::lock_guard<std::mutex> lock(audio_mutex_);
        audio_queue_.clear();
    }
}

void VideoEncoder::audio_worker_loop() {
    while (true) {
        AudioChunk chunk;
        {
            std::unique_lock<std::mutex> lock(audio_mutex_);
            audio_cv_.wait(lock, [this]() {
                return !audio_running_.load(std::memory_order_relaxed) || !audio_queue_.empty();
            });
            if (!audio_running_.load(std::memory_order_relaxed) && audio_queue_.empty()) {
                break;
            }
            if (audio_queue_.empty()) {
                continue;
            }
            chunk = std::move(audio_queue_.front());
            audio_queue_.pop_front();
        }

        if (!mcap_writer_ || audio_channel_id_ == 0) {
            continue;
        }

        const uint64_t mcap_ts = mcap_time_.to_epoch_ns_from_monotonic(chunk.monotonic_timestamp_ns);

        FoxgloveRawAudio audio_msg;
        audio_msg.timestamp = mcap_ts;
        audio_msg.data = std::move(chunk.data);
        audio_msg.format = audio_config_.format.empty() ? "pcm-s16" : audio_config_.format;
        audio_msg.sample_rate = chunk.sample_rate;
        audio_msg.number_of_channels = chunk.channels;

        std::string serialized = audio_msg.serialize_protobuf();

        mcap::Message msg;
        msg.channelId = audio_channel_id_;
        msg.sequence = audio_sequence_.fetch_add(1, std::memory_order_relaxed);
        msg.logTime = mcap_ts;
        msg.publishTime = mcap_ts;
        msg.data = reinterpret_cast<const std::byte*>(serialized.data());
        msg.dataSize = serialized.size();

        std::lock_guard<std::mutex> lock(mcap_write_mutex_);
        auto status = mcap_writer_->write(msg);
        if (!status.ok()) {
            LOG_ERROR("Failed to write audio chunk to MCAP: " + status.message);
        }
    }
}

void VideoEncoder::enqueue_audio_chunk(AudioChunk&& chunk) {
    if (!audio_running_.load(std::memory_order_relaxed)) {
        return;
    }
    std::lock_guard<std::mutex> lock(audio_mutex_);
    while (audio_queue_.size() >= audio_max_queue_chunks_) {
        audio_queue_.pop_front();
        audio_dropped_chunks_.fetch_add(1, std::memory_order_relaxed);
    }
    audio_queue_.push_back(std::move(chunk));
    audio_cv_.notify_one();
}

static std::string to_lower_ascii(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

bool VideoEncoder::should_use_hw_mjpeg_decode(int camera_id) const {
    // Debug/compat: force software MJPEG decode regardless of config policy.
    if (env_flag_enabled("CYBERCAP_FORCE_SW_MJPEG_DECODE")) {
        static std::atomic<bool> logged{false};
        if (!logged.exchange(true, std::memory_order_relaxed)) {
            LOG_WARN("CYBERCAP_FORCE_SW_MJPEG_DECODE=1：强制所有相机使用 MJPEG 软解（用于排查硬解相关问题）");
        }
        return false;
    }

    // 兼容旧实验开关：强制所有相机尝试硬解 MJPEG。
    const char* force_hw_env = std::getenv("CYBERCAP_FORCE_HW_MJPEG_DECODE");
    const bool force_hw =
        (force_hw_env != nullptr) && !(force_hw_env[0] == '0' && force_hw_env[1] == '\0');
    if (force_hw) {
        static std::atomic<bool> logged{false};
        if (!logged.exchange(true, std::memory_order_relaxed)) {
            LOG_WARN("CYBERCAP_FORCE_HW_MJPEG_DECODE=1：强制所有相机启用 MJPEG 硬解（实验性，可能受 DMA/CMA buffer pool 限制影响）");
        }
        return true;
    }

    std::string policy = to_lower_ascii(mjpeg_hw_decode_policy_);
    if (policy.empty()) {
        policy = "cam0_only";
    }

    if (policy == "off") {
        return false;
    }
    if (policy == "cam0_only") {
        return camera_id == 0;
    }
    if (policy == "all") {
        return true;
    }
    if (policy == "auto") {
        // 单路：尽量启用；多路：先保守只开 cam0，避免一上来就把 DMA/CMA pool 打爆。
        return (enabled_camera_count_ <= 1) ? true : (camera_id == 0);
    }

    static std::atomic<bool> logged_unknown{false};
    if (!logged_unknown.exchange(true, std::memory_order_relaxed)) {
        LOG_WARN("Unknown mjpeg_hw_decode_policy: " + mjpeg_hw_decode_policy_ + ", fallback to cam0_only");
    }
    return camera_id == 0;
}

static AVPixelFormat get_mjpeg_hw_format(AVCodecContext* ctx, const AVPixelFormat* pix_fmts) {
    auto* track = reinterpret_cast<CyberCap::CameraTrack*>(ctx ? ctx->opaque : nullptr);
    const AVPixelFormat want =
        (track && track->hw_mjpeg_pix_fmt >= 0) ? static_cast<AVPixelFormat>(track->hw_mjpeg_pix_fmt)
                                                : AV_PIX_FMT_NONE;

    for (const AVPixelFormat* p = pix_fmts; p && *p != AV_PIX_FMT_NONE; ++p) {
        if (want != AV_PIX_FMT_NONE && *p == want) {
            return *p;
        }
    }
    return (pix_fmts && *pix_fmts != AV_PIX_FMT_NONE) ? *pix_fmts : AV_PIX_FMT_NONE;
}

AVCodecContext* VideoEncoder::create_decoder_context(CameraTrack& track, int camera_id, int width, int height) {
    track.use_hw_mjpeg_decoder = false;
    track.hw_mjpeg_pix_fmt = -1;

    const bool want_hw = should_use_hw_mjpeg_decode(camera_id);
    if (want_hw) {
        if (width <= 0 || height <= 0) {
            LOG_WARN("Camera " + std::to_string(camera_id) +
                     " invalid MJPEG input size (" + std::to_string(width) + "x" +
                     std::to_string(height) + "), fallback to software MJPEG decoder");
        } else {
        const AVCodec* codec = avcodec_find_decoder_by_name("mjpeg_rkmpp");
        if (!codec) {
            LOG_WARN("Camera " + std::to_string(camera_id) +
                     " mjpeg_rkmpp not found, fallback to software MJPEG decoder");
        } else {
            AVCodecContext* ctx = avcodec_alloc_context3(codec);
            if (!ctx) {
                LOG_ERROR("Camera " + std::to_string(camera_id) +
                          " failed to allocate mjpeg_rkmpp decoder context, fallback to software");
            } else {
                // 关键：对部分 RK 平台的 mjpeg_rkmpp/MPP 而言，width/height 必须在 open2 前设置，
                // 否则在 send_packet 阶段申请输出 buffer 可能失败（例如 "Failed to get buffer for frame: -2"）。
                ctx->width = width;
                ctx->height = height;
                ctx->coded_width = width;
                ctx->coded_height = height;

                // 尝试初始化 hwdevice + get_format（对齐 DataCollectGlass）；失败则仍尝试直接打开 codec。
                AVHWDeviceType hw_type = av_hwdevice_find_type_by_name("rkmpp");
                if (hw_type == AV_HWDEVICE_TYPE_NONE) {
                    hw_type = av_hwdevice_find_type_by_name("drm");
                }

                if (hw_type != AV_HWDEVICE_TYPE_NONE) {
                    AVPixelFormat hw_pix_fmt = AV_PIX_FMT_NONE;
                    for (int i = 0;; ++i) {
                        const AVCodecHWConfig* cfg = avcodec_get_hw_config(codec, i);
                        if (!cfg) {
                            break;
                        }
                        if ((cfg->methods & AV_CODEC_HW_CONFIG_METHOD_HW_DEVICE_CTX) &&
                            cfg->device_type == hw_type) {
                            hw_pix_fmt = cfg->pix_fmt;
                            break;
                        }
                    }
                    if (hw_pix_fmt != AV_PIX_FMT_NONE) {
                        track.hw_mjpeg_pix_fmt = static_cast<int>(hw_pix_fmt);
                        ctx->opaque = &track;
                        ctx->get_format = get_mjpeg_hw_format;
                    }

                    AVBufferRef* hw_device_ctx = nullptr;
                    const int res = av_hwdevice_ctx_create(&hw_device_ctx, hw_type, nullptr, nullptr, 0);
                    if (res >= 0) {
                        ctx->hw_device_ctx = hw_device_ctx;
                    } else {
                        char err_buf[256];
                        av_strerror(res, err_buf, sizeof(err_buf));
                        LOG_WARN("Camera " + std::to_string(camera_id) +
                                 " failed to create HW device context (" +
                                 std::string(av_hwdevice_get_type_name(hw_type)) +
                                 "): " + std::string(err_buf) +
                                 ", trying to open mjpeg_rkmpp without hw_device_ctx");
                    }
                } else {
                    LOG_WARN("Camera " + std::to_string(camera_id) +
                             " hwdevice type 'rkmpp' not available, trying to open mjpeg_rkmpp without hw_device_ctx");
                }

                int ret = avcodec_open2(ctx, codec, nullptr);
                if (ret < 0) {
                    char errbuf[256];
                    av_strerror(ret, errbuf, sizeof(errbuf));
                    LOG_WARN("Camera " + std::to_string(camera_id) +
                             " failed to open mjpeg_rkmpp: " + std::string(errbuf) +
                             ", fallback to software MJPEG decoder");
                    avcodec_free_context(&ctx);
                } else {
                    track.use_hw_mjpeg_decoder = true;
                    LOG_INFO("Camera " + std::to_string(camera_id) +
                             " MJPEG decoder initialized: " + std::string(codec->name) +
                             " (hardware, input=" + std::to_string(width) + "x" + std::to_string(height) + ")");
                    return ctx;
                }
            }
        }
        }
    }

    // Fall back to software decoder (each camera gets its own context)
    const AVCodec* codec = avcodec_find_decoder(AV_CODEC_ID_MJPEG);
    if (!codec) {
        LOG_ERROR("No MJPEG decoder found");
        return nullptr;
    }

    AVCodecContext* ctx = avcodec_alloc_context3(codec);
    if (!ctx) {
        LOG_ERROR("Failed to allocate decoder context");
        return nullptr;
    }

    // Don't set width/height - let decoder auto-detect from MJPEG data
    (void)width;
    (void)height;

    // Let FFmpeg auto-detect optimal thread count for software decoder
    ctx->thread_count = 0;

    int ret = avcodec_open2(ctx, codec, nullptr);
    if (ret < 0) {
        char errbuf[256];
        av_strerror(ret, errbuf, sizeof(errbuf));
        LOG_ERROR("Failed to open MJPEG decoder: " + std::string(errbuf));
        avcodec_free_context(&ctx);
        return nullptr;
    }

    LOG_INFO("Camera " + std::to_string(camera_id) +
             " MJPEG decoder initialized: " + std::string(codec->name) + " (software, " +
             std::to_string(ctx->thread_count) + " threads)");
    return ctx;
}

AVCodecContext* VideoEncoder::create_encoder_context(CameraTrack& track, int width, int height, int fps, int bitrate_mbps) {
    // Try hardware encoder first, fall back to software
    const AVCodec* codec = avcodec_find_encoder_by_name("hevc_rkmpp");
    if (!codec) {
        LOG_WARN("hevc_rkmpp not available, trying libx265");
        codec = avcodec_find_encoder_by_name("libx265");
    }
    if (!codec) {
        LOG_WARN("libx265 not available, using default HEVC encoder");
        codec = avcodec_find_encoder(AV_CODEC_ID_HEVC);
    }

    if (!codec) {
        LOG_ERROR("No HEVC encoder found");
        return nullptr;
    }

    AVCodecContext* ctx = avcodec_alloc_context3(codec);
    if (!ctx) {
        LOG_ERROR("Failed to allocate encoder context");
        return nullptr;
    }

    ctx->width = width;
    ctx->height = height;
    ctx->time_base = {1, fps};
    ctx->framerate = {fps, 1};
    ctx->bit_rate = bitrate_mbps * 1000000LL;
    ctx->gop_size = fps * 2;  // Keyframe every 2 seconds
    ctx->max_b_frames = 0;    // No B-frames for lower latency

    // Default pixel format selection:
    // - hevc_rkmpp (CPU input): NV12
    // - software encoders: YUV420P
    ctx->pix_fmt = (strcmp(codec->name, "hevc_rkmpp") == 0) ? AV_PIX_FMT_NV12 : AV_PIX_FMT_YUV420P;

    // Plan-B (stage2): enable HW input frames for hevc_rkmpp, so the main path can stay HW->HW.
    // This is only attempted when the camera also uses HW MJPEG decode (so we actually have HW input frames).
    track.use_hw_zero_copy = false;
    if (strcmp(codec->name, "hevc_rkmpp") == 0 &&
        track.use_hw_mjpeg_decoder &&
        env_flag_enabled("CYBERCAP_ENABLE_HW_ZERO_COPY")) {
        AVHWDeviceType hw_type = av_hwdevice_find_type_by_name("rkmpp");
        if (hw_type == AV_HWDEVICE_TYPE_NONE) {
            hw_type = av_hwdevice_find_type_by_name("drm");
        }

        if (hw_type != AV_HWDEVICE_TYPE_NONE) {
            // Find the HW pixel format supported by this encoder+device.
            AVPixelFormat hw_pix_fmt = AV_PIX_FMT_NONE;
            for (int i = 0;; ++i) {
                const AVCodecHWConfig* cfg = avcodec_get_hw_config(codec, i);
                if (!cfg) {
                    break;
                }
                if ((cfg->methods & AV_CODEC_HW_CONFIG_METHOD_HW_FRAMES_CTX) &&
                    cfg->device_type == hw_type) {
                    hw_pix_fmt = cfg->pix_fmt;
                    break;
                }
            }

            if (hw_pix_fmt != AV_PIX_FMT_NONE) {
                AVBufferRef* hw_device_ctx = nullptr;
                const int res = av_hwdevice_ctx_create(&hw_device_ctx, hw_type, nullptr, nullptr, 0);
                if (res >= 0 && hw_device_ctx) {
                    ctx->hw_device_ctx = hw_device_ctx;

                    // Allocate a hw_frames_ctx for encoder inputs.
                    AVBufferRef* frames_ref = av_hwframe_ctx_alloc(ctx->hw_device_ctx);
                    if (frames_ref) {
                        auto* frames_ctx = reinterpret_cast<AVHWFramesContext*>(frames_ref->data);
                        frames_ctx->format = hw_pix_fmt;
                        frames_ctx->sw_format = AV_PIX_FMT_NV12;
                        frames_ctx->width = width;
                        frames_ctx->height = height;
                        const int pool = std::max(2, env_int("CYBERCAP_HEVC_HW_POOL", 6));
                        frames_ctx->initial_pool_size = pool;

                        const int init_ret = av_hwframe_ctx_init(frames_ref);
                        if (init_ret >= 0) {
                            ctx->hw_frames_ctx = frames_ref;  // transfer ownership to codec ctx
                            ctx->pix_fmt = hw_pix_fmt;
                            track.use_hw_zero_copy = true;
                            LOG_INFO("Camera " + std::to_string(track.camera_id) +
                                     " Plan-B enabled: hevc_rkmpp HW input frames (" +
                                     std::string(av_hwdevice_get_type_name(hw_type)) +
                                     ", hw_pix_fmt=" + pix_fmt_name_or_unknown(static_cast<int>(hw_pix_fmt)) +
                                     ", sw_format=nv12, pool=" + std::to_string(pool) + ")");
                        } else {
                            av_buffer_unref(&frames_ref);
                            LOG_WARN("Camera " + std::to_string(track.camera_id) +
                                     " Plan-B requested but av_hwframe_ctx_init failed; falling back to CPU input frames");
                        }
                    }
                } else {
                    char errbuf[256];
                    av_strerror(res, errbuf, sizeof(errbuf));
                    LOG_WARN("Camera " + std::to_string(track.camera_id) +
                             " Plan-B requested but failed to create HW device (" +
                             std::string(av_hwdevice_get_type_name(hw_type)) + "): " +
                             std::string(errbuf) + "; falling back to CPU input frames");
                }
            } else {
                LOG_WARN("Camera " + std::to_string(track.camera_id) +
                         " Plan-B requested but encoder has no HW_FRAMES config for device=" +
                         std::string(av_hwdevice_get_type_name(hw_type)) +
                         "; falling back to CPU input frames");
            }
        } else {
            LOG_WARN("Camera " + std::to_string(track.camera_id) +
                     " Plan-B requested but no hwdevice type 'rkmpp'/'drm' available; falling back to CPU input frames");
        }
    }

    // Set encoder-specific options
    if (strcmp(codec->name, "hevc_rkmpp") == 0) {
        // rkmpp-specific options
        // 为 Foxglove/浏览器解码兼容性显式指定 HEVC profile/level/tier（参考 tests/test_mcap_output.cpp）。
        // NV12(8-bit) 通常对应 Main profile，但不同驱动/MPP 版本可能默认值不一致。
        (void)av_opt_set_int(ctx->priv_data, "profile", 1, 0);  // 1=Main
        (void)av_opt_set_int(ctx->priv_data, "level", 51, 0);   // Level 5.1（4K 级别）
        (void)av_opt_set_int(ctx->priv_data, "tier", 0, 0);     // 0=Main tier
        av_opt_set(ctx->priv_data, "rc_mode", "CBR", 0);
    } else if (strcmp(codec->name, "libx265") == 0) {
        // x265-specific options for faster encoding
        av_opt_set(ctx->priv_data, "preset", "fast", 0);
        av_opt_set(ctx->priv_data, "tune", "zerolatency", 0);
        // 关键：让编码器在关键帧内重复输出参数集（VPS/SPS/PPS），避免依赖 GLOBAL_HEADER/extradata 拼接。
        // 参考 tests/test_mcap_output.cpp（已验证可在 Foxglove 播放）。
        av_opt_set(ctx->priv_data, "x265-params", "repeat-headers=1", 0);
    }

    // MCAP 中直接写 H.265 bytestream（期望 AnnexB + start codes），不应设置 GLOBAL_HEADER。
    // 否则参数集可能只出现在 extradata（且格式未必是 AnnexB），会导致 Foxglove 解码失败（见 docs P1-7）。

    int ret = avcodec_open2(ctx, codec, nullptr);
    if (ret < 0) {
        char errbuf[256];
        av_strerror(ret, errbuf, sizeof(errbuf));
        LOG_ERROR("Failed to open encoder: " + std::string(errbuf));
        avcodec_free_context(&ctx);
        return nullptr;
    }

    LOG_INFO("HEVC encoder initialized: " + std::string(codec->name) +
             " (" + std::to_string(width) + "x" + std::to_string(height) +
             " @ " + std::to_string(bitrate_mbps) + " Mbps" +
             (track.use_hw_zero_copy ? ", input=hwframes" : ", input=cpu") + ")");
    return ctx;
}

void VideoEncoder::cleanup_camera_track(CameraTrack& track) {
    // 防御性：释放残留在 per-camera 队列中的帧，避免异常路径下泄漏。
    {
        std::lock_guard<std::mutex> qlock(track.queue_mutex);
        while (!track.frame_queue.empty()) {
            CameraFrame f = track.frame_queue.front();
            track.frame_queue.pop_front();
            if (f.data) {
                delete[] f.data;
                f.data = nullptr;
            }
        }
    }

    if (track.sws_ctx) {
        sws_freeContext(track.sws_ctx);
        track.sws_ctx = nullptr;
    }
    if (track.decode_frame) {
        av_frame_free(&track.decode_frame);
    }
    if (track.hw_decode_frame) {
        av_frame_free(&track.hw_decode_frame);
    }
    if (track.hw_download_frame) {
        av_frame_free(&track.hw_download_frame);
    }
    if (track.hw_embedded_strip_frame) {
        av_frame_free(&track.hw_embedded_strip_frame);
    }
    if (track.hw_encode_cpu_fallback_frame) {
        av_frame_free(&track.hw_encode_cpu_fallback_frame);
    }
    if (track.encode_frame) {
        av_frame_free(&track.encode_frame);
    }
    if (track.hevc_bsf_ctx) {
        av_bsf_free(&track.hevc_bsf_ctx);
        track.hevc_bsf_ctx = nullptr;
    }
    if (track.dump_h265_file) {
        if (track.dump_h265_file->is_open()) {
            track.dump_h265_file->close();
        }
        track.dump_h265_file.reset();
    }
    if (track.decoder_ctx) {
        avcodec_free_context(&track.decoder_ctx);
    }
    if (track.encoder_ctx) {
        avcodec_free_context(&track.encoder_ctx);
    }
}

bool VideoEncoder::initialize_camera_track(int camera_id,
                                           int input_width, int input_height,
                                           int encode_width, int encode_height,
                                           int fps, int bitrate_mbps,
                                           bool rotate_after_crop_180) {
    if (camera_tracks_.find(camera_id) != camera_tracks_.end()) {
        return true;  // Already initialized
    }

    LOG_INFO("Initializing camera " + std::to_string(camera_id) + " track: input " +
             std::to_string(input_width) + "x" + std::to_string(input_height) +
             " -> encode " + std::to_string(encode_width) + "x" + std::to_string(encode_height) +
             " @ " + std::to_string(fps) + "fps, " + std::to_string(bitrate_mbps) + " Mbps (HEVC)");

    // 注意：CameraTrack 包含 mutex/thread，不能 move/copy；因此需要在 map 内原地构造并填充。
    auto it_track = camera_tracks_.try_emplace(camera_id).first;
    auto& track = it_track->second;

    track.camera_id = camera_id;
    track.input_width = input_width;
    track.input_height = input_height;
    track.width = encode_width;
    track.height = encode_height;
    track.framerate = fps;
    track.bitrate_mbps = bitrate_mbps;
    track.frame_count = 0;
    track.next_pts = 0;
    track.pending_timestamps.clear();
    track.last_v4l2_timestamp_ns = 0;
    track.last_mcap_timestamp_ns = 0;
    track.last_embedded_timestamp_us = 0;
    track.last_embedded_timestamp_valid = false;
    track.timestamp_queue_underflow_logged = false;
    track.sws_ctx = nullptr;
    track.decode_frame = nullptr;
    track.hw_decode_frame = nullptr;
    track.hw_download_frame = nullptr;
    track.encode_frame = nullptr;
    track.hw_embedded_strip_frame = nullptr;
    track.hw_encode_cpu_fallback_frame = nullptr;
    track.use_hw_zero_copy = false;
    track.rotate_after_crop_180 = rotate_after_crop_180;
    track.use_hw_mjpeg_decoder = false;
    track.hw_mjpeg_pix_fmt = -1;
    track.hevc_bsf_ctx = nullptr;
    track.hevc_missing_param_sets_logged = false;
    track.sws_src_width = 0;
    track.sws_src_height = 0;
    track.sws_src_format = -1;
    track.sws_dst_width = 0;
    track.sws_dst_height = 0;
    track.sws_dst_format = -1;

    // per-camera 输入队列上限（约 2 秒缓冲）
    const int fps_fallback = (fps > 0) ? fps : 30;
    track.max_queue_frames = std::max<size_t>(30, static_cast<size_t>(fps_fallback * 2));
    track.input_frame_count = 0;
    track.stat_decode_us = 0;
    track.stat_hwdownload_us = 0;
    track.stat_hwdecode_frames = 0;
    track.stat_swdecode_frames = 0;
    track.stat_ts_us = 0;
    track.stat_convert_us = 0;
    track.stat_encode_us = 0;
    track.stat_drain_us = 0;
    track.stat_mcap_write_us = 0;
    track.stat_convert_frames = 0;
    track.stat_rga_ok_frames = 0;
    track.stat_rga_fallback_frames = 0;
    track.stat_rga_pack_frames = 0;
    track.stat_rga_pack_us = 0;
    track.stat_rga_lock_wait_us = 0;
    track.stat_rga_exec_us = 0;
    track.stat_rga_fallback_unsupported_format = 0;
    track.stat_rga_fallback_dst_planar = 0;
    track.stat_rga_fallback_src_pack_failed = 0;
    track.stat_rga_fallback_wrapbuffer_failed = 0;
    track.stat_rga_fallback_improcess_failed = 0;
    track.stat_rga_fallback_other = 0;
    track.rga_fallback_log_count = 0;
    track.dump_h265_file.reset();
    track.dump_h265_bytes = 0;
    track.dump_raw_limit = 0;
    track.dump_raw_count = 0;
    if (env_flag_enabled("CYBERCAP_DUMP_RAW")) {
        const int n = env_int("CYBERCAP_DUMP_RAW_N", 1);
        track.dump_raw_limit = (n > 0) ? static_cast<uint32_t>(n) : 0;
    }
    {
        std::lock_guard<std::mutex> qlock(track.queue_mutex);
        track.frame_queue.clear();
    }

    // Optional raw HEVC dump (AnnexB) for debugging MCAP/extraction issues.
    // Enable: export CYBERCAP_DUMP_H265=1
    if (env_flag_enabled("CYBERCAP_DUMP_H265")) {
        std::string dump_dir = output_dir_;
        if (const char* dir_env = std::getenv("CYBERCAP_DUMP_H265_DIR")) {
            if (dir_env[0] != '\0') {
                dump_dir = dir_env;
            }
        }
        try {
            std::filesystem::create_directories(dump_dir);
        } catch (...) {
            // Best effort: if the directory can't be created, skip dumping.
        }

        const std::string dump_path =
            dump_dir + "/dump_" + current_session_id_ + "_cam" + std::to_string(camera_id) + ".h265";
        auto f = std::make_unique<std::ofstream>(dump_path, std::ios::binary | std::ios::out | std::ios::trunc);
        if (f && f->is_open()) {
            track.dump_h265_file = std::move(f);
            LOG_WARN("Camera " + std::to_string(camera_id) +
                     " raw HEVC dump enabled: " + dump_path + " (CYBERCAP_DUMP_H265=1)");
        } else {
            LOG_WARN("Camera " + std::to_string(camera_id) +
                     " failed to open raw HEVC dump file: " + dump_path);
        }
    }

    // Initialize FFmpeg decoder (MJPEG -> YUV)
    track.decoder_ctx = create_decoder_context(track, camera_id, input_width, input_height);
    if (!track.decoder_ctx) {
        LOG_ERROR("Failed to initialize decoder for camera " + std::to_string(camera_id));
        camera_tracks_.erase(it_track);
        return false;
    }

    // Initialize FFmpeg encoder (YUV -> HEVC)
    track.encoder_ctx = create_encoder_context(track, encode_width, encode_height, fps, bitrate_mbps);
    if (!track.encoder_ctx) {
        LOG_ERROR("Failed to initialize encoder for camera " + std::to_string(camera_id));
        avcodec_free_context(&track.decoder_ctx);
        camera_tracks_.erase(it_track);
        return false;
    }

    // Foxglove 需要 HEVC AnnexB（start codes）且关键帧需携带 VPS/SPS/PPS。
    // hevc_rkmpp 常见输出为 length-prefixed 或参数集在 extradata，因此这里启用 hevc_mp4toannexb 过滤器。
    (void)init_hevc_mp4toannexb_bsf(track);

    // 为解码结果分配 per-track 的 AVFrame。
    track.decode_frame = av_frame_alloc();
    if (!track.decode_frame) {
        LOG_ERROR("Failed to allocate decode frame for camera " + std::to_string(camera_id));
        cleanup_camera_track(track);
        camera_tracks_.erase(it_track);
        return false;
    }

    // 若启用 MJPEG 硬解：额外准备 HW frame（接收硬解输出）与 download frame（CPU 可读）。
    if (track.use_hw_mjpeg_decoder) {
        track.hw_decode_frame = av_frame_alloc();
        if (!track.hw_decode_frame) {
            LOG_ERROR("Failed to allocate hw decode frame for camera " + std::to_string(camera_id));
            cleanup_camera_track(track);
            camera_tracks_.erase(it_track);
            return false;
        }

        track.hw_download_frame = av_frame_alloc();
        if (!track.hw_download_frame) {
            LOG_ERROR("Failed to allocate hw download frame for camera " + std::to_string(camera_id));
            cleanup_camera_track(track);
            camera_tracks_.erase(it_track);
            return false;
        }

        // 预分配 download buffer（优先 NV12）：后续每帧 hwdownload 复用，避免频繁 malloc/free。
        track.hw_download_frame->format = AV_PIX_FMT_NV12;
        // download buffer 是“解码输出”（含嵌入区）的 CPU 帧，因此用 input_*。
        track.hw_download_frame->width = input_width;
        track.hw_download_frame->height = input_height;
        if (av_frame_get_buffer(track.hw_download_frame, 32) < 0) {
            LOG_WARN("Camera " + std::to_string(camera_id) +
                     " failed to pre-allocate hw download buffer (NV12), will allocate lazily on first hwdownload");
            av_frame_unref(track.hw_download_frame);
        }
    }
    
    // Allocate encode frame
    track.encode_frame = av_frame_alloc();
    if (!track.encode_frame) {
        LOG_ERROR("Failed to allocate encode frame for camera " + std::to_string(camera_id));
        cleanup_camera_track(track);
        camera_tracks_.erase(it_track);
        return false;
    }

    // Setup encode frame
    track.encode_frame->format = track.encoder_ctx->pix_fmt;
    track.encode_frame->width = encode_width;
    track.encode_frame->height = encode_height;
    if (track.encoder_ctx->hw_frames_ctx) {
        // HW input frame (DRM/MPP): allocate from encoder's hw_frames_ctx.
        const int hw_ret = av_hwframe_get_buffer(track.encoder_ctx->hw_frames_ctx, track.encode_frame, 0);
        if (hw_ret < 0) {
            LOG_ERROR("Failed to allocate HW encode frame buffer for camera " + std::to_string(camera_id));
            cleanup_camera_track(track);
            camera_tracks_.erase(it_track);
            return false;
        }
    } else {
        // CPU input frame.
        if (av_frame_get_buffer(track.encode_frame, 0) < 0) {
            LOG_ERROR("Failed to allocate encode frame buffer for camera " + std::to_string(camera_id));
            cleanup_camera_track(track);
            camera_tracks_.erase(it_track);
            return false;
        }
    }

    // Plan-B safety net: keep a CPU NV12 buffer so we can still upload+encode if HW->HW RGA fails.
    if (track.use_hw_zero_copy) {
        track.hw_encode_cpu_fallback_frame = av_frame_alloc();
        if (!track.hw_encode_cpu_fallback_frame) {
            LOG_WARN("Camera " + std::to_string(camera_id) +
                     " failed to allocate Plan-B CPU fallback frame; HW->HW failures may drop frames");
        } else {
            track.hw_encode_cpu_fallback_frame->format = AV_PIX_FMT_NV12;
            track.hw_encode_cpu_fallback_frame->width = encode_width;
            track.hw_encode_cpu_fallback_frame->height = encode_height;
            if (av_frame_get_buffer(track.hw_encode_cpu_fallback_frame, 32) < 0) {
                LOG_WARN("Camera " + std::to_string(camera_id) +
                         " failed to allocate Plan-B CPU fallback buffer; HW->HW failures may drop frames");
                av_frame_free(&track.hw_encode_cpu_fallback_frame);
            }
        }
    }

    // Create MCAP channel for this camera using configured topic
    std::string channel_topic;
    auto it = camera_topics_.find(camera_id);
    if (it != camera_topics_.end()) {
        channel_topic = it->second;
    } else {
        // Fallback to default topic name
        channel_topic = "/camera" + std::to_string(camera_id) + "/image_raw/compressed";
        LOG_WARN("No topic configured for camera " + std::to_string(camera_id) + 
                 ", using default: " + channel_topic);
    }
    
    mcap::Channel video_channel(
        channel_topic,
        "protobuf",
        video_schema_id_
    );
    mcap_writer_->addChannel(video_channel);
    track.video_channel_id = video_channel.id;

    // Per-frame timestamp mapping channel (one per camera).
    // Topic design: <video_topic>/timestamp_map
    // Each mapping message has the same `video_sequence` as the corresponding video message,
    // so offline processing can join them 1:1.
    std::string map_topic = channel_topic + "/timestamp_map";
    mcap::Channel ts_map_channel(
        map_topic,
        "json",
        timestamp_map_schema_id_
    );
    mcap_writer_->addChannel(ts_map_channel);
    track.timestamp_map_channel_id = ts_map_channel.id;
    LOG_INFO("Camera " + std::to_string(camera_id) + " track initialized (MCAP channel: " + channel_topic + ")" +
             ", rotate_after_crop_180=" + (track.rotate_after_crop_180 ? std::string("true") : std::string("false")));
    LOG_INFO("Camera " + std::to_string(camera_id) + " timestamp_map initialized (MCAP channel: " + map_topic + ")");

    return true;
}


bool VideoEncoder::process_and_write_frame(CameraFrame& frame) {
    int camera_id = frame.camera_id;
    
    auto it_track = camera_tracks_.find(camera_id);
    if (it_track == camera_tracks_.end()) {
        LOG_WARN("No track for camera " + std::to_string(camera_id) + ", skipping frame");
        if (frame.data) {
            delete[] frame.data;
            frame.data = nullptr;
        }
        return false;
    }

    auto& track = it_track->second;

    // Step 1: Decode MJPEG to YUV
    const auto decode_start = std::chrono::steady_clock::now();
    AVPacket* in_pkt = av_packet_alloc();
    if (!in_pkt) {
        if (frame.data) delete[] frame.data;
        return false;
    }
    
    int ret = av_new_packet(in_pkt, frame.data_size);
    if (ret < 0) {
        av_packet_free(&in_pkt);
        if (frame.data) delete[] frame.data;
        return false;
    }
    memcpy(in_pkt->data, frame.data, frame.data_size);
    
    // Decode (software or mjpeg_rkmpp hardware)
    AVFrame* decoded_frame = nullptr;      // CPU-readable frame (timestamp/convert/encode)
    AVFrame* decoded_hw_frame = nullptr;   // DRM_PRIME HW frame for Plan-B (HW->HW RGA -> HW encode)
    AVFrame* need_unref_frame = nullptr;   // non-null => av_frame_unref() before return
    const bool use_hw_decode = track.use_hw_mjpeg_decoder;

    // Full-frame HW->CPU download (Plan-A and Plan-B fallback). Kept as a helper so Plan-B can
    // avoid the full download on the fast path and only use it when absolutely necessary.
    auto hwdownload_full = [&](AVFrame* hw_frame, bool release_hw_frame_after) -> AVFrame* {
        if (!hw_frame) {
            return nullptr;
        }

        AVFrame* dl = track.hw_download_frame;
        if (!dl) {
            dl = av_frame_alloc();
            track.hw_download_frame = dl;
        }
        if (!dl) {
            return nullptr;
        }

        // Prefer the device's declared sw_format; allow override for quick compat testing.
        AVPixelFormat dst_fmt = AV_PIX_FMT_NONE;
        const AVPixelFormat override_fmt = env_pix_fmt("CYBERCAP_HWDL_DST_FMT");  // e.g. nv12/nv21/yuv420p
        if (override_fmt != AV_PIX_FMT_NONE) {
            dst_fmt = override_fmt;
        } else if (hw_frame->hw_frames_ctx) {
            const auto* frames_ctx =
                reinterpret_cast<const AVHWFramesContext*>(hw_frame->hw_frames_ctx->data);
            if (frames_ctx && frames_ctx->sw_format != AV_PIX_FMT_NONE) {
                dst_fmt = static_cast<AVPixelFormat>(frames_ctx->sw_format);
            }
        }
        if (dst_fmt == AV_PIX_FMT_NONE) {
            dst_fmt = AV_PIX_FMT_NV12;
        }

        // One-time log per camera: hw output + chosen download format.
        if (track.stat_hwdecode_frames == 1) {
            const char* hw_name = av_get_pix_fmt_name(static_cast<AVPixelFormat>(hw_frame->format));
            const char* dst_name = av_get_pix_fmt_name(dst_fmt);
            LOG_INFO("Camera " + std::to_string(camera_id) +
                     " hwdecode first-frame: hw_frame_fmt=" + std::string(hw_name ? hw_name : "unknown") +
                     ", hw_frame_csp=" + std::to_string(hw_frame->colorspace) +
                     ", hw_frame_range=" + std::to_string(hw_frame->color_range) +
                     ", hwdownload_dst_fmt=" + std::string(dst_name ? dst_name : "unknown") +
                     (override_fmt != AV_PIX_FMT_NONE ? " (override via CYBERCAP_HWDL_DST_FMT)" : ""));
        }

        const bool need_realloc =
            (dl->data[0] == nullptr) ||
            (dl->format != dst_fmt) ||
            (dl->width != hw_frame->width) ||
            (dl->height != hw_frame->height);
        if (need_realloc) {
            av_frame_unref(dl);
            dl->format = dst_fmt;
            dl->width = hw_frame->width;
            dl->height = hw_frame->height;
            int alloc_ret = av_frame_get_buffer(dl, 32);
            if (alloc_ret < 0) {
                av_frame_unref(dl);
                dl->format = AV_PIX_FMT_NV12;
                dl->width = hw_frame->width;
                dl->height = hw_frame->height;
                alloc_ret = av_frame_get_buffer(dl, 32);
            }
            if (alloc_ret < 0) {
                av_frame_unref(dl);
                dl->format = AV_PIX_FMT_YUV420P;
                dl->width = hw_frame->width;
                dl->height = hw_frame->height;
                alloc_ret = av_frame_get_buffer(dl, 32);
            }
            if (alloc_ret < 0) {
                return nullptr;
            }
        } else {
            const int writable_ret = av_frame_make_writable(dl);
            if (writable_ret < 0) {
                av_frame_unref(dl);
                dl->format = dst_fmt;
                dl->width = hw_frame->width;
                dl->height = hw_frame->height;
                if (av_frame_get_buffer(dl, 32) < 0) {
                    return nullptr;
                }
            }
        }

        const auto hwdownload_start = std::chrono::steady_clock::now();
        int dl_ret = av_hwframe_transfer_data(dl, hw_frame, 0);
        // If the chosen dst_fmt fails, try common fallbacks once.
        if (dl_ret < 0 && dst_fmt != AV_PIX_FMT_NV12) {
            av_frame_unref(dl);
            dl->format = AV_PIX_FMT_NV12;
            dl->width = hw_frame->width;
            dl->height = hw_frame->height;
            if (av_frame_get_buffer(dl, 32) >= 0) {
                dl_ret = av_hwframe_transfer_data(dl, hw_frame, 0);
            }
        }
        if (dl_ret < 0 && dl->format != AV_PIX_FMT_YUV420P) {
            av_frame_unref(dl);
            dl->format = AV_PIX_FMT_YUV420P;
            dl->width = hw_frame->width;
            dl->height = hw_frame->height;
            if (av_frame_get_buffer(dl, 32) >= 0) {
                dl_ret = av_hwframe_transfer_data(dl, hw_frame, 0);
            }
        }
        const auto hwdownload_end = std::chrono::steady_clock::now();
        track.stat_hwdownload_us += static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(hwdownload_end - hwdownload_start).count());

        if (release_hw_frame_after) {
            av_frame_unref(hw_frame);
        }

        if (dl_ret < 0) {
            char errbuf[256];
            av_strerror(dl_ret, errbuf, sizeof(errbuf));
            LOG_ERROR("Camera " + std::to_string(camera_id) +
                      " hwdownload failed: " + std::string(errbuf));
            return nullptr;
        }
        return dl;
    };

    if (use_hw_decode) {
        AVFrame* hw_frame = track.hw_decode_frame;
        if (!hw_frame) {
            LOG_ERROR("Camera " + std::to_string(camera_id) +
                      " hw_decode_frame is null (use_hw_mjpeg_decoder=true)");
            av_packet_free(&in_pkt);
            if (frame.data) delete[] frame.data;
            return false;
        }

        av_frame_unref(hw_frame);
        ret = avcodec_send_packet(track.decoder_ctx, in_pkt);
        av_packet_free(&in_pkt);
        if (ret < 0) {
            if (frame.data) delete[] frame.data;
            return false;
        }

        ret = avcodec_receive_frame(track.decoder_ctx, hw_frame);
        if (ret < 0) {
            if (frame.data) delete[] frame.data;
            return false;
        }

        const auto decode_end = std::chrono::steady_clock::now();
        track.stat_decode_us += static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(decode_end - decode_start).count());
        track.stat_hwdecode_frames++;

        const AVPixFmtDescriptor* desc =
            av_pix_fmt_desc_get(static_cast<AVPixelFormat>(hw_frame->format));
        const bool is_hw_frame =
            (hw_frame->hw_frames_ctx != nullptr) ||
            (desc && (desc->flags & AV_PIX_FMT_FLAG_HWACCEL));

        if (is_hw_frame) {
            if (track.use_hw_zero_copy) {
                // Plan-B(stage2): keep HW frame and avoid full HW->CPU download on the fast path.
#if USE_RGA
                if (track.stat_hwdecode_frames == 1) {
                    int fd = -1;
                    int pitch = 0;
                    int hstride = 0;
                    uint32_t drm_fmt = 0;
                    if (drm_prime_get_fd_pitch_hstride_and_format(hw_frame, &fd, &pitch, &hstride, &drm_fmt)) {
                        char fourcc[5];
                        LOG_INFO("Camera " + std::to_string(camera_id) +
                                 " hwdecode first-frame DRM layout: drm=" +
                                 std::string(drm_fourcc_to_str(drm_fmt, fourcc)) +
                                 ", pitch=" + std::to_string(pitch) +
                                 ", hstride=" + std::to_string(hstride));
                    }
                }
#endif
                decoded_hw_frame = hw_frame;
                need_unref_frame = hw_frame;
                goto decoded_ready;
            }
            // 硬解输出为 HW frame：必须先下载到 CPU 再做嵌入区解析/裁剪/编码。
            AVFrame* dl = track.hw_download_frame;
            if (!dl) {
                dl = av_frame_alloc();
                track.hw_download_frame = dl;
            }
            if (!dl) {
                LOG_ERROR("Camera " + std::to_string(camera_id) + " failed to allocate hw_download_frame");
                av_frame_unref(hw_frame);
                if (frame.data) delete[] frame.data;
                return false;
            }

            // 优先下载到 NV12：后续若 encoder 也是 NV12，可减少一次 sws 转换。
            AVPixelFormat dst_fmt = AV_PIX_FMT_NONE;
            const AVPixelFormat override_fmt = env_pix_fmt("CYBERCAP_HWDL_DST_FMT");  // e.g. nv12/nv21/yuv420p
            if (override_fmt != AV_PIX_FMT_NONE) {
                dst_fmt = override_fmt;
            } else if (hw_frame->hw_frames_ctx) {
                const auto* frames_ctx =
                    reinterpret_cast<const AVHWFramesContext*>(hw_frame->hw_frames_ctx->data);
                if (frames_ctx && frames_ctx->sw_format != AV_PIX_FMT_NONE) {
                    dst_fmt = static_cast<AVPixelFormat>(frames_ctx->sw_format);
                }
            }
            if (dst_fmt == AV_PIX_FMT_NONE) {
                dst_fmt = AV_PIX_FMT_NV12;  // fallback
            }

            if (track.stat_hwdecode_frames == 1) {
                const char* hw_name = av_get_pix_fmt_name(static_cast<AVPixelFormat>(hw_frame->format));
                const char* dst_name = av_get_pix_fmt_name(dst_fmt);
                LOG_INFO("Camera " + std::to_string(camera_id) +
                         " hwdecode first-frame: hw_frame_fmt=" + std::string(hw_name ? hw_name : "unknown") +
                         ", hw_frame_csp=" + std::to_string(hw_frame->colorspace) +
                         ", hw_frame_range=" + std::to_string(hw_frame->color_range) +
                         ", hwdownload_dst_fmt=" + std::string(dst_name ? dst_name : "unknown") +
                         (override_fmt != AV_PIX_FMT_NONE ? " (override via CYBERCAP_HWDL_DST_FMT)" : ""));
            }
            const bool need_realloc =
                (dl->data[0] == nullptr) ||
                (dl->format != dst_fmt) ||
                (dl->width != hw_frame->width) ||
                (dl->height != hw_frame->height);
            if (need_realloc) {
                av_frame_unref(dl);
                dl->format = dst_fmt;
                dl->width = hw_frame->width;
                dl->height = hw_frame->height;
                int alloc_ret = av_frame_get_buffer(dl, 32);
                if (alloc_ret < 0) {
                    // 兜底：尝试 YUV420P
                    av_frame_unref(dl);
                    dl->format = AV_PIX_FMT_NV12;
                    dl->width = hw_frame->width;
                    dl->height = hw_frame->height;
                    alloc_ret = av_frame_get_buffer(dl, 32);
                }
                if (alloc_ret < 0) {
                    av_frame_unref(dl);
                    dl->format = AV_PIX_FMT_YUV420P;
                    dl->width = hw_frame->width;
                    dl->height = hw_frame->height;
                    alloc_ret = av_frame_get_buffer(dl, 32);
                }
                if (alloc_ret < 0) {
                    LOG_ERROR("Camera " + std::to_string(camera_id) + " failed to allocate hw download buffer");
                    av_frame_unref(hw_frame);
                    if (frame.data) delete[] frame.data;
                    return false;
                }
            } else {
                const int writable_ret = av_frame_make_writable(dl);
                if (writable_ret < 0) {
                    LOG_WARN("Camera " + std::to_string(camera_id) +
                             " hw_download_frame not writable, reallocating");
                    av_frame_unref(dl);
                    dl->format = dst_fmt;
                    dl->width = hw_frame->width;
                    dl->height = hw_frame->height;
                    const int alloc_ret = av_frame_get_buffer(dl, 32);
                    if (alloc_ret < 0) {
                        LOG_ERROR("Camera " + std::to_string(camera_id) +
                                  " failed to re-allocate hw download buffer");
                        av_frame_unref(hw_frame);
                        if (frame.data) delete[] frame.data;
                        return false;
                    }
                }
            }

            const auto hwdownload_start = std::chrono::steady_clock::now();
            ret = av_hwframe_transfer_data(dl, hw_frame, 0);
            // If the chosen dst_fmt fails, try common fallbacks once.
            if (ret < 0 && dst_fmt != AV_PIX_FMT_NV12) {
                av_frame_unref(dl);
                dl->format = AV_PIX_FMT_NV12;
                dl->width = hw_frame->width;
                dl->height = hw_frame->height;
                if (av_frame_get_buffer(dl, 32) >= 0) {
                    ret = av_hwframe_transfer_data(dl, hw_frame, 0);
                }
            }
            if (ret < 0 && dl->format != AV_PIX_FMT_YUV420P) {
                av_frame_unref(dl);
                dl->format = AV_PIX_FMT_YUV420P;
                dl->width = hw_frame->width;
                dl->height = hw_frame->height;
                if (av_frame_get_buffer(dl, 32) >= 0) {
                    ret = av_hwframe_transfer_data(dl, hw_frame, 0);
                }
            }
            const auto hwdownload_end = std::chrono::steady_clock::now();
            track.stat_hwdownload_us += static_cast<uint64_t>(
                std::chrono::duration_cast<std::chrono::microseconds>(hwdownload_end - hwdownload_start).count());

            // Plan-A/A+: hwdownload 后立刻释放 HW frame，避免多路并发时长时间占用 DMA/CMA pool。
            // Plan-B(stage2): 需要保留 HW frame 做 HW->HW RGA crop/convert，因此延后到函数退出前统一 unref。
            if (!track.use_hw_zero_copy) {
                av_frame_unref(hw_frame);
            }

            if (ret < 0) {
                char errbuf[256];
                av_strerror(ret, errbuf, sizeof(errbuf));
                LOG_ERROR("Camera " + std::to_string(camera_id) +
                          " hwdownload failed: " + std::string(errbuf));
                if (track.use_hw_zero_copy) {
                    av_frame_unref(hw_frame);
                }
                if (frame.data) delete[] frame.data;
                return false;
            }

            decoded_frame = dl;
            if (track.use_hw_zero_copy) {
                decoded_hw_frame = hw_frame;
                need_unref_frame = hw_frame;
            } else {
                need_unref_frame = nullptr;  // dl buffer 复用，不在此处 unref
            }
        } else {
            // 硬解 codec 也可能直接产出 CPU frame：可直接使用，但需要在退出前 unref。
            decoded_frame = hw_frame;
            need_unref_frame = hw_frame;
        }
    } else {
        AVFrame* sw_frame = track.decode_frame;
        if (!sw_frame) {
            LOG_ERROR("Camera " + std::to_string(camera_id) + " decode_frame is null");
            av_packet_free(&in_pkt);
            if (frame.data) delete[] frame.data;
            return false;
        }

        av_frame_unref(sw_frame);
        ret = avcodec_send_packet(track.decoder_ctx, in_pkt);
        av_packet_free(&in_pkt);
        if (ret < 0) {
            if (frame.data) delete[] frame.data;
            return false;
        }

        ret = avcodec_receive_frame(track.decoder_ctx, sw_frame);
        if (ret < 0) {
            if (frame.data) delete[] frame.data;
            return false;
        }

        const auto decode_end = std::chrono::steady_clock::now();
        track.stat_decode_us += static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(decode_end - decode_start).count());
        track.stat_swdecode_frames++;

        decoded_frame = sw_frame;
        need_unref_frame = sw_frame;
    }

decoded_ready:
    // Step 2: Extract timestamp and IMU data
    ExposureTimestamp ts = {0, 0, 0, false};
    std::vector<IMUData> imu_samples;

    if (!timestamp_extractor_) {
        LOG_ERROR("Timestamp extractor not initialized");
    } else if (track.use_hw_zero_copy && decoded_hw_frame && !decoded_frame) {
        // Plan-B(stage2): extract embedded timestamp/IMU by downloading only the left 160px luma strip.
        // This avoids the full-frame hwdownload on the fast path.
        const uint32_t full_w = static_cast<uint32_t>(decoded_hw_frame->width);
        const uint32_t full_h = static_cast<uint32_t>(decoded_hw_frame->height);
        const bool has_embedded = TimestampExtractor::has_embedded_timestamp(full_w);
        bool parsed = false;

#if USE_RGA
        if (has_embedded) {
            const uint32_t strip_w = TimestampExtractor::get_crop_width(full_w);
            if (strip_w > 0) {
                AVFrame* strip = track.hw_embedded_strip_frame;
                if (!strip) {
                    strip = av_frame_alloc();
                    track.hw_embedded_strip_frame = strip;
                }

                if (strip) {
                    const AVPixelFormat wanted_fmt =
                        (strip->format == AV_PIX_FMT_NV12) ? AV_PIX_FMT_NV12 : AV_PIX_FMT_GRAY8;
                    const bool need_realloc =
                        (strip->data[0] == nullptr) ||
                        (strip->format != wanted_fmt) ||
                        (strip->width != static_cast<int>(strip_w)) ||
                        (strip->height != static_cast<int>(full_h));

                    if (need_realloc) {
                        av_frame_unref(strip);
                        strip->format = wanted_fmt;
                        strip->width = static_cast<int>(strip_w);
                        strip->height = static_cast<int>(full_h);
                        if (av_frame_get_buffer(strip, 32) < 0) {
                            av_frame_unref(strip);
                        }
                    } else {
                        (void)av_frame_make_writable(strip);
                    }

                    if (strip->data[0]) {
                        RgaFailReason roi_reason = RgaFailReason::None;
                        int roi_status = 0;
                        RgaTimingBreakdown roi_timing;
                        const auto roi_start = std::chrono::steady_clock::now();
                        bool roi_ok = rga_scale_convert_drm_to_cpu(
                            decoded_hw_frame, strip,
                            0, static_cast<int>(strip_w),
                            &roi_reason, &roi_status, &roi_timing);
                        const auto roi_end = std::chrono::steady_clock::now();
                        track.stat_hwdownload_us += static_cast<uint64_t>(
                            std::chrono::duration_cast<std::chrono::microseconds>(roi_end - roi_start).count());

                        // Some RGA builds don't support NVxx -> GRAY8; fall back to NV12 strip if needed.
                        if (!roi_ok && wanted_fmt == AV_PIX_FMT_GRAY8) {
                            av_frame_unref(strip);
                            strip->format = AV_PIX_FMT_NV12;
                            strip->width = static_cast<int>(strip_w);
                            strip->height = static_cast<int>(full_h);
                            if (av_frame_get_buffer(strip, 32) >= 0) {
                                RgaFailReason roi_reason2 = RgaFailReason::None;
                                int roi_status2 = 0;
                                RgaTimingBreakdown roi_timing2;
                                const auto roi2_start = std::chrono::steady_clock::now();
                                roi_ok = rga_scale_convert_drm_to_cpu(
                                    decoded_hw_frame, strip,
                                    0, static_cast<int>(strip_w),
                                    &roi_reason2, &roi_status2, &roi_timing2);
                                const auto roi2_end = std::chrono::steady_clock::now();
                                track.stat_hwdownload_us += static_cast<uint64_t>(
                                    std::chrono::duration_cast<std::chrono::microseconds>(roi2_end - roi2_start).count());
                            }
                        }

                        if (roi_ok) {
                            const auto parse_start = std::chrono::steady_clock::now();
                            ts = timestamp_extractor_->extract_timestamp_from_embedded_y_strip(
                                strip->data[0], full_h, static_cast<uint32_t>(strip->linesize[0]));
                            imu_samples = timestamp_extractor_->extract_imu_data_from_embedded_y_strip(
                                strip->data[0], full_h, static_cast<uint32_t>(strip->linesize[0]));
                            const auto parse_end = std::chrono::steady_clock::now();
                            track.stat_ts_us += static_cast<uint64_t>(
                                std::chrono::duration_cast<std::chrono::microseconds>(parse_end - parse_start).count());
                            parsed = true;
                        }
                    }
                }
            }
        }
#endif

        if (!parsed && has_embedded) {
            // Plan-B fallback: do a full hwdownload and use the legacy full-frame parser.
            AVFrame* dl = hwdownload_full(decoded_hw_frame, /*release_hw_frame_after=*/false);
            if (dl) {
                decoded_frame = dl;
                const auto parse_start = std::chrono::steady_clock::now();
                ts = timestamp_extractor_->extract_timestamp(
                    decoded_frame->data[0],
                    decoded_frame->width,
                    decoded_frame->height,
                    1,
                    static_cast<uint32_t>(decoded_frame->linesize[0]));
                imu_samples = timestamp_extractor_->extract_imu_data(
                    decoded_frame->data[0],
                    decoded_frame->width,
                    decoded_frame->height,
                    1,
                    static_cast<uint32_t>(decoded_frame->linesize[0]));
                const auto parse_end = std::chrono::steady_clock::now();
                track.stat_ts_us += static_cast<uint64_t>(
                    std::chrono::duration_cast<std::chrono::microseconds>(parse_end - parse_start).count());
            } else {
                static std::atomic<bool> logged{false};
                if (!logged.exchange(true, std::memory_order_relaxed)) {
                    LOG_WARN("Plan-B: failed to extract embedded strip and full hwdownload failed; "
                             "embedded timestamps/IMU will be unavailable");
                }
            }
        }
    } else {
        // Plan-A / software decode: CPU-accessible decoded_frame.
        const auto parse_start = std::chrono::steady_clock::now();
        ts = timestamp_extractor_->extract_timestamp(
            decoded_frame->data[0],
            decoded_frame->width,
            decoded_frame->height,
            1,
            static_cast<uint32_t>(decoded_frame->linesize[0]));
        imu_samples = timestamp_extractor_->extract_imu_data(
            decoded_frame->data[0],
            decoded_frame->width,
            decoded_frame->height,
            1,
            static_cast<uint32_t>(decoded_frame->linesize[0]));
        const auto parse_end = std::chrono::steady_clock::now();
        track.stat_ts_us += static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(parse_end - parse_start).count());
    }

    const bool embedded_ts_valid = ts.valid;
    const uint64_t embedded_ts_us = ts.valid ? ts.sync_timestamp_us : 0ULL;

    // First-frame publishTime alignment (cam0 master). Drop frames until aligned.
    if (publish_align_.enabled()) {
        const auto decision =
            publish_align_.on_frame(camera_id, embedded_ts_valid, embedded_ts_us);
        if (decision == PublishTimeFirstFrameAligner::Decision::DROP) {
            if (need_unref_frame) {
                av_frame_unref(need_unref_frame);
            }
            if (frame.data) {
                delete[] frame.data;
                frame.data = nullptr;
            }
            return true;
        }
    }

    // Step 3: Crop frame if needed
    const uint32_t src_width =
        decoded_frame ? static_cast<uint32_t>(decoded_frame->width)
                     : (decoded_hw_frame ? static_cast<uint32_t>(decoded_hw_frame->width) : 0U);
    const uint32_t src_height =
        decoded_frame ? static_cast<uint32_t>(decoded_frame->height)
                     : (decoded_hw_frame ? static_cast<uint32_t>(decoded_hw_frame->height) : 0U);
    uint32_t crop_offset_x = 0;
    uint32_t cropped_width = src_width;

    // Debug/diagnostics: allow skipping crop/convert to isolate where color goes wrong.
    // Notes:
    // - "skip convert" is only honored when decoded pix_fmt already matches encoder pix_fmt.
    // - "skip crop" keeps the embedded-data strip; useful for checking whether crop path is corrupting chroma.
    const bool skip_crop_req = env_flag_enabled("CYBERCAP_SKIP_CROP") ||
                               env_flag_enabled("CYBERCAP_SKIP_CROP_CONVERT") ||
                               env_flag_enabled("CYBERCAP_DISABLE_CROP");
    const bool skip_convert_req = env_flag_enabled("CYBERCAP_SKIP_CONVERT") ||
                                  env_flag_enabled("CYBERCAP_SKIP_CROP_CONVERT");
    bool skip_crop = skip_crop_req;
    if (skip_crop && track.encoder_ctx &&
        (track.encoder_ctx->width != static_cast<int>(src_width) ||
         track.encoder_ctx->height != static_cast<int>(src_height))) {
        static std::atomic<bool> logged{false};
        if (!logged.exchange(true, std::memory_order_relaxed)) {
            LOG_WARN("CYBERCAP_SKIP_CROP=1 requested but ignored: encoder expects " +
                     std::to_string(track.encoder_ctx->width) + "x" +
                     std::to_string(track.encoder_ctx->height) +
                     ", decoded is " + std::to_string(src_width) + "x" +
                     std::to_string(src_height) +
                     ". Set CYBERCAP_DISABLE_CROP=1 before start to keep full width.");
        }
        skip_crop = false;
    }
    
    if (!skip_crop && TimestampExtractor::has_embedded_timestamp(src_width)) {
        crop_offset_x = TimestampExtractor::get_crop_width(src_width);
        cropped_width = TimestampExtractor::get_target_width(src_width);
    }
    
    // Step 4: Scale/convert and encode to H.265
    const bool encoder_expects_hw =
        track.use_hw_zero_copy && track.encoder_ctx && (track.encoder_ctx->hw_frames_ctx != nullptr);
    AVFrame* frame_to_encode = encoder_expects_hw ? decoded_hw_frame : decoded_frame;
    bool need_conversion = (!encoder_expects_hw && decoded_frame &&
                            (decoded_frame->format != track.encoder_ctx->pix_fmt));
    bool need_cropping = (crop_offset_x > 0);
    bool need_rotate_180 = need_cropping && track.rotate_after_crop_180;
    bool used_rga = false;

    if (skip_convert_req && !encoder_expects_hw) {
        if (!need_conversion) {
            static std::atomic<bool> logged{false};
            if (!logged.exchange(true, std::memory_order_relaxed)) {
                LOG_WARN("CYBERCAP_SKIP_CONVERT=1: conversion skipped when decoded pix_fmt matches encoder pix_fmt");
            }
            need_conversion = false;
        } else {
            static std::atomic<bool> logged_mismatch{false};
            if (!logged_mismatch.exchange(true, std::memory_order_relaxed)) {
                LOG_WARN("CYBERCAP_SKIP_CONVERT=1 requested but ignored: decoded_fmt=" +
                         pix_fmt_name_or_unknown(decoded_frame->format) +
                         " != enc_fmt=" + pix_fmt_name_or_unknown(track.encoder_ctx->pix_fmt));
            }
        }
    }
    
    if (need_conversion || need_cropping || encoder_expects_hw) {
        track.stat_convert_frames++;
        const auto convert_start = std::chrono::steady_clock::now();

        if (encoder_expects_hw) {
            // HW input frame: allocate a fresh surface from encoder's hw_frames_ctx.
            if (!track.encode_frame) {
                if (need_unref_frame) {
                    av_frame_unref(need_unref_frame);
                }
                if (frame.data) delete[] frame.data;
                LOG_ERROR("Camera " + std::to_string(camera_id) +
                          " encode_frame is null for HW encode path");
                return false;
            }

            av_frame_unref(track.encode_frame);
            track.encode_frame->format = track.encoder_ctx->pix_fmt;
            track.encode_frame->width = track.encoder_ctx->width;
            track.encode_frame->height = track.encoder_ctx->height;
            const int hw_alloc_ret = av_hwframe_get_buffer(track.encoder_ctx->hw_frames_ctx, track.encode_frame, 0);
            if (hw_alloc_ret < 0) {
                if (need_unref_frame) {
                    av_frame_unref(need_unref_frame);
                }
                if (frame.data) delete[] frame.data;
                LOG_ERROR("Camera " + std::to_string(camera_id) +
                          " failed to allocate HW encode_frame for conversion");
                return false;
            }
        } else {
            // NOTE: track.encode_frame is reused across frames. Some encoders (especially HW) can keep
            // references to previous inputs; make sure the dst buffer is writable before we overwrite it.
            if (!track.encode_frame || av_frame_make_writable(track.encode_frame) < 0) {
                if (need_unref_frame) {
                    av_frame_unref(need_unref_frame);
                }
                if (frame.data) delete[] frame.data;
                LOG_ERROR("Camera " + std::to_string(camera_id) +
                          " failed to make encode_frame writable for conversion");
                return false;
            }
        }

        used_rga = false;

        // Lazily provide a CPU-accessible decoded_frame when Plan-B needs to fall back to CPU sws_scale/upload.
        auto ensure_decoded_cpu = [&]() -> AVFrame* {
            if (decoded_frame) {
                return decoded_frame;
            }
            if (decoded_hw_frame) {
                AVFrame* dl = hwdownload_full(decoded_hw_frame, /*release_hw_frame_after=*/false);
                if (dl) {
                    decoded_frame = dl;
                }
            }
            return decoded_frame;
        };
#if USE_RGA
        RgaFailReason rga_fail_reason = RgaFailReason::None;
        int rga_fail_status = 0;
        RgaTimingBreakdown rga_timing;
        const int rga_crop_x = need_cropping ? static_cast<int>(crop_offset_x) : 0;
        const int rga_crop_w = need_cropping ? static_cast<int>(cropped_width) : 0;
        if (encoder_expects_hw) {
            // Plan-B(stage2): HW->HW RGA crop/convert.
            if (decoded_hw_frame &&
                rga_scale_convert_drm_to_drm(decoded_hw_frame, track.encode_frame, rga_crop_x, rga_crop_w,
                                             need_rotate_180,
                                             &rga_fail_reason, &rga_fail_status, &rga_timing)) {
                frame_to_encode = track.encode_frame;
                used_rga = true;
                track.stat_rga_ok_frames++;
            } else {
                track.stat_rga_fallback_frames++;
                switch (rga_fail_reason) {
                    case RgaFailReason::UnsupportedFormat:
                        track.stat_rga_fallback_unsupported_format++;
                        break;
                    case RgaFailReason::DstPlanarUnsupported:
                        track.stat_rga_fallback_dst_planar++;
                        break;
                    case RgaFailReason::SrcPackFailed:
                        track.stat_rga_fallback_src_pack_failed++;
                        break;
                    case RgaFailReason::WrapBufferFailed:
                        track.stat_rga_fallback_wrapbuffer_failed++;
                        break;
                    case RgaFailReason::ProcessFailed:
                        track.stat_rga_fallback_improcess_failed++;
                        break;
                    default:
                        track.stat_rga_fallback_other++;
                        break;
                }

                // Plan-B fallback: CPU convert -> upload to HW frame.
                if (track.hw_encode_cpu_fallback_frame) {
                    AVFrame* cpu = ensure_decoded_cpu();
                    if (cpu) {
                        (void)av_frame_make_writable(track.hw_encode_cpu_fallback_frame);

                        const int src_w = static_cast<int>(cropped_width);
                        const int src_h = cpu->height;
                        const AVPixelFormat src_fmt_for_sws = static_cast<AVPixelFormat>(cpu->format);
                        const int dst_w = track.hw_encode_cpu_fallback_frame->width;
                        const int dst_h = track.hw_encode_cpu_fallback_frame->height;
                        const AVPixelFormat dst_fmt = static_cast<AVPixelFormat>(track.hw_encode_cpu_fallback_frame->format);

                        if (ensure_sws_context(track, src_w, src_h, src_fmt_for_sws, dst_w, dst_h, dst_fmt)) {
                            const uint8_t* src_data[4];
                            int src_linesize[4];
                            for (int i = 0; i < 4; i++) {
                                src_data[i] = cpu->data[i];
                                src_linesize[i] = cpu->linesize[i];
                            }

                            if (need_cropping) {
                                const AVPixelFormat src_fmt = static_cast<AVPixelFormat>(cpu->format);
                                const int crop_x = static_cast<int>(crop_offset_x & ~1U);
                                if (src_fmt == AV_PIX_FMT_NV12 || src_fmt == AV_PIX_FMT_NV21 ||
                                    src_fmt == AV_PIX_FMT_NV16 || pixfmt_is_nv61(src_fmt) ||
                                    pixfmt_is_nv24(src_fmt) || pixfmt_is_nv42(src_fmt)) {
                                    if (src_data[0]) src_data[0] += crop_x;
                                    if (src_data[1]) src_data[1] += crop_x;
                                } else {
                                    const AVPixFmtDescriptor* desc = av_pix_fmt_desc_get(src_fmt);
                                    if (desc && (desc->flags & AV_PIX_FMT_FLAG_PLANAR) && desc->log2_chroma_w <= 2) {
                                        const int chroma_crop_x = crop_x >> desc->log2_chroma_w;
                                        if (src_data[0]) src_data[0] += crop_x;
                                        if (src_data[1]) src_data[1] += chroma_crop_x;
                                        if (src_data[2]) src_data[2] += chroma_crop_x;
                                    } else {
                                        if (src_data[0]) src_data[0] += crop_x;
                                    }
                                }
                            }

                            sws_scale(track.sws_ctx, src_data, src_linesize,
                                      0, cpu->height,
                                      track.hw_encode_cpu_fallback_frame->data,
                                      track.hw_encode_cpu_fallback_frame->linesize);

                            bool rotate_ok = true;
                            if (need_rotate_180) {
                                rotate_ok = rotate_frame_180_inplace(track.hw_encode_cpu_fallback_frame);
                                if (!rotate_ok) {
                                    LOG_ERROR("Camera " + std::to_string(camera_id) +
                                              " failed to rotate CPU fallback frame by 180 degrees");
                                }
                            }

                            if (rotate_ok) {
                                const int up_ret = av_hwframe_transfer_data(track.encode_frame,
                                                                           track.hw_encode_cpu_fallback_frame, 0);
                                if (up_ret >= 0) {
                                    frame_to_encode = track.encode_frame;
                                    used_rga = true;  // treat as converted, even though it is CPU fallback
                                }
                            }
                        }
                    }
                }

                static constexpr uint64_t kRgaFallbackLogLimit = 5;
                if (track.rga_fallback_log_count < kRgaFallbackLogLimit) {
                    track.rga_fallback_log_count++;
                    std::string src_fmt_str = "unknown";
                    if (decoded_frame) {
                        src_fmt_str = pix_fmt_name_or_unknown(decoded_frame->format) +
                                      "(" + std::to_string(decoded_frame->format) + ")";
                    } else if (decoded_hw_frame) {
                        int fd = -1;
                        int pitch = 0;
                        int hstride = 0;
                        uint32_t drm_fmt = 0;
                        if (drm_prime_get_fd_pitch_hstride_and_format(decoded_hw_frame, &fd, &pitch, &hstride, &drm_fmt)) {
                            char fourcc[5];
                            src_fmt_str = std::string("drm:") + drm_fourcc_to_str(drm_fmt, fourcc) +
                                          "(pitch=" + std::to_string(pitch) +
                                          ",hstride=" + std::to_string(hstride) + ")";
                        } else {
                            src_fmt_str = pix_fmt_name_or_unknown(decoded_hw_frame->format) +
                                          "(" + std::to_string(decoded_hw_frame->format) + ")";
                        }
                    }
                    LOG_WARN("Camera " + std::to_string(camera_id) +
                             " RGA fallback: reason=" + std::string(rga_fail_reason_str(rga_fail_reason)) +
                              ", status=" + std::to_string(rga_fail_status) +
                             ", src=" + src_fmt_str +
                             ", dst_fmt=" + pix_fmt_name_or_unknown(track.encoder_ctx->pix_fmt) +
                              "(" + std::to_string(track.encoder_ctx->pix_fmt) + ")" +
                             ", crop_x=" + std::to_string(rga_crop_x) +
                             ", crop_w=" + std::to_string(rga_crop_w) +
                             ", rotate180=" + std::string(need_rotate_180 ? "true" : "false"));
                }
            }
        } else {
            if (rga_scale_convert(decoded_frame, track.encode_frame, rga_crop_x, rga_crop_w,
                                  need_rotate_180,
                                  &rga_fail_reason, &rga_fail_status, &rga_timing)) {
                frame_to_encode = track.encode_frame;
                used_rga = true;
                track.stat_rga_ok_frames++;
            } else {
                track.stat_rga_fallback_frames++;
                switch (rga_fail_reason) {
                    case RgaFailReason::UnsupportedFormat:
                        track.stat_rga_fallback_unsupported_format++;
                        break;
                    case RgaFailReason::DstPlanarUnsupported:
                        track.stat_rga_fallback_dst_planar++;
                        break;
                    case RgaFailReason::SrcPackFailed:
                        track.stat_rga_fallback_src_pack_failed++;
                        break;
                    case RgaFailReason::WrapBufferFailed:
                        track.stat_rga_fallback_wrapbuffer_failed++;
                        break;
                    case RgaFailReason::ProcessFailed:
                        track.stat_rga_fallback_improcess_failed++;
                        break;
                    default:
                        track.stat_rga_fallback_other++;
                        break;
                }

                // 回退原因日志：每路相机只打印少量样本，避免刷屏。
                static constexpr uint64_t kRgaFallbackLogLimit = 5;
                if (track.rga_fallback_log_count < kRgaFallbackLogLimit) {
                    track.rga_fallback_log_count++;
                    LOG_WARN("Camera " + std::to_string(camera_id) +
                             " RGA fallback: reason=" + std::string(rga_fail_reason_str(rga_fail_reason)) +
                             ", status=" + std::to_string(rga_fail_status) +
                             ", src_fmt=" + pix_fmt_name_or_unknown(decoded_frame->format) +
                             "(" + std::to_string(decoded_frame->format) + ")" +
                             ", dst_fmt=" + pix_fmt_name_or_unknown(track.encoder_ctx->pix_fmt) +
                             "(" + std::to_string(track.encoder_ctx->pix_fmt) + ")" +
                             ", crop_x=" + std::to_string(rga_crop_x) +
                             ", crop_w=" + std::to_string(rga_crop_w) +
                             ", rotate180=" + std::string(need_rotate_180 ? "true" : "false"));
                }
            }
        }

        // convert 细分统计：RGA 路径下的 planar 打包 / mutex 等待 / RGA 执行耗时。
        if (rga_timing.pack_used) {
            track.stat_rga_pack_frames++;
            track.stat_rga_pack_us += rga_timing.pack_us;
        }
        track.stat_rga_lock_wait_us += rga_timing.lock_wait_us;
        track.stat_rga_exec_us += rga_timing.exec_us;
#endif

        if (encoder_expects_hw &&
            (!frame_to_encode || frame_to_encode->format != track.encoder_ctx->pix_fmt)) {
            // We couldn't produce a HW frame via HW->HW RGA. Try a last-resort CPU convert + upload.
            bool uploaded = false;
            if (track.hw_encode_cpu_fallback_frame && track.encode_frame && track.encoder_ctx &&
                track.encoder_ctx->hw_frames_ctx) {
                AVFrame* cpu = ensure_decoded_cpu();
                if (!cpu) {
                    uploaded = false;
                } else {
                (void)av_frame_make_writable(track.hw_encode_cpu_fallback_frame);

                const int src_w = static_cast<int>(cropped_width);
                const int src_h = cpu->height;
                const AVPixelFormat src_fmt_for_sws = static_cast<AVPixelFormat>(cpu->format);
                const int dst_w = track.hw_encode_cpu_fallback_frame->width;
                const int dst_h = track.hw_encode_cpu_fallback_frame->height;
                const AVPixelFormat dst_fmt = static_cast<AVPixelFormat>(track.hw_encode_cpu_fallback_frame->format);

                if (ensure_sws_context(track, src_w, src_h, src_fmt_for_sws, dst_w, dst_h, dst_fmt)) {
                    const uint8_t* src_data[4];
                    int src_linesize[4];
                    for (int i = 0; i < 4; i++) {
                        src_data[i] = cpu->data[i];
                        src_linesize[i] = cpu->linesize[i];
                    }

                    if (need_cropping) {
                        const AVPixelFormat src_fmt = static_cast<AVPixelFormat>(cpu->format);
                        const int crop_x = static_cast<int>(crop_offset_x & ~1U);
                        if (src_fmt == AV_PIX_FMT_NV12 || src_fmt == AV_PIX_FMT_NV21 ||
                            src_fmt == AV_PIX_FMT_NV16 || pixfmt_is_nv61(src_fmt) ||
                            pixfmt_is_nv24(src_fmt) || pixfmt_is_nv42(src_fmt)) {
                            if (src_data[0]) src_data[0] += crop_x;
                            if (src_data[1]) src_data[1] += crop_x;
                        } else {
                            const AVPixFmtDescriptor* desc = av_pix_fmt_desc_get(src_fmt);
                            if (desc && (desc->flags & AV_PIX_FMT_FLAG_PLANAR) && desc->log2_chroma_w <= 2) {
                                const int chroma_crop_x = crop_x >> desc->log2_chroma_w;
                                if (src_data[0]) src_data[0] += crop_x;
                                if (src_data[1]) src_data[1] += chroma_crop_x;
                                if (src_data[2]) src_data[2] += chroma_crop_x;
                            } else {
                                if (src_data[0]) src_data[0] += crop_x;
                            }
                        }
                    }

                    sws_scale(track.sws_ctx, src_data, src_linesize,
                              0, cpu->height,
                              track.hw_encode_cpu_fallback_frame->data,
                              track.hw_encode_cpu_fallback_frame->linesize);

                    bool rotate_ok = true;
                    if (need_rotate_180) {
                        rotate_ok = rotate_frame_180_inplace(track.hw_encode_cpu_fallback_frame);
                        if (!rotate_ok) {
                            LOG_ERROR("Camera " + std::to_string(camera_id) +
                                      " failed to rotate CPU fallback frame by 180 degrees");
                        }
                    }

                    if (rotate_ok) {
                        const int up_ret = av_hwframe_transfer_data(track.encode_frame,
                                                                   track.hw_encode_cpu_fallback_frame, 0);
                        if (up_ret >= 0) {
                            frame_to_encode = track.encode_frame;
                            uploaded = true;
                        }
                    }
                }
                }
            }

            if (!uploaded) {
                if (need_unref_frame) {
                    av_frame_unref(need_unref_frame);
                }
                if (frame.data) delete[] frame.data;
                LOG_ERROR("Camera " + std::to_string(camera_id) +
                          " Plan-B failed to produce a HW encode frame (RGA+upload); dropping frame");
                return false;
            }
        }

        if (!used_rga && !encoder_expects_hw) {
            // Use sws_scale for conversion/cropping (reuse swsContext to avoid per-frame rebuild)
            const int src_w = static_cast<int>(cropped_width);
            const int src_h = decoded_frame->height;
            const AVPixelFormat src_fmt_for_sws = static_cast<AVPixelFormat>(decoded_frame->format);
            const int dst_w = track.encoder_ctx->width;
            const int dst_h = track.encoder_ctx->height;
            const AVPixelFormat dst_fmt = track.encoder_ctx->pix_fmt;

            if (!ensure_sws_context(track, src_w, src_h, src_fmt_for_sws, dst_w, dst_h, dst_fmt)) {
                if (need_unref_frame) {
                    av_frame_unref(need_unref_frame);
                }
                if (frame.data) delete[] frame.data;
                return false;
            }
            
            const uint8_t* src_data[4];
            int src_linesize[4];

            for (int i = 0; i < 4; i++) {
                src_data[i] = decoded_frame->data[i];
                src_linesize[i] = decoded_frame->linesize[i];
            }

            if (need_cropping) {
                // 修复裁剪时只偏移 Y 平面导致的颜色错位问题：
                // 需要按像素格式同步偏移 UV/色度平面（见 docs T0-3/P0-3）。
                const AVPixelFormat src_fmt = static_cast<AVPixelFormat>(decoded_frame->format);

                // 4:2:0 / NV12/NV21 等格式要求偶数对齐，否则 UV 会错位
                const int crop_x = static_cast<int>(crop_offset_x & ~1U);
                if (crop_x != static_cast<int>(crop_offset_x)) {
                    LOG_WARN("Crop offset x adjusted for chroma alignment: " +
                             std::to_string(crop_offset_x) + " -> " + std::to_string(crop_x));
                }

                if (src_fmt == AV_PIX_FMT_NV12 || src_fmt == AV_PIX_FMT_NV21) {
                    // NV12/NV21: data[0]=Y (1 byte/pixel), data[1]=UV interleaved (1 byte/pixel)
                    if (src_data[0]) src_data[0] += crop_x;
                    if (src_data[1]) src_data[1] += crop_x;
                } else {
                    const AVPixFmtDescriptor* desc = av_pix_fmt_desc_get(src_fmt);
                    if (desc && (desc->flags & AV_PIX_FMT_FLAG_PLANAR) && desc->log2_chroma_w <= 2) {
                        // 常见 planar YUV：Y 偏移 x；U/V 偏移 x >> log2_chroma_w
                        const int chroma_crop_x = crop_x >> desc->log2_chroma_w;
                        if (src_data[0]) src_data[0] += crop_x;
                        if (src_data[1]) src_data[1] += chroma_crop_x;
                        if (src_data[2]) src_data[2] += chroma_crop_x;
                    } else {
                        // 兜底：仅偏移 Y 平面（可能仍有色度问题），并打印提示方便定位新增格式
                        if (src_data[0]) src_data[0] += crop_x;
                        LOG_WARN("Cropping UV planes is not implemented for pixel format=" +
                                 std::to_string(static_cast<int>(src_fmt)) +
                                 ", output colors may be incorrect");
                    }
                }
            }

            sws_scale(track.sws_ctx, src_data, src_linesize,
                      0, decoded_frame->height,
                      track.encode_frame->data, track.encode_frame->linesize);

            if (need_rotate_180) {
                if (!rotate_frame_180_inplace(track.encode_frame)) {
                    if (need_unref_frame) {
                        av_frame_unref(need_unref_frame);
                    }
                    if (frame.data) delete[] frame.data;
                    LOG_ERROR("Camera " + std::to_string(camera_id) +
                              " failed to rotate frame by 180 degrees (format=" +
                              pix_fmt_name_or_unknown(track.encode_frame->format) + ")");
                    return false;
                }
            }
            
            frame_to_encode = track.encode_frame;
        }
        const auto convert_end = std::chrono::steady_clock::now();
        track.stat_convert_us += static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(convert_end - convert_start).count());
    }
    
    // Propagate color metadata to encoder input. This helps players pick correct matrix/range when VUI is present.
    if (frame_to_encode) {
        const AVFrame* meta_src = decoded_frame ? decoded_frame : decoded_hw_frame;
        if (meta_src) {
            frame_to_encode->color_range = meta_src->color_range;
            frame_to_encode->colorspace = meta_src->colorspace;
            frame_to_encode->color_primaries = meta_src->color_primaries;
            frame_to_encode->color_trc = meta_src->color_trc;
            frame_to_encode->chroma_location = meta_src->chroma_location;
        }
    }

    // One-time log to quickly validate the real pixel pipeline (format/stride/range/colorspace).
    if (track.next_pts == 0 && frame_to_encode) {
        std::string decoded_desc = "null";
        if (decoded_frame) {
            decoded_desc =
                pix_fmt_name_or_unknown(decoded_frame->format) + " (" +
                std::to_string(decoded_frame->width) + "x" + std::to_string(decoded_frame->height) +
                ", ls0=" + std::to_string(decoded_frame->linesize[0]) +
                ", ls1=" + std::to_string(decoded_frame->linesize[1]) +
                ", range=" + std::to_string(decoded_frame->color_range) +
                ", csp=" + std::to_string(decoded_frame->colorspace) + ")";
        } else if (decoded_hw_frame) {
            decoded_desc =
                pix_fmt_name_or_unknown(decoded_hw_frame->format) + " (" +
                std::to_string(decoded_hw_frame->width) + "x" + std::to_string(decoded_hw_frame->height) +
                ", range=" + std::to_string(decoded_hw_frame->color_range) +
                ", csp=" + std::to_string(decoded_hw_frame->colorspace) + ")";
#if USE_RGA
            int fd = -1;
            int pitch = 0;
            int hstride = 0;
            uint32_t drm_fmt = 0;
            if (drm_prime_get_fd_pitch_hstride_and_format(decoded_hw_frame, &fd, &pitch, &hstride, &drm_fmt)) {
                char fourcc[5];
                decoded_desc += std::string(" drm=") + drm_fourcc_to_str(drm_fmt, fourcc) +
                                ", pitch=" + std::to_string(pitch) +
                                ", hstride=" + std::to_string(hstride);
            }
#endif
        }

        std::string encoded_desc =
            pix_fmt_name_or_unknown(frame_to_encode->format) + " (" +
            std::to_string(frame_to_encode->width) + "x" + std::to_string(frame_to_encode->height) +
            ", ls0=" + std::to_string(frame_to_encode->linesize[0]) +
            ", ls1=" + std::to_string(frame_to_encode->linesize[1]) +
            ", range=" + std::to_string(frame_to_encode->color_range) +
            ", csp=" + std::to_string(frame_to_encode->colorspace) + ")";
#if USE_RGA
        if (frame_to_encode->format == AV_PIX_FMT_DRM_PRIME) {
            int fd = -1;
            int pitch = 0;
            int hstride = 0;
            uint32_t drm_fmt = 0;
            if (drm_prime_get_fd_pitch_hstride_and_format(frame_to_encode, &fd, &pitch, &hstride, &drm_fmt)) {
                char fourcc[5];
                encoded_desc += std::string(" drm=") + drm_fourcc_to_str(drm_fmt, fourcc) +
                                ", pitch=" + std::to_string(pitch) +
                                ", hstride=" + std::to_string(hstride);
            }
        }
#endif

        LOG_INFO("Camera " + std::to_string(camera_id) +
                 " first-frame: decoded=" + decoded_desc +
                 " -> enc=" + encoded_desc +
                 ", convert=" + std::string(used_rga ? "rga" : "sws") +
                 ", rotate180=" + std::string(need_rotate_180 ? "on" : "off"));
    }

    // Plan-B: release decoder HW frame as soon as we no longer need it (avoid holding DMA/CMA buffers).
    if (decoded_hw_frame && need_unref_frame == decoded_hw_frame) {
        av_frame_unref(decoded_hw_frame);
        decoded_hw_frame = nullptr;
        need_unref_frame = nullptr;
    }

    frame_to_encode->pts = track.next_pts;

    // If colors look like "red/blue swapped" (and/or green bands), it's often NV12/NV21 confusion
    // between RGA/MPP/FFmpeg. Provide an opt-in compatibility switch for fast verification.
    // Usage: export CYBERCAP_SWAP_NV12_UV=1
    if (frame_to_encode && frame_to_encode->format == AV_PIX_FMT_NV12 &&
        track.encoder_ctx && track.encoder_ctx->pix_fmt == AV_PIX_FMT_NV12 &&
        env_flag_enabled("CYBERCAP_SWAP_NV12_UV")) {
        static std::atomic<bool> logged{false};
        if (!logged.exchange(true, std::memory_order_relaxed)) {
            LOG_WARN("CYBERCAP_SWAP_NV12_UV=1: swapping NV12 UV order in-place before encoding (debug/compat)");
        }
        swap_nv12_uv_inplace(frame_to_encode);
    }

    // Debug: dump the packed pre-encode raw frame so we can verify whether colors are already wrong before encoding.
    if (track.dump_raw_limit > 0 && track.dump_raw_count < track.dump_raw_limit && frame_to_encode) {
        if (frame_to_encode->format == AV_PIX_FMT_DRM_PRIME) {
            static std::atomic<bool> logged{false};
            if (!logged.exchange(true, std::memory_order_relaxed)) {
                LOG_WARN("CYBERCAP_DUMP_RAW=1 requested but encoder input is a HW frame (DRM_PRIME); skipping raw dump");
            }
            track.dump_raw_count++;
        } else {
        std::string dump_dir = output_dir_;
        if (const char* dir_env = std::getenv("CYBERCAP_DUMP_RAW_DIR")) {
            if (dir_env[0] != '\0') {
                dump_dir = dir_env;
            }
        }

        const std::string pix = pix_fmt_name_or_unknown(frame_to_encode->format);
        const std::string dump_path =
            dump_dir + "/dump_" + current_session_id_ + "_cam" + std::to_string(camera_id) +
            "_preenc_f" + std::to_string(frame.frame_index) + "_" +
            std::to_string(frame_to_encode->width) + "x" + std::to_string(frame_to_encode->height) +
            "_" + pix + ".yuv";

        bool ok = false;
        try {
            std::filesystem::create_directories(dump_dir);
            ok = dump_frame_packed(dump_path, frame_to_encode);
        } catch (const std::exception& e) {
            LOG_WARN("Camera " + std::to_string(camera_id) +
                     " failed to create dump dir for raw frame: " + dump_dir + " (" + e.what() + ")");
        }

        if (ok) {
            LOG_WARN("Camera " + std::to_string(camera_id) +
                     " raw pre-encode frame dumped: " + dump_path +
                     " (ffplay: -f rawvideo -pixel_format " + pix +
                     " -video_size " + std::to_string(frame_to_encode->width) + "x" +
                     std::to_string(frame_to_encode->height) + " " + dump_path + ")");
        } else {
            LOG_WARN("Camera " + std::to_string(camera_id) +
                     " failed to dump raw pre-encode frame: " + dump_path);
        }
        track.dump_raw_count++;
        }
    }

    const auto encode_start = std::chrono::steady_clock::now();
    ret = avcodec_send_frame(track.encoder_ctx, frame_to_encode);
    const auto encode_end = std::chrono::steady_clock::now();
    track.stat_encode_us += static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(encode_end - encode_start).count());
    if (ret < 0) {
        if (need_unref_frame) {
            av_frame_unref(need_unref_frame);
        }
        if (frame.data) delete[] frame.data;
        return false;
    }

    const uint64_t mcap_timestamp_ns = mcap_time_.to_epoch_ns(frame.timestamp_ns, frame.v4l2_flags);
    if (track.next_pts == 0) {
        LOG_INFO("Camera " + std::to_string(camera_id) +
                 " timebase: v4l2_timestamp_ns=" + std::to_string(frame.timestamp_ns) +
                 " -> mcap_timestamp_ns=" + std::to_string(mcap_timestamp_ns) +
                 " (v4l2_flags=" + std::to_string(frame.v4l2_flags) + ")");
    }

    // 记录该输入帧的时间戳，后续用 FIFO 精确匹配编码器输出 packet（包括 encoder delay/flush）。
    // 这可以避免“flush 阶段写入早期时间戳导致 Foxglove 时间线拉长/黑屏”的问题（见 docs P2-2/T2-2）。
    EncodedFrameTimestamps enc_ts;
    enc_ts.v4l2_timestamp_ns = frame.timestamp_ns;
    enc_ts.mcap_timestamp_ns = mcap_timestamp_ns;
    enc_ts.embedded_timestamp_us = embedded_ts_us;
    enc_ts.embedded_timestamp_valid = embedded_ts_valid;
    enc_ts.frame_index = frame.frame_index;
    track.pending_timestamps.push_back(enc_ts);
    track.next_pts++;

    // Step 5: Drain H.265 packets and write to MCAP (timestamps come from per-camera FIFO)
    const auto drain_start = std::chrono::steady_clock::now();
    drain_encoder_packets(track, camera_id, frame.timestamp_ns, mcap_timestamp_ns, embedded_ts_us, embedded_ts_valid);
    const auto drain_end = std::chrono::steady_clock::now();
    track.stat_drain_us += static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(drain_end - drain_start).count());
    
    // Step 6: Write IMU samples to MCAP
    if (!imu_samples.empty()) {
        // Align IMU timeline to the same MCAP time axis used by video messages.
        write_imu_samples_to_mcap(imu_samples, track, mcap_timestamp_ns, embedded_ts_us, embedded_ts_valid);
    }
    
    if (need_unref_frame) {
        av_frame_unref(need_unref_frame);
    }
    
    if (frame.data) {
        delete[] frame.data;
        frame.data = nullptr;
    }
    
    return true;
}

void VideoEncoder::drain_encoder_packets(CameraTrack& track, int camera_id,
                                        uint64_t fallback_v4l2_timestamp_ns,
                                        uint64_t fallback_mcap_timestamp_ns,
                                        uint64_t fallback_embedded_timestamp_us,
                                        bool fallback_embedded_timestamp_valid) {
    if (!track.encoder_ctx) {
        return;
    }

    AVPacket* out_pkt = av_packet_alloc();
    if (!out_pkt) {
        return;
    }

    AVPacket* bsf_in_pkt = nullptr;
    AVPacket* bsf_out_pkt = nullptr;
    std::vector<uint8_t> annexb_buf;
    if (track.hevc_bsf_ctx) {
        bsf_in_pkt = av_packet_alloc();
        bsf_out_pkt = av_packet_alloc();
        if (!bsf_in_pkt || !bsf_out_pkt) {
            LOG_WARN("Camera " + std::to_string(camera_id) +
                     " failed to allocate packets for hevc_mp4toannexb; disabling BSF");
            if (bsf_in_pkt) av_packet_free(&bsf_in_pkt);
            if (bsf_out_pkt) av_packet_free(&bsf_out_pkt);
            av_bsf_free(&track.hevc_bsf_ctx);
            track.hevc_bsf_ctx = nullptr;
        }
    }

    while (avcodec_receive_packet(track.encoder_ctx, out_pkt) == 0) {
        bool is_keyframe = (out_pkt->flags & AV_PKT_FLAG_KEY) != 0;

        uint64_t v4l2_timestamp_ns = fallback_v4l2_timestamp_ns;
        uint64_t mcap_timestamp_ns = fallback_mcap_timestamp_ns;
        uint64_t embedded_timestamp_us = fallback_embedded_timestamp_us;
        bool embedded_timestamp_valid = fallback_embedded_timestamp_valid;
        uint64_t frame_index = 0;

        if (!track.pending_timestamps.empty()) {
            EncodedFrameTimestamps ts = track.pending_timestamps.front();
            track.pending_timestamps.pop_front();
            v4l2_timestamp_ns = ts.v4l2_timestamp_ns;
            mcap_timestamp_ns = ts.mcap_timestamp_ns;
            embedded_timestamp_us = ts.embedded_timestamp_us;
            embedded_timestamp_valid = ts.embedded_timestamp_valid;
            frame_index = ts.frame_index;
        } else {
            // 理论上不应发生：每次 send_frame 都会 push 一条时间戳。
            // 兜底策略：保证时间线单调递增，避免 Foxglove 产生“长时间黑屏/时间线拉长”。
            const uint64_t interval_ns =
                (track.framerate > 0) ? (1000000000ULL / static_cast<uint64_t>(track.framerate)) : 0;
            const uint64_t interval_us =
                (track.framerate > 0) ? (1000000ULL / static_cast<uint64_t>(track.framerate)) : 0;

            if (interval_ns != 0) {
                if (track.last_v4l2_timestamp_ns != 0) {
                    v4l2_timestamp_ns = track.last_v4l2_timestamp_ns + interval_ns;
                }
                if (track.last_mcap_timestamp_ns != 0) {
                    mcap_timestamp_ns = track.last_mcap_timestamp_ns + interval_ns;
                }
                if (track.last_embedded_timestamp_valid && interval_us != 0) {
                    embedded_timestamp_us = track.last_embedded_timestamp_us + interval_us;
                    embedded_timestamp_valid = true;
                }
            } else {
                if (track.last_v4l2_timestamp_ns != 0) {
                    v4l2_timestamp_ns = track.last_v4l2_timestamp_ns;
                }
                if (track.last_mcap_timestamp_ns != 0) {
                    mcap_timestamp_ns = track.last_mcap_timestamp_ns;
                }
                if (track.last_embedded_timestamp_valid) {
                    embedded_timestamp_us = track.last_embedded_timestamp_us;
                    embedded_timestamp_valid = true;
                }
            }

            if (!track.timestamp_queue_underflow_logged) {
                LOG_WARN("Camera " + std::to_string(camera_id) +
                         " timestamp FIFO underflow while draining encoder packets; " +
                         "fallback timestamps are being used (timeline may be less accurate)");
                track.timestamp_queue_underflow_logged = true;
            }
        }

        track.last_v4l2_timestamp_ns = v4l2_timestamp_ns;
        track.last_mcap_timestamp_ns = mcap_timestamp_ns;
        if (embedded_timestamp_valid) {
            track.last_embedded_timestamp_us = embedded_timestamp_us;
            track.last_embedded_timestamp_valid = true;
        }

        // Keep msg.sequence monotonic per camera: increment once per encoded packet written.
        // The frame_index is only for debugging and isn't stored in the Foxglove schema.
        (void)frame_index;

        // Foxglove 需要 AnnexB（start codes）。当输出为 length-prefixed（常见于 hevc_rkmpp）时，用 BSF 转换。
        // 另外：部分编码器会把 VPS/SPS/PPS 放在 extradata，导致关键帧 packet 本身不包含参数集。
        // 经验：仅靠“是否 start code”判断 AnnexB 容易误判（length prefix 恰好为 00 00 01xx），会导致播放器解码花屏/色彩异常。
        // 因此：只要启用了 BSF，就对每个 packet 都尝试一次；BSF 输出看起来像合法 AnnexB 时才采用，否则回退原始 packet。
        const uint8_t* payload_data = out_pkt->data;
        size_t payload_size = static_cast<size_t>(out_pkt->size);
        if (track.hevc_bsf_ctx && bsf_in_pkt && bsf_out_pkt && payload_data && payload_size > 0) {
            annexb_buf.clear();

            av_packet_unref(bsf_in_pkt);
            if (av_packet_ref(bsf_in_pkt, out_pkt) == 0) {
                int ret = av_bsf_send_packet(track.hevc_bsf_ctx, bsf_in_pkt);
                av_packet_unref(bsf_in_pkt);

                if (ret >= 0) {
                    while ((ret = av_bsf_receive_packet(track.hevc_bsf_ctx, bsf_out_pkt)) == 0) {
                        annexb_buf.insert(annexb_buf.end(),
                                          bsf_out_pkt->data,
                                          bsf_out_pkt->data + bsf_out_pkt->size);
                        av_packet_unref(bsf_out_pkt);
                    }
                }
            }

            // Accept BSF output only if it looks like sane HEVC AnnexB.
            if (!annexb_buf.empty() &&
                starts_with_annexb_start_code_hevc_sane(annexb_buf.data(), annexb_buf.size())) {
                payload_data = annexb_buf.data();
                payload_size = annexb_buf.size();
            }
        }

        // 最终兜底：如果关键帧仍然缺 VPS/SPS/PPS，Foxglove/WebCodecs 可能无法初始化解码器。
        // 只打印一次，避免刷屏。
        if (is_keyframe &&
            starts_with_annexb_start_code_hevc_sane(payload_data, payload_size) &&
            !hevc_annexb_has_vps_sps_pps(payload_data, payload_size) &&
            !track.hevc_missing_param_sets_logged) {
            LOG_WARN("Camera " + std::to_string(camera_id) +
                     " keyframe HEVC packet missing VPS/SPS/PPS; Foxglove may fail to decode. "
                     "Consider checking encoder extradata/BSF behavior.");
            track.hevc_missing_param_sets_logged = true;
        }

        write_video_frame_to_mcap(track, payload_data, payload_size,
                                  mcap_timestamp_ns,
                                  v4l2_timestamp_ns,
                                  embedded_timestamp_us,
                                  embedded_timestamp_valid,
                                  is_keyframe);
        track.frame_count++;

        av_packet_unref(out_pkt);
    }

    if (bsf_in_pkt) av_packet_free(&bsf_in_pkt);
    if (bsf_out_pkt) av_packet_free(&bsf_out_pkt);
    av_packet_free(&out_pkt);
}

uint64_t VideoEncoder::embedded_timestamp_to_publish_time_ns(CameraTrack& track,
                                                            uint64_t mcap_timestamp_ns,
                                                            uint64_t embedded_timestamp_us,
                                                            bool embedded_timestamp_valid) {
    // Strategy A:
    // - Keep logTime/message-body timestamp on the stable MCAP time axis for playback/seek.
    // - Store embedded time as publishTime for offline alignment (may be non-monotonic).
    if (!use_embedded_publish_time_) {
        return mcap_timestamp_ns;
    }
    if (!embedded_timestamp_valid) {
        return mcap_timestamp_ns;
    }

    const uint32_t us32 = static_cast<uint32_t>(embedded_timestamp_us);

    // Track wrap/continuity once per session per camera.
    if (!track.embedded_epoch_initialized) {
        track.embedded_epoch_initialized = true;
        track.embedded_epoch_wrap_count = 0;
        track.embedded_epoch_last_us32 = us32;
        track.embedded_epoch_offset_ns = 0;
        if (embedded_publish_time_anchored_) {
            // Anchored mode: make publishTime "epoch-ish" by aligning the embedded counter to logTime at the first frame.
            track.embedded_epoch_offset_ns =
                static_cast<int64_t>(mcap_timestamp_ns) -
                static_cast<int64_t>(static_cast<uint64_t>(us32) * 1000ULL);
        }
    } else {
        // Recording is <= 1h, so 32-bit us wrap (~71.6min) is unlikely but still possible.
        // Detect wrap only when crossing the boundary to avoid misclassifying decode glitches as wrap.
        if (track.embedded_epoch_last_us32 > 0xF0000000U && us32 < 0x0FFFFFFFU) {
            track.embedded_epoch_wrap_count++;
        }
        track.embedded_epoch_last_us32 = us32;
    }

    const uint64_t ext_us =
        (track.embedded_epoch_wrap_count << 32) + static_cast<uint64_t>(us32);
    const uint64_t base_ns = ext_us * 1000ULL;
    if (!embedded_publish_time_anchored_) {
        return base_ns;
    }

    const int64_t out = static_cast<int64_t>(base_ns) + track.embedded_epoch_offset_ns;
    return (out < 0) ? 0ULL : static_cast<uint64_t>(out);
}

void VideoEncoder::write_video_frame_to_mcap(CameraTrack& track, const uint8_t* h265_data, size_t h265_size,
                                             uint64_t mcap_timestamp_ns,
                                             uint64_t v4l2_timestamp_ns,
                                             uint64_t embedded_timestamp_us,
                                             bool embedded_timestamp_valid,
                                             bool is_keyframe) {
    const int camera_id = track.camera_id;

    // Debug: dump raw HEVC bytestream as-is (after BSF if enabled).
    if (track.dump_h265_file && track.dump_h265_file->is_open() && h265_data && h265_size > 0) {
        track.dump_h265_file->write(reinterpret_cast<const char*>(h265_data),
                                    static_cast<std::streamsize>(h265_size));
        track.dump_h265_bytes += static_cast<uint64_t>(h265_size);
        // Avoid excessive fsync; just flush occasionally.
        if ((track.dump_h265_bytes & ((1u << 20) - 1)) < h265_size) {  // ~every 1MiB boundary
            track.dump_h265_file->flush();
        }
    }
    
    // Create Foxglove CompressedVideo message
    FoxgloveCompressedVideo video_msg;
    // Foxglove 播放/时间轴：保持与 MCAP logTime 一致的时间基（Unix epoch ns），避免时间轴异常。
    // 嵌入区解析得到的“真实时间戳”（二维码/embedded）写入 MCAP publishTime（以及 timestamp_map payload）供离线对齐使用。
    video_msg.timestamp = mcap_timestamp_ns;
    video_msg.frame_id = "camera_" + std::to_string(camera_id);
    
    // 直接写编码器输出的 H.265 NAL bytestream（期望 AnnexB + start codes）。
    // 关键帧参数集（VPS/SPS/PPS）由编码器/BSF 保证；若仍缺失，会在 drain_encoder_packets 里输出告警。
    (void)is_keyframe;
    video_msg.data.assign(h265_data, h265_data + h265_size);
    video_msg.format = "h265";
    
    std::string serialized = video_msg.serialize_protobuf();

    // Per-frame timestamp mapping (video message <-> embedded timestamp)
    // Schema: cyber_cap.VideoTimestampMap (jsonschema)
    std::string ts_map_json;
    ts_map_json.reserve(200);
    ts_map_json.append("{\"camera_id\":");
    ts_map_json.append(std::to_string(camera_id));
    ts_map_json.append(",\"frame_id\":\"camera_");
    ts_map_json.append(std::to_string(camera_id));
    ts_map_json.append("\",\"video_sequence\":");
    ts_map_json.append(std::to_string(track.frame_count));
    ts_map_json.append(",\"v4l2_timestamp_ns\":");
    ts_map_json.append(std::to_string(v4l2_timestamp_ns));
    ts_map_json.append(",\"mcap_timestamp_ns\":");
    ts_map_json.append(std::to_string(mcap_timestamp_ns));
    ts_map_json.append(",\"embedded_timestamp_us\":");
    ts_map_json.append(std::to_string(embedded_timestamp_us));
    ts_map_json.append(",\"embedded_timestamp_valid\":");
    ts_map_json.append(embedded_timestamp_valid ? "true" : "false");
    ts_map_json.append("}");
    
    // Write to MCAP
    const uint64_t publish_time_ns = embedded_timestamp_to_publish_time_ns(
        track, mcap_timestamp_ns, embedded_timestamp_us, embedded_timestamp_valid);

    mcap::Message msg;
    msg.channelId = track.video_channel_id;
    msg.sequence = track.frame_count;
    // 重要：logTime 用于播放器时间轴/seek；publishTime 存放嵌入区时间（可能非单调），不参与时间轴。
    msg.logTime = mcap_timestamp_ns;
    msg.publishTime = publish_time_ns;
    msg.data = reinterpret_cast<const std::byte*>(serialized.data());
    msg.dataSize = serialized.size();

    mcap::Message map_msg;
    map_msg.channelId = track.timestamp_map_channel_id;
    map_msg.sequence = track.frame_count;
    map_msg.logTime = mcap_timestamp_ns;
    map_msg.publishTime = publish_time_ns;
    map_msg.data = reinterpret_cast<const std::byte*>(ts_map_json.data());
    map_msg.dataSize = ts_map_json.size();
    
    const auto write_start = std::chrono::steady_clock::now();
    mcap::Status status_map;
    mcap::Status status_video;
    {
        std::lock_guard<std::mutex> lock(mcap_write_mutex_);
        // Write mapping first so tools can join by (channelId, sequence) if desired.
        if (track.timestamp_map_channel_id != 0) {
            status_map = mcap_writer_->write(map_msg);
        }
        status_video = mcap_writer_->write(msg);
    }
    const auto write_end = std::chrono::steady_clock::now();
    track.stat_mcap_write_us += static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(write_end - write_start).count());
    if (track.timestamp_map_channel_id != 0 && !status_map.ok()) {
        LOG_ERROR("Failed to write timestamp_map to MCAP: " + status_map.message);
    }
    if (!status_video.ok()) {
        LOG_ERROR("Failed to write video frame to MCAP: " + status_video.message);
    } else {
        bytes_written_.fetch_add(h265_size, std::memory_order_relaxed);
    }
}

void VideoEncoder::write_imu_samples_to_mcap(const std::vector<IMUData>& imu_samples, CameraTrack& track,
                                             uint64_t frame_mcap_timestamp_ns,
                                             uint64_t frame_embedded_timestamp_us,
                                             bool frame_embedded_timestamp_valid) {
    static uint32_t imu_seq = 0;  // Sequence counter for IMU messages

    const uint64_t frame_publish_time_ns = embedded_timestamp_to_publish_time_ns(
        track, frame_mcap_timestamp_ns, frame_embedded_timestamp_us, frame_embedded_timestamp_valid);
    
    for (const auto& imu : imu_samples) {
        SensorMsgsImu imu_msg;
        
        // Align IMU to the same MCAP time axis (for Foxglove timeline stability).
        // If embedded timestamp is available, preserve per-sample delta relative to the frame sync timestamp.
        uint64_t imu_time_ns = frame_mcap_timestamp_ns;
        if (frame_embedded_timestamp_valid) {
            const uint32_t imu_us = static_cast<uint32_t>(imu.timestamp_us);
            const uint32_t frame_us = static_cast<uint32_t>(frame_embedded_timestamp_us);
            const int32_t delta_us = static_cast<int32_t>(imu_us - frame_us);
            int64_t aligned = static_cast<int64_t>(frame_mcap_timestamp_ns) + static_cast<int64_t>(delta_us) * 1000LL;
            if (aligned < 0) {
                aligned = 0;
            }
            imu_time_ns = static_cast<uint64_t>(aligned);
        }

        // publishTime carries embedded time (epoch-ish ns) for offline alignment; it does not affect the playback timeline.
        uint64_t imu_publish_time_ns = frame_publish_time_ns;
        if (frame_embedded_timestamp_valid) {
            const uint32_t imu_us = static_cast<uint32_t>(imu.timestamp_us);
            const uint32_t frame_us = static_cast<uint32_t>(frame_embedded_timestamp_us);
            const int32_t delta_us = static_cast<int32_t>(imu_us - frame_us);
            int64_t pub_aligned = static_cast<int64_t>(frame_publish_time_ns) + static_cast<int64_t>(delta_us) * 1000LL;
            if (pub_aligned < 0) {
                pub_aligned = 0;
            }
            imu_publish_time_ns = static_cast<uint64_t>(pub_aligned);
        }

        // Header
        imu_msg.header.seq = imu_seq++;
        imu_msg.header.stamp = imu_time_ns;
        imu_msg.header.frame_id = "imu_front";
        
        // Orientation - not available, set to identity quaternion with unknown covariance
        imu_msg.orientation.x = 0.0;
        imu_msg.orientation.y = 0.0;
        imu_msg.orientation.z = 0.0;
        imu_msg.orientation.w = 1.0;
        
        // Set orientation covariance to -1 (unknown per ROS convention)
        imu_msg.orientation_covariance[0] = -1.0;
        for (int i = 1; i < 9; i++) {
            imu_msg.orientation_covariance[i] = 0.0;
        }
        
        // Angular velocity (rad/s)
        imu_msg.angular_velocity.x = imu.gyro_x;
        imu_msg.angular_velocity.y = imu.gyro_y;
        imu_msg.angular_velocity.z = imu.gyro_z;
        
        // Set angular velocity covariance to 0 (unknown - could be configured)
        for (int i = 0; i < 9; i++) {
            imu_msg.angular_velocity_covariance[i] = 0.0;
        }
        
        // Linear acceleration (m/s²)
        imu_msg.linear_acceleration.x = imu.accel_x;
        imu_msg.linear_acceleration.y = imu.accel_y;
        imu_msg.linear_acceleration.z = imu.accel_z;
        
        // Set linear acceleration covariance to 0 (unknown - could be configured)
        for (int i = 0; i < 9; i++) {
            imu_msg.linear_acceleration_covariance[i] = 0.0;
        }
        
        std::string serialized = imu_msg.serialize_json();
        
        mcap::Message msg;
        msg.channelId = imu_channel_id_;
        msg.sequence = imu_msg.header.seq;
        msg.logTime = imu_time_ns;
        msg.publishTime = imu_publish_time_ns;
        msg.data = reinterpret_cast<const std::byte*>(serialized.data());
        msg.dataSize = serialized.size();
        
        std::lock_guard<std::mutex> lock(mcap_write_mutex_);
        auto status = mcap_writer_->write(msg);
        if (!status.ok()) {
            LOG_ERROR("Failed to write IMU sample to MCAP: " + status.message);
        }
    }
}

void VideoEncoder::finalize_output() {
    LOG_INFO("Finalizing MCAP output...");

    if (!mcap_writer_) {
        LOG_WARN("MCAP writer not initialized, nothing to finalize");
        return;
    }

    // Flush encoders - send NULL frame to get remaining packets
    for (auto& [camera_id, track] : camera_tracks_) {
        if (track.encoder_ctx) {
            avcodec_send_frame(track.encoder_ctx, nullptr);

            // Drain remaining packets using the per-camera timestamp FIFO.
            // IMPORTANT: Do NOT write packets with synthetic/zero timestamps here,
            // otherwise Foxglove timeline can be stretched and show black screen at the beginning.
            drain_encoder_packets(track, camera_id,
                                 track.last_v4l2_timestamp_ns,
                                 track.last_mcap_timestamp_ns,
                                 track.last_embedded_timestamp_us,
                                 track.last_embedded_timestamp_valid);

            if (!track.pending_timestamps.empty()) {
                LOG_WARN("Camera " + std::to_string(camera_id) +
                         " encoder flushed but timestamp FIFO still has " +
                         std::to_string(track.pending_timestamps.size()) +
                         " entries; dropping them");
                track.pending_timestamps.clear();
            }
        }
    }

    // Close MCAP writer
    mcap_writer_->close();
    LOG_INFO("MCAP file closed");

    // Log statistics and cleanup each camera track
    for (auto& [camera_id, track] : camera_tracks_) {
        LOG_INFO("Camera " + std::to_string(camera_id) + ": " +
                 std::to_string(track.frame_count) + " frames encoded (" +
                 std::to_string(track.input_width) + "x" + std::to_string(track.input_height) +
                 " -> " + std::to_string(track.width) + "x" + std::to_string(track.height) +
                 " HEVC @ " + std::to_string(track.bitrate_mbps) + " Mbps)");

        cleanup_camera_track(track);
    }

    LOG_INFO("MCAP output finalized: " + current_output_file_);
    LOG_INFO("Total frame count: " + std::to_string(frame_count_.load(std::memory_order_relaxed)));
}

}
