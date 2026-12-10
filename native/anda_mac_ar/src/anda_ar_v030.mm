#import <AVFoundation/AVFoundation.h>
#import <Cocoa/Cocoa.h>
#import <CoreGraphics/CoreGraphics.h>
#import <IOKit/IOKitLib.h>
#import <IOKit/usb/IOUSBLib.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "viture_camera_provider.h"
#include "viture_device_carina.h"
#include "viture_glasses_provider.h"
#include "viture_protocol_public.h"
#include "viture_result.h"

struct Vec3 {
    float x, y, z;
};

struct Quad3D {
    Vec3 v[4];
    float opacity;
};

struct LineSeg3D {
    Vec3 a, b;
};

struct Mat3 {
    float m[9]; // row-major
};

static inline uint64_t steady_now_ns() {
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
}

static Mat3 quat_to_mat3(float qw, float qx, float qy, float qz) {
    float n = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
    if (n > 1e-6f) {
        qw /= n; qx /= n; qy /= n; qz /= n;
    } else {
        qw = 1.0f; qx = qy = qz = 0.0f;
    }
    float xx = qx * qx, yy = qy * qy, zz = qz * qz;
    float xy = qx * qy, xz = qx * qz, yz = qy * qz;
    float wx = qw * qx, wy = qw * qy, wz = qw * qz;
    Mat3 r{};
    r.m[0] = 1.0f - 2.0f * (yy + zz);
    r.m[1] = 2.0f * (xy - wz);
    r.m[2] = 2.0f * (xz + wy);
    r.m[3] = 2.0f * (xy + wz);
    r.m[4] = 1.0f - 2.0f * (xx + zz);
    r.m[5] = 2.0f * (yz - wx);
    r.m[6] = 2.0f * (xz - wy);
    r.m[7] = 2.0f * (yz + wx);
    r.m[8] = 1.0f - 2.0f * (xx + yy);
    return r;
}

static Mat3 mat3_mul(const Mat3& a, const Mat3& b) {
    Mat3 c{};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            c.m[i * 3 + j] = a.m[i * 3 + 0] * b.m[0 * 3 + j]
                           + a.m[i * 3 + 1] * b.m[1 * 3 + j]
                           + a.m[i * 3 + 2] * b.m[2 * 3 + j];
        }
    }
    return c;
}

static Vec3 mat3_mul_vec(const Mat3& r, Vec3 v) {
    return {
        r.m[0] * v.x + r.m[1] * v.y + r.m[2] * v.z,
        r.m[3] * v.x + r.m[4] * v.y + r.m[5] * v.z,
        r.m[6] * v.x + r.m[7] * v.y + r.m[8] * v.z
    };
}

static Vec3 mat3_transpose_mul_vec(const Mat3& r, Vec3 v) {
    return {
        r.m[0] * v.x + r.m[3] * v.y + r.m[6] * v.z,
        r.m[1] * v.x + r.m[4] * v.y + r.m[7] * v.z,
        r.m[2] * v.x + r.m[5] * v.y + r.m[8] * v.z
    };
}

static Mat3 rot_x(float rad) {
    float c = std::cos(rad), s = std::sin(rad);
    return {{ 1, 0, 0, 0, c, -s, 0, s, c }};
}

static Mat3 rot_y(float rad) {
    float c = std::cos(rad), s = std::sin(rad);
    return {{ c, 0, s, 0, 1, 0, -s, 0, c }};
}

static Mat3 rot_z(float rad) {
    float c = std::cos(rad), s = std::sin(rad);
    return {{ c, -s, 0, s, c, 0, 0, 0, 1 }};
}

static void mat3_to_quat(const Mat3& r, float out_q[4]) {
    float tr = r.m[0] + r.m[4] + r.m[8];
    float qw, qx, qy, qz;
    if (tr > 0.0f) {
        float s = std::sqrt(tr + 1.0f) * 2.0f;
        qw = 0.25f * s;
        qx = (r.m[7] - r.m[5]) / s;
        qy = (r.m[2] - r.m[6]) / s;
        qz = (r.m[3] - r.m[1]) / s;
    } else if (r.m[0] > r.m[4] && r.m[0] > r.m[8]) {
        float s = std::sqrt(1.0f + r.m[0] - r.m[4] - r.m[8]) * 2.0f;
        qw = (r.m[7] - r.m[5]) / s;
        qx = 0.25f * s;
        qy = (r.m[1] + r.m[3]) / s;
        qz = (r.m[2] + r.m[6]) / s;
    } else if (r.m[4] > r.m[8]) {
        float s = std::sqrt(1.0f + r.m[4] - r.m[0] - r.m[8]) * 2.0f;
        qw = (r.m[2] - r.m[6]) / s;
        qx = (r.m[1] + r.m[3]) / s;
        qy = 0.25f * s;
        qz = (r.m[5] + r.m[7]) / s;
    } else {
        float s = std::sqrt(1.0f + r.m[8] - r.m[0] - r.m[4]) * 2.0f;
        qw = (r.m[3] - r.m[1]) / s;
        qx = (r.m[2] + r.m[6]) / s;
        qy = (r.m[5] + r.m[7]) / s;
        qz = 0.25f * s;
    }
    out_q[0] = qw; out_q[1] = qx; out_q[2] = qy; out_q[3] = qz;
}

struct AppConfig {
    double duration_sec = 0.0;
    int render_hz = 60;
    int pose_hz = 60;
    int brightness = 1;
    float eye_height = 1.55f;
    float hfov_deg = 44.5f;
    float cx_offset_px = 0.0f;
    float cy_offset_px = 0.0f;
    float pitch_offset_deg = 0.0f;
    float yaw_offset_deg = 0.0f;
    float roll_offset_deg = 0.0f;
    double predict_ms = 12.0;
    bool show_hud = false;
    bool diag_anchor = false;
    bool windowed = false;
    bool allow_builtin = false;
    bool use_rgb_cam = false;
    bool authorize_camera_only = false;
    int udp_out_port = 50051;
    int udp_in_port = 50052;
    int rgb_tcp_port = 50053;
    int rgb_fps = 15;
    std::string cache_dir;
    std::string save_rgb_path;
    std::string log_file_path;
};

struct RgbFrameBuffer {
    std::mutex mtx;
    std::condition_variable cv;
    std::vector<uint8_t> jpeg;
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t seq = 0;
    uint64_t sdk_ts_ns = 0;
    uint64_t capture_mono_ns = 0;
    uint64_t frame_gen = 0;
};

struct SharedState {
    std::mutex mtx;
    float raw_pose[7] = {0, 0, 0, 1, 0, 0, 0};
    float rel_pose[7] = {0, 0, 0, 1, 0, 0, 0};
    float render_rel_pose[7] = {0, 0, 0, 1, 0, 0, 0};
    int pose_status = 1;
    bool ref_init = false;
    bool ref_locked_stable = false;
    Vec3 pos_ref{0, 0, 0};
    float yaw_ref = 0.0f;
    uint64_t recenter_gen = 1;
    bool recenter_req = false;
    std::string hud_banner = "ANDA V0.3.0";
    std::atomic<uint64_t> pose_seq{0};

    float last_imu[6] = {0, 0, 0, 0, 0, 0};
    double last_imu_ts = 0.0;
    double imu_acc_sum[3] = {0.0, 0.0, 0.0};
    double imu_gyr_sq_sum = 0.0;
    double imu_jerk_max = 0.0;
    uint32_t imu_agg_count = 0;
    float imu_prev_acc[3] = {0.0f, 0.0f, 0.0f};
    uint64_t imu_prev_ns = 0;
    int stereo_w = 0;
    int stereo_h = 0;
    double stereo_mean_l = 0.0;
    double stereo_mean_r = 0.0;

    std::atomic<uint64_t> pose_poll_ok{0};
    std::atomic<uint64_t> pose_poll_stable{0};
    std::atomic<uint64_t> pose_poll_err{0};
    std::atomic<uint64_t> pose_cb_count{0};
    std::atomic<uint64_t> vsync_cb_count{0};
    std::atomic<uint64_t> imu_cb_count{0};
    std::atomic<uint64_t> stereo_cb_count{0};
    std::atomic<uint64_t> rgb_cb_count{0};
    std::atomic<uint64_t> rgb_tcp_sent{0};
    std::atomic<uint64_t> udp_tx_count{0};
    std::atomic<uint64_t> udp_tx_err{0};
    std::atomic<uint64_t> udp_rx_count{0};
    std::atomic<uint64_t> render_frames{0};

    std::vector<Quad3D> ext_quads;
    std::vector<LineSeg3D> ext_lines;
    uint64_t ext_gen = 0;
    std::chrono::steady_clock::time_point ext_tp{};
    bool has_ext_scene = false;
};

static AppConfig g_cfg;
static SharedState g_state;
static RgbFrameBuffer g_rgb;
static std::atomic<bool> g_running{true};
static std::atomic<int> g_exit_code{0};
static std::mutex g_log_mtx;
static FILE* g_log_fp = nullptr;
static std::chrono::steady_clock::time_point g_log_t0 = std::chrono::steady_clock::now();

static void open_native_log(const std::string& path) {
    std::lock_guard<std::mutex> lk(g_log_mtx);
    g_log_t0 = std::chrono::steady_clock::now();
    if (path.empty()) return;
    std::error_code ec;
    auto parent = std::filesystem::path(path).parent_path();
    if (!parent.empty()) std::filesystem::create_directories(parent, ec);
    g_log_fp = std::fopen(path.c_str(), "w");
    if (g_log_fp) {
        setvbuf(g_log_fp, nullptr, _IOLBF, 0);
    }
}

static void close_native_log() {
    std::lock_guard<std::mutex> lk(g_log_mtx);
    if (g_log_fp) {
        std::fflush(g_log_fp);
        std::fclose(g_log_fp);
        g_log_fp = nullptr;
    }
}

static void ar_log(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
static void ar_log(const char* fmt, ...) {
    char msg[2048];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);

    double elapsed_s = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - g_log_t0).count();

    std::lock_guard<std::mutex> lk(g_log_mtx);
    std::printf("[+%7.3fs] %s\n", elapsed_s, msg);
    std::fflush(stdout);
    if (g_log_fp) {
        std::fprintf(g_log_fp, "[+%7.3fs] %s\n", elapsed_s, msg);
        std::fflush(g_log_fp);
    }
}

static void sdk_log_hook(int level, const char* tag, const char* message) {
    double elapsed_s = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - g_log_t0).count();
    const char* safe_tag = tag ? tag : "sdk";
    const char* safe_msg = message ? message : "";

    std::lock_guard<std::mutex> lk(g_log_mtx);
    if (g_log_fp) {
        std::fprintf(g_log_fp, "[+%7.3fs] [SDK L%d %s] %s\n", elapsed_s, level, safe_tag, safe_msg);
        std::fflush(g_log_fp);
    }
    if (level <= 1) {
        std::fprintf(stderr, "[+%7.3fs] [SDK L%d %s] %s\n", elapsed_s, level, safe_tag, safe_msg);
        std::fflush(stderr);
    }
}

static void sig_handler(int) {
    g_running = false;
}

static void state_cb(int state_id, int value) {
    ar_log("  [StateCB] id=%d val=%d", state_id, value);
}

static void pose_cb(float* /*pose*/, double /*timestamp*/) {
    g_state.pose_cb_count++;
}

static void vsync_cb(double /*timestamp*/) {
    g_state.vsync_cb_count++;
}

static void imu_cb(float* imu, double ts) {
    g_state.imu_cb_count++;
    if (!imu) return;
    const uint64_t now_ns = steady_now_ns();
    std::lock_guard<std::mutex> lk(g_state.mtx);
    std::memcpy(g_state.last_imu, imu, sizeof(float) * 6);
    g_state.last_imu_ts = ts;
    if (std::isfinite(imu[0]) && std::isfinite(imu[1]) && std::isfinite(imu[2]) &&
        std::isfinite(imu[3]) && std::isfinite(imu[4]) && std::isfinite(imu[5])) {
        g_state.imu_acc_sum[0] += imu[0];
        g_state.imu_acc_sum[1] += imu[1];
        g_state.imu_acc_sum[2] += imu[2];
        double g2 = static_cast<double>(imu[3]) * imu[3]
                  + static_cast<double>(imu[4]) * imu[4]
                  + static_cast<double>(imu[5]) * imu[5];
        g_state.imu_gyr_sq_sum += g2;
        if (g_state.imu_prev_ns != 0) {
            double dt = static_cast<double>(now_ns - g_state.imu_prev_ns) * 1e-9;
            if (dt >= 0.0002 && dt <= 0.05) {
                double dx = static_cast<double>(imu[0]) - g_state.imu_prev_acc[0];
                double dy = static_cast<double>(imu[1]) - g_state.imu_prev_acc[1];
                double dz = static_cast<double>(imu[2]) - g_state.imu_prev_acc[2];
                double j = std::sqrt(dx * dx + dy * dy + dz * dz) / dt;
                if (j > g_state.imu_jerk_max) {
                    g_state.imu_jerk_max = j;
                }
            }
        }
        g_state.imu_prev_acc[0] = imu[0];
        g_state.imu_prev_acc[1] = imu[1];
        g_state.imu_prev_acc[2] = imu[2];
        g_state.imu_prev_ns = now_ns;
        g_state.imu_agg_count++;
    }
}

static double sample_mean_u8(const uint8_t* ptr, int w, int h) {
    if (!ptr || w <= 0 || h <= 0) return 0.0;
    int total = w * h;
    int step = total > 1024 ? (total / 1024) : 1;
    uint64_t sum = 0;
    uint64_t cnt = 0;
    for (int i = 0; i < total; i += step) {
        sum += ptr[i];
        cnt++;
    }
    return cnt > 0 ? static_cast<double>(sum) / static_cast<double>(cnt) : 0.0;
}

static void stereo_cb(char* l0, char* r0, char* /*l1*/, char* /*r1*/,
                      double /*ts*/, int w, int h) {
    uint64_t n = ++g_state.stereo_cb_count;
    if (n == 1 || (n % 30) == 0) {
        double ml = sample_mean_u8(reinterpret_cast<const uint8_t*>(l0), w, h);
        double mr = sample_mean_u8(reinterpret_cast<const uint8_t*>(r0), w, h);
        std::lock_guard<std::mutex> lk(g_state.mtx);
        g_state.stereo_w = w;
        g_state.stereo_h = h;
        g_state.stereo_mean_l = ml;
        g_state.stereo_mean_r = mr;
    }
}

static void rgb_cb(const XRCameraFrame* frame, void* /*user_data*/) {
    if (!frame || frame->format != XR_CAMERA_FORMAT_MJPEG || !frame->data || frame->size == 0) {
        return;
    }
    const uint64_t cap_ns = steady_now_ns();
    {
        std::lock_guard<std::mutex> lk(g_rgb.mtx);
        g_rgb.jpeg.assign(frame->data, frame->data + frame->size);
        g_rgb.width = frame->width;
        g_rgb.height = frame->height;
        g_rgb.seq = frame->sequence;
        g_rgb.sdk_ts_ns = frame->timestamp;
        g_rgb.capture_mono_ns = cap_ns;
        g_rgb.frame_gen++;
    }
    g_state.rgb_cb_count++;
    g_rgb.cv.notify_all();
}

static bool extract_float_array_for_key(
    const char* buf, size_t len, const char* key_literal, std::vector<float>& out_nums
) {
    out_nums.clear();
    const char* end = buf + len;
    const char* key = std::strstr(buf, key_literal);
    if (!key || key >= end) return false;
    const char* colon = std::strchr(key + std::strlen(key_literal), ':');
    if (!colon || colon >= end) return false;
    const char* p = colon + 1;
    while (p < end && (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r')) ++p;
    if (p >= end || *p != '[') return false;

    int depth = 0;
    out_nums.reserve(256);
    while (p < end) {
        char c = *p;
        if (c == '[') {
            depth++;
            ++p;
            continue;
        }
        if (c == ']') {
            depth--;
            ++p;
            if (depth <= 0) return true;
            continue;
        }
        if ((c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.') {
            char* next = nullptr;
            float v = std::strtof(p, &next);
            if (next != p && std::isfinite(v)) {
                out_nums.push_back(v);
                p = next;
                continue;
            }
        }
        ++p;
    }
    return false;
}

static bool extract_uint64_for_key(const char* buf, size_t len, const char* key_literal, uint64_t& out_val) {
    const char* end = buf + len;
    const char* key = std::strstr(buf, key_literal);
    if (!key || key >= end) return false;
    const char* colon = std::strchr(key + std::strlen(key_literal), ':');
    if (!colon || colon >= end) return false;
    const char* p = colon + 1;
    while (p < end && (*p == ' ' || *p == '\t')) ++p;
    if (p >= end || *p < '0' || *p > '9') return false;
    char* next = nullptr;
    unsigned long long val = std::strtoull(p, &next, 10);
    if (next == p) return false;
    out_val = static_cast<uint64_t>(val);
    return true;
}

static bool extract_float_for_key(const char* buf, size_t len, const char* key_literal, float& out_val) {
    const char* end = buf + len;
    const char* key = std::strstr(buf, key_literal);
    if (!key || key >= end) return false;
    const char* colon = std::strchr(key + std::strlen(key_literal), ':');
    if (!colon || colon >= end) return false;
    const char* p = colon + 1;
    while (p < end && (*p == ' ' || *p == '\t')) ++p;
    if (p >= end) return false;
    char* next = nullptr;
    float v = std::strtof(p, &next);
    if (next == p || !std::isfinite(v)) return false;
    out_val = v;
    return true;
}

static bool extract_string_for_key(const char* buf, size_t len, const char* key_literal, std::string& out_str) {
    out_str.clear();
    const char* end = buf + len;
    const char* key = std::strstr(buf, key_literal);
    if (!key || key >= end) return false;
    const char* colon = std::strchr(key + std::strlen(key_literal), ':');
    if (!colon || colon >= end) return false;
    const char* p = colon + 1;
    while (p < end && (*p == ' ' || *p == '\t')) ++p;
    if (p >= end || *p != '"') return false;
    ++p;
    while (p < end && *p != '"' && out_str.size() < 96) {
        if (*p == '\\' && (p + 1) < end) {
            ++p;
        }
        out_str.push_back(*p);
        ++p;
    }
    return p < end && *p == '"';
}

struct OpticsUpdateCmd {
    bool has_hfov = false;
    float hfov = 0.0f;
    bool has_pitch = false;
    float pitch_offset_deg = 0.0f;
    bool has_yaw = false;
    float yaw_offset_deg = 0.0f;
    bool has_roll = false;
    float roll_offset_deg = 0.0f;
    bool has_cx = false;
    float cx_offset_px = 0.0f;
    bool has_cy = false;
    float cy_offset_px = 0.0f;
};

static bool parse_scene_or_cmd_json(
    const char* buf,
    size_t len,
    bool& out_is_cmd,
    std::string& out_cmd,
    bool& out_flag_val,
    std::string& out_text_val,
    OpticsUpdateCmd& out_optics,
    uint64_t& out_gen,
    std::vector<Quad3D>& out_quads,
    std::vector<LineSeg3D>& out_lines
) {
    out_is_cmd = false;
    out_cmd.clear();
    out_flag_val = false;
    out_text_val.clear();
    out_optics = OpticsUpdateCmd{};
    out_gen = 0;
    out_quads.clear();
    out_lines.clear();

    if (const char* cmd_key = std::strstr(buf, "\"cmd\"")) {
        (void)cmd_key;
        if (std::strstr(buf, "\"recenter\"")) {
            out_is_cmd = true;
            out_cmd = "recenter";
            return true;
        }
        if (std::strstr(buf, "\"hud\"")) {
            out_is_cmd = true;
            out_cmd = "hud";
            out_flag_val = (std::strstr(buf, "true") != nullptr);
            return true;
        }
        if (std::strstr(buf, "\"diag_anchor\"")) {
            out_is_cmd = true;
            out_cmd = "diag_anchor";
            out_flag_val = (std::strstr(buf, "true") != nullptr);
            return true;
        }
        if (std::strstr(buf, "\"banner\"")) {
            out_is_cmd = true;
            out_cmd = "banner";
            extract_string_for_key(buf, len, "\"text\"", out_text_val);
            return true;
        }
        if (std::strstr(buf, "\"quit\"")) {
            out_is_cmd = true;
            out_cmd = "quit";
            return true;
        }
        if (std::strstr(buf, "\"optics\"")) {
            out_is_cmd = true;
            out_cmd = "optics";
            out_optics.has_hfov = extract_float_for_key(buf, len, "\"hfov\"", out_optics.hfov);
            out_optics.has_pitch = extract_float_for_key(buf, len, "\"pitch_offset_deg\"", out_optics.pitch_offset_deg);
            out_optics.has_yaw = extract_float_for_key(buf, len, "\"yaw_offset_deg\"", out_optics.yaw_offset_deg);
            out_optics.has_roll = extract_float_for_key(buf, len, "\"roll_offset_deg\"", out_optics.roll_offset_deg);
            out_optics.has_cx = extract_float_for_key(buf, len, "\"cx_offset_px\"", out_optics.cx_offset_px);
            out_optics.has_cy = extract_float_for_key(buf, len, "\"cy_offset_px\"", out_optics.cy_offset_px);
            return true;
        }
        return false;
    }

    extract_uint64_for_key(buf, len, "\"gen\"", out_gen);

    std::vector<float> nums;
    bool has_quads_key = extract_float_array_for_key(buf, len, "\"quads\"", nums);
    if (has_quads_key) {
        if ((nums.size() % 13) != 0) return false;
        out_quads.reserve(nums.size() / 13);
        for (size_t i = 0; i < nums.size(); i += 13) {
            Quad3D q{};
            q.v[0] = {nums[i + 0], nums[i + 1], nums[i + 2]};
            q.v[1] = {nums[i + 3], nums[i + 4], nums[i + 5]};
            q.v[2] = {nums[i + 6], nums[i + 7], nums[i + 8]};
            q.v[3] = {nums[i + 9], nums[i + 10], nums[i + 11]};
            q.opacity = std::fmax(0.0f, std::fmin(1.0f, nums[i + 12]));
            out_quads.push_back(q);
        }
    }

    std::vector<float> lnums;
    bool has_lines_key = extract_float_array_for_key(buf, len, "\"lines\"", lnums);
    if (has_lines_key) {
        if ((lnums.size() % 6) != 0) return false;
        out_lines.reserve(lnums.size() / 6);
        for (size_t i = 0; i < lnums.size(); i += 6) {
            out_lines.push_back({
                {lnums[i + 0], lnums[i + 1], lnums[i + 2]},
                {lnums[i + 3], lnums[i + 4], lnums[i + 5]}
            });
        }
    }

    return has_quads_key || has_lines_key;
}

// Single fixed diagnostic anchor bar (used ONLY when --diag-anchor is explicitly passed)
static Quad3D diagnostic_anchor_quad(float eye_height_m) {
    const float y = -eye_height_m;
    const float z0 = -1.82f;
    const float z1 = -1.78f;
    const float hw = 0.30f;
    Quad3D q{};
    q.v[0] = {-hw, y, z0};
    q.v[1] = { hw, y, z0};
    q.v[2] = { hw, y, z1};
    q.v[3] = {-hw, y, z1};
    q.opacity = 1.0f;
    return q;
}

static LineSeg3D diagnostic_anchor_tick(float eye_height_m) {
    const float y = -eye_height_m;
    return {{0.0f, y, -1.76f}, {0.0f, y, -1.84f}};
}

static std::vector<int> find_carina_pids() {
    std::vector<int> pids;
    CFMutableDictionaryRef matching = IOServiceMatching(kIOUSBDeviceClassName);
    if (!matching) return pids;
    io_iterator_t iter = 0;
    if (IOServiceGetMatchingServices(kIOMainPortDefault, matching, &iter) != KERN_SUCCESS) return pids;
    io_service_t dev = 0;
    while ((dev = IOIteratorNext(iter)) != 0) {
        int vid = 0, pid = 0;
        CFTypeRef vref = IORegistryEntryCreateCFProperty(dev, CFSTR("idVendor"), kCFAllocatorDefault, 0);
        CFTypeRef pref = IORegistryEntryCreateCFProperty(dev, CFSTR("idProduct"), kCFAllocatorDefault, 0);
        if (vref) { CFNumberGetValue((CFNumberRef)vref, kCFNumberIntType, &vid); CFRelease(vref); }
        if (pref) { CFNumberGetValue((CFNumberRef)pref, kCFNumberIntType, &pid); CFRelease(pref); }
        if (vid == 0x35CA && xr_device_provider_is_product_id_valid(pid) == 1) {
            pids.push_back(pid);
        }
        IOObjectRelease(dev);
    }
    IOObjectRelease(iter);
    return pids;
}

static bool send_all(int fd, const uint8_t* data, size_t len) {
    size_t sent = 0;
    while (sent < len && g_running) {
        ssize_t n = send(fd, data + sent, len - sent, 0);
        if (n <= 0) {
            if (errno == EINTR) continue;
            return false;
        }
        sent += static_cast<size_t>(n);
    }
    return sent == len;
}

static void save_jpeg_atomic(const std::string& path, const std::vector<uint8_t>& jpeg) {
    if (path.empty() || jpeg.empty()) return;
    std::error_code ec;
    auto parent = std::filesystem::path(path).parent_path();
    if (!parent.empty()) std::filesystem::create_directories(parent, ec);
    std::string tmp = path + ".tmp";
    FILE* f = std::fopen(tmp.c_str(), "wb");
    if (!f) return;
    size_t w = std::fwrite(jpeg.data(), 1, jpeg.size(), f);
    std::fclose(f);
    if (w == jpeg.size()) {
        std::rename(tmp.c_str(), path.c_str());
    } else {
        std::remove(tmp.c_str());
    }
}

#pragma pack(push, 1)
struct RgbPacketHeaderV2 {
    uint32_t magic;            // 0x41524732 ('ARG2')
    uint32_t seq;
    uint32_t width;
    uint32_t height;
    uint64_t sdk_ts_ns;
    uint64_t capture_mono_ns;
    uint32_t size;
};
#pragma pack(pop)

static void rgb_tcp_server_worker() {
    int srv = socket(AF_INET, SOCK_STREAM, 0);
    if (srv < 0) {
        fprintf(stderr, "Warning: failed to create RGB TCP socket\n");
        return;
    }
    int yes = 1;
    setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    fcntl(srv, F_SETFL, O_NONBLOCK);

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(static_cast<uint16_t>(g_cfg.rgb_tcp_port));
    if (bind(srv, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0 || listen(srv, 2) != 0) {
        fprintf(stderr, "Warning: failed to listen on RGB TCP port %d (errno=%d)\n",
                g_cfg.rgb_tcp_port, errno);
        close(srv);
        return;
    }
    printf("RGB TCP v2 stream server listening on 127.0.0.1:%d (target %d FPS)\n",
           g_cfg.rgb_tcp_port, g_cfg.rgb_fps);

    int client = -1;
    uint64_t last_sent_gen = 0;
    auto last_send_tp = std::chrono::steady_clock::now() - std::chrono::seconds(1);
    auto last_save_tp = std::chrono::steady_clock::now() - std::chrono::seconds(2);
    const auto min_interval = std::chrono::milliseconds(1000 / (g_cfg.rgb_fps > 0 ? g_cfg.rgb_fps : 15));

    while (g_running) {
        if (client < 0) {
            pollfd pfd{srv, POLLIN, 0};
            if (poll(&pfd, 1, 50) > 0 && (pfd.revents & POLLIN)) {
                int c = accept(srv, nullptr, nullptr);
                if (c >= 0) {
                    int nosig = 1;
                    setsockopt(c, SOL_SOCKET, SO_NOSIGPIPE, &nosig, sizeof(nosig));
                    int nodelay = 1;
                    setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
                    client = c;
                }
            }
        }

        std::vector<uint8_t> jpeg_copy;
        uint32_t w = 0, h = 0, seq = 0;
        uint64_t sdk_ts = 0, cap_ns = 0, gen = 0;
        {
            std::unique_lock<std::mutex> lk(g_rgb.mtx);
            g_rgb.cv.wait_for(lk, std::chrono::milliseconds(50), [&] {
                return !g_running || g_rgb.frame_gen != last_sent_gen;
            });
            if (!g_running) break;
            if (g_rgb.frame_gen != last_sent_gen && !g_rgb.jpeg.empty()) {
                jpeg_copy = g_rgb.jpeg;
                w = g_rgb.width;
                h = g_rgb.height;
                seq = g_rgb.seq;
                sdk_ts = g_rgb.sdk_ts_ns;
                cap_ns = g_rgb.capture_mono_ns;
                gen = g_rgb.frame_gen;
            }
        }

        if (jpeg_copy.empty()) continue;

        auto now = std::chrono::steady_clock::now();
        if (!g_cfg.save_rgb_path.empty() &&
            std::chrono::duration<double>(now - last_save_tp).count() >= 0.8) {
            save_jpeg_atomic(g_cfg.save_rgb_path, jpeg_copy);
            last_save_tp = now;
        }

        if (client >= 0 && (now - last_send_tp) >= min_interval) {
            RgbPacketHeaderV2 hdr{};
            hdr.magic = 0x41524732u; // 'ARG2'
            hdr.seq = seq;
            hdr.width = w;
            hdr.height = h;
            hdr.sdk_ts_ns = sdk_ts;
            hdr.capture_mono_ns = cap_ns;
            hdr.size = static_cast<uint32_t>(jpeg_copy.size());

            if (!send_all(client, reinterpret_cast<const uint8_t*>(&hdr), sizeof(hdr)) ||
                !send_all(client, jpeg_copy.data(), jpeg_copy.size())) {
                close(client);
                client = -1;
            } else {
                last_sent_gen = gen;
                last_send_tp = now;
                g_state.rgb_tcp_sent++;
            }
        } else if (client < 0) {
            last_sent_gen = gen;
        }
    }

    if (client >= 0) close(client);
    close(srv);
}

static XRDeviceProviderHandle create_and_start_carina(int pid, bool configure_display_mode) {
    XRDeviceProviderHandle h = xr_device_provider_create(pid);
    if (!h) {
        ar_log("ERROR: xr_device_provider_create(pid=0x%04X) failed", pid);
        return nullptr;
    }
    xr_device_provider_set_dof_type_carina(h, 1); // 6DoF
    int rc_init = xr_device_provider_initialize(h, nullptr, g_cfg.cache_dir.c_str());
    if (rc_init != VITURE_GLASSES_SUCCESS) {
        ar_log("ERROR: xr_device_provider_initialize failed rc=%d", rc_init);
        xr_device_provider_destroy(h);
        return nullptr;
    }
    xr_device_provider_register_state_callback(h, state_cb);
    xr_device_provider_register_callbacks_carina(h, pose_cb, vsync_cb, imu_cb, stereo_cb);
    int rc_start = xr_device_provider_start(h);
    if (rc_start != VITURE_GLASSES_SUCCESS) {
        ar_log("ERROR: xr_device_provider_start failed rc=%d", rc_start);
        xr_device_provider_shutdown(h);
        xr_device_provider_destroy(h);
        return nullptr;
    }

    // ECO low-power profile & VIO auto-exposure
    xr_device_provider_set_brightness_level(h, g_cfg.brightness);
    xr_device_provider_set_duty_cycle(h, VITURE_DUTY_CYCLE_L);
    xr_device_provider_set_film_mode(h, 0.0f);
    xr_device_provider_set_auto_exposure_carina(h);

    if (configure_display_mode) {
        int max_vol = 0;
        if (xr_device_provider_get_value_max(h, VITURE_VALUE_ID_VOLUME, &max_vol) == VITURE_GLASSES_SUCCESS && max_vol > 0) {
            xr_device_provider_set_volume_level(h, max_vol);
        } else {
            for (int cand : {15, 8, 7}) {
                if (xr_device_provider_set_volume_level(h, cand) == VITURE_GLASSES_SUCCESS) {
                    break;
                }
            }
        }
        int cur_mode = xr_device_provider_get_display_mode(h);
        if (cur_mode != VITURE_DISPLAY_MODE_1920_1200_60HZ) {
            ar_log("Switching VITURE display mode from 0x%02X to 1920x1200@60Hz (0x%02X)...",
                   cur_mode, VITURE_DISPLAY_MODE_1920_1200_60HZ);
            if (xr_device_provider_set_display_mode(h, VITURE_DISPLAY_MODE_1920_1200_60HZ) == VITURE_GLASSES_SUCCESS) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1800));
            }
        }
    }
    ar_log("Carina provider started (pid=0x%04X configure_display=%d)", pid, configure_display_mode ? 1 : 0);
    return h;
}

static void sdk_and_udp_worker(XRDeviceProviderHandle* handle_ptr, int selected_pid) {
    (void)selected_pid;
    XRDeviceProviderHandle& handle = *handle_ptr;

    int tx_sock = socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in tx_addr{};
    tx_addr.sin_family = AF_INET;
    tx_addr.sin_port = htons(static_cast<uint16_t>(g_cfg.udp_out_port));
    inet_pton(AF_INET, "127.0.0.1", &tx_addr.sin_addr);

    int rx_sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (rx_sock >= 0) {
        int yes = 1;
        setsockopt(rx_sock, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
        fcntl(rx_sock, F_SETFL, O_NONBLOCK);
        sockaddr_in rx_addr{};
        rx_addr.sin_family = AF_INET;
        rx_addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        rx_addr.sin_port = htons(static_cast<uint16_t>(g_cfg.udp_in_port));
        if (bind(rx_sock, reinterpret_cast<sockaddr*>(&rx_addr), sizeof(rx_addr)) != 0) {
            ar_log("Warning: failed to bind UDP RX port %d", g_cfg.udp_in_port);
        }
    }

    auto t0 = std::chrono::steady_clock::now();
    auto next_tick = t0;
    const auto period = std::chrono::microseconds(1000000 / (g_cfg.pose_hz > 0 ? g_cfg.pose_hz : 60));
    bool tx_err_logged = false;
    bool diag_logged = false;
    bool first_pose_logged = false;

    struct PoseWinSample {
        double t_s;
        float x, y, z;
        double acc_dev;
        double gyr;
    };
    std::deque<PoseWinSample> pose_win;
    std::deque<std::pair<double, double>> v_hist;
    int hi_speed_bucket = 0;
    int ramp_bucket = 0;
    auto div_latch_until = t0;

    bool lost_timer_active = false;
    auto lost_since = t0;
    bool err_timer_active = false;
    auto err_since = t0;
    auto last_err_log_tp = t0 - std::chrono::seconds(10);
    auto last_usb_check = t0;
    auto last_vio_reset_tp = t0 - std::chrono::seconds(10);
    auto last_level2_tp = t0 - std::chrono::seconds(10);
    auto reset_grace_until = t0;
    bool stable_timer_active = false;
    auto stable_since = t0;
    bool level1_pending = false;
    auto level1_tp = t0;
    uint64_t level1_imu_cnt = 0;
    uint64_t level1_stereo_cnt = 0;
    int level1_attempts_since_stable = 0;
    uint64_t vio_reset_count = 0;
    uint64_t vio_level2_count = 0;

    char rx_buf[65536];
    std::vector<Quad3D> parsed_quads;
    std::vector<LineSeg3D> parsed_lines;

    auto clear_div_state = [&]() {
        pose_win.clear();
        v_hist.clear();
        hi_speed_bucket = 0;
        ramp_bucket = 0;
    };

    auto hide_lines_now = [&]() {
        std::lock_guard<std::mutex> lk(g_state.mtx);
        g_state.pose_status = 1;
        g_state.ref_locked_stable = false;
        g_state.has_ext_scene = false;
        g_state.ext_quads.clear();
        g_state.ext_lines.clear();
    };

    auto trigger_level1_reset = [&](const char* reason_tag, std::chrono::steady_clock::time_point now_tp) {
        (void)now_tp;
        if (handle == nullptr) return;
        clear_div_state();
        hide_lines_now();
        uint64_t imu0 = g_state.imu_cb_count.load();
        uint64_t stereo0 = g_state.stereo_cb_count.load();
        uint64_t rgb0 = g_state.rgb_cb_count.load();
        auto c0 = std::chrono::steady_clock::now();
        int rrc = xr_device_provider_reset_pose_carina(handle);
        auto c1 = std::chrono::steady_clock::now();
        double elapsed_ms = std::chrono::duration<double, std::milli>(c1 - c0).count();
        uint64_t imu1 = g_state.imu_cb_count.load();
        uint64_t stereo1 = g_state.stereo_cb_count.load();
        uint64_t rgb1 = g_state.rgb_cb_count.load();

        next_tick = c1;
        last_vio_reset_tp = c1;
        lost_since = c1;
        level1_pending = true;
        level1_tp = c1;
        level1_imu_cnt = imu1;
        level1_stereo_cnt = stereo1;
        reset_grace_until = c1 + std::chrono::milliseconds(2500);
        level1_attempts_since_stable++;
        ++vio_reset_count;
        err_timer_active = false;
        stable_timer_active = false;

        ar_log("VIO Level1 Reset #%llu (%s): rc=%d took=%.1fms imu=%llu->%llu stereo=%llu->%llu rgb=%llu->%llu",
               static_cast<unsigned long long>(vio_reset_count), reason_tag, rrc, elapsed_ms,
               static_cast<unsigned long long>(imu0), static_cast<unsigned long long>(imu1),
               static_cast<unsigned long long>(stereo0), static_cast<unsigned long long>(stereo1),
               static_cast<unsigned long long>(rgb0), static_cast<unsigned long long>(rgb1));
    };

    auto trigger_level2_restart = [&](const char* reason_tag, std::chrono::steady_clock::time_point now_tp) -> bool {
        if (handle != nullptr && std::chrono::duration<double>(now_tp - last_level2_tp).count() < 8.0) {
            return false;
        }
        clear_div_state();
        hide_lines_now();
        ++vio_level2_count;
        ar_log("VIO Level2 Restart #%llu (%s): stopping/recreating Carina provider...",
               static_cast<unsigned long long>(vio_level2_count), reason_tag);

        auto c0 = std::chrono::steady_clock::now();
        if (handle != nullptr) {
            xr_device_provider_stop(handle);
            xr_device_provider_shutdown(handle);
            xr_device_provider_destroy(handle);
            handle = nullptr;
        }
        auto cur_pids = find_carina_pids();
        if (cur_pids.empty()) {
            ar_log("VITURE glasses disconnected over USB during Level2 restart. Exiting cleanly.");
            g_running = false;
            return false;
        }
        handle = create_and_start_carina(cur_pids[0], false);
        auto c1 = std::chrono::steady_clock::now();
        double elapsed_ms = std::chrono::duration<double, std::milli>(c1 - c0).count();

        next_tick = c1;
        last_level2_tp = c1;
        last_vio_reset_tp = c1;
        lost_since = c1;
        reset_grace_until = c1 + std::chrono::milliseconds(3000);
        level1_pending = false;
        level1_attempts_since_stable = 0;
        err_timer_active = false;
        stable_timer_active = false;

        ar_log("VIO Level2 Restart #%llu done: ok=%d took=%.1fms imu=%llu stereo=%llu",
               static_cast<unsigned long long>(vio_level2_count), handle != nullptr ? 1 : 0, elapsed_ms,
               static_cast<unsigned long long>(g_state.imu_cb_count.load()),
               static_cast<unsigned long long>(g_state.stereo_cb_count.load()));
        return handle != nullptr;
    };

    while (g_running) {
        auto now = std::chrono::steady_clock::now();
        double t_sec = std::chrono::duration<double>(now - t0).count();
        if (g_cfg.duration_sec > 0.0 && t_sec >= g_cfg.duration_sec) {
            g_running = false;
            break;
        }

        // Drain UDP incoming scene / control packets
        bool manual_recenter_vio = false;
        if (rx_sock >= 0) {
            for (int iter = 0; iter < 12; ++iter) {
                ssize_t n = recv(rx_sock, rx_buf, sizeof(rx_buf) - 1, 0);
                if (n <= 0) break;
                rx_buf[n] = '\0';
                bool is_cmd = false, flag_val = false;
                std::string cmd;
                std::string text_val;
                OpticsUpdateCmd optics_val;
                uint64_t pkt_gen = 0;
                if (parse_scene_or_cmd_json(rx_buf, static_cast<size_t>(n),
                                            is_cmd, cmd, flag_val, text_val, optics_val, pkt_gen,
                                            parsed_quads, parsed_lines)) {
                    if (is_cmd) {
                        if (cmd == "recenter") {
                            std::lock_guard<std::mutex> lk(g_state.mtx);
                            g_state.recenter_req = true;
                            if (g_state.pose_status != 0) {
                                manual_recenter_vio = true;
                            }
                        } else if (cmd == "hud") {
                            g_cfg.show_hud = flag_val;
                        } else if (cmd == "diag_anchor") {
                            g_cfg.diag_anchor = flag_val;
                        } else if (cmd == "banner") {
                            if (!text_val.empty()) {
                                std::lock_guard<std::mutex> lk(g_state.mtx);
                                g_state.hud_banner = text_val;
                            }
                        } else if (cmd == "quit") {
                            g_running = false;
                        } else if (cmd == "optics") {
                            if (optics_val.has_hfov && optics_val.hfov >= 20.0f && optics_val.hfov <= 110.0f) {
                                g_cfg.hfov_deg = optics_val.hfov;
                            }
                            if (optics_val.has_pitch) g_cfg.pitch_offset_deg = optics_val.pitch_offset_deg;
                            if (optics_val.has_yaw) g_cfg.yaw_offset_deg = optics_val.yaw_offset_deg;
                            if (optics_val.has_roll) g_cfg.roll_offset_deg = optics_val.roll_offset_deg;
                            if (optics_val.has_cx) g_cfg.cx_offset_px = optics_val.cx_offset_px;
                            if (optics_val.has_cy) g_cfg.cy_offset_px = optics_val.cy_offset_px;
                        }
                    } else {
                        std::lock_guard<std::mutex> lk(g_state.mtx);
                        g_state.ext_quads = parsed_quads;
                        g_state.ext_lines = parsed_lines;
                        g_state.ext_gen = pkt_gen;
                        g_state.ext_tp = now;
                        g_state.has_ext_scene = true;
                        g_state.udp_rx_count++;
                    }
                }
            }
        }

        if (manual_recenter_vio) {
            bool cb_frozen = (g_state.imu_cb_count.load() == level1_imu_cnt ||
                              g_state.stereo_cb_count.load() == level1_stereo_cnt);
            if (level1_pending && cb_frozen &&
                std::chrono::duration<double>(now - level1_tp).count() >= 1.0) {
                if (!trigger_level2_restart("manual_recenter_frozen", now) && !g_running) {
                    break;
                }
            } else if (std::chrono::duration<double>(now - last_vio_reset_tp).count() >= 1.0) {
                trigger_level1_reset("manual_recenter_while_lost", now);
            }
            now = std::chrono::steady_clock::now();
            t_sec = std::chrono::duration<double>(now - t0).count();
        }

        float pose[7] = {0, 0, 0, 1, 0, 0, 0};
        float pred_pose[7] = {0, 0, 0, 1, 0, 0, 0};
        int status = 1;
        int pred_status = 1;
        int rc = VITURE_GLASSES_ERROR_INVALID_PARAM;
        int pred_rc = VITURE_GLASSES_ERROR_INVALID_PARAM;
        uint64_t sample_mono_ns = steady_now_ns();
        if (handle != nullptr) {
            // Unpredicted pose at exact sample_mono_ns for unbiased recording & RGB sync
            rc = xr_device_provider_get_gl_pose_carina(handle, pose, 0.0, &status);
            sample_mono_ns = steady_now_ns();
            if (rc == VITURE_GLASSES_SUCCESS && status == 0 && g_cfg.predict_ms > 0.0) {
                double predict_s = g_cfg.predict_ms * 1e-3;
                pred_rc = xr_device_provider_get_gl_pose_carina(handle, pred_pose, predict_s, &pred_status);
            }
        }

        bool finite_ok = true;
        for (int k = 0; k < 7; ++k) {
            if (!std::isfinite(pose[k])) finite_ok = false;
        }
        bool pred_ok = (pred_rc == VITURE_GLASSES_SUCCESS && pred_status == 0);
        if (pred_ok) {
            for (int k = 0; k < 7; ++k) {
                if (!std::isfinite(pred_pose[k])) {
                    pred_ok = false;
                    break;
                }
            }
        }

        // Snapshot IMU aggregation before divergence check so kinematics use fresh IMU stats
        float imu_copy[6] = {};
        double imu_ts_copy = 0.0;
        double agg_ax = 0.0, agg_ay = 0.0, agg_az = 0.0;
        double agg_gyr_rms = 0.0, agg_jerk_max = 0.0;
        uint32_t agg_n = 0;
        {
            std::lock_guard<std::mutex> lk(g_state.mtx);
            std::memcpy(imu_copy, g_state.last_imu, sizeof(imu_copy));
            imu_ts_copy = g_state.last_imu_ts;
            agg_n = g_state.imu_agg_count;
            if (agg_n > 0) {
                double inv_n = 1.0 / static_cast<double>(agg_n);
                agg_ax = g_state.imu_acc_sum[0] * inv_n;
                agg_ay = g_state.imu_acc_sum[1] * inv_n;
                agg_az = g_state.imu_acc_sum[2] * inv_n;
                agg_gyr_rms = std::sqrt(g_state.imu_gyr_sq_sum * inv_n);
                agg_jerk_max = g_state.imu_jerk_max;
                g_state.imu_acc_sum[0] = 0.0;
                g_state.imu_acc_sum[1] = 0.0;
                g_state.imu_acc_sum[2] = 0.0;
                g_state.imu_gyr_sq_sum = 0.0;
                g_state.imu_jerk_max = 0.0;
                g_state.imu_agg_count = 0;
            }
        }
        double acc_mag_cur = (agg_n > 0)
            ? std::sqrt(agg_ax * agg_ax + agg_ay * agg_ay + agg_az * agg_az)
            : std::sqrt(static_cast<double>(imu_copy[0]) * imu_copy[0] +
                        static_cast<double>(imu_copy[1]) * imu_copy[1] +
                        static_cast<double>(imu_copy[2]) * imu_copy[2]);
        double acc_dev_cur = std::fabs(acc_mag_cur - 9.81);
        double gyr_cur = (agg_n > 0)
            ? agg_gyr_rms
            : std::sqrt(static_cast<double>(imu_copy[3]) * imu_copy[3] +
                        static_cast<double>(imu_copy[4]) * imu_copy[4] +
                        static_cast<double>(imu_copy[5]) * imu_copy[5]);

        if (rc == VITURE_GLASSES_SUCCESS && finite_ok) {
            err_timer_active = false;

            if (status == 0 && now < div_latch_until) {
                status = 1;
                pred_ok = false;
            }

            if (status == 0) {
                float step_d = 0.0f;
                if (!pose_win.empty() && (t_sec - pose_win.back().t_s) <= 0.25) {
                    const auto& prev_s = pose_win.back();
                    float dx = pose[0] - prev_s.x;
                    float dy = pose[1] - prev_s.y;
                    float dz = pose[2] - prev_s.z;
                    step_d = std::sqrt(dx * dx + dy * dy + dz * dz);
                }
                pose_win.push_back({t_sec, pose[0], pose[1], pose[2], acc_dev_cur, gyr_cur});
                while (pose_win.size() > 2 && (t_sec - pose_win.front().t_s) > 0.28) {
                    pose_win.pop_front();
                }

                double dt_w = t_sec - pose_win.front().t_s;
                double v_win = 0.0;
                if (dt_w >= 0.14) {
                    const auto& ws = pose_win.front();
                    double dxw = static_cast<double>(pose[0]) - ws.x;
                    double dyw = static_cast<double>(pose[1]) - ws.y;
                    double dzw = static_cast<double>(pose[2]) - ws.z;
                    v_win = std::sqrt(dxw * dxw + dyw * dyw + dzw * dzw) / dt_w;
                }
                double acc_dev_sum = 0.0;
                for (const auto& s : pose_win) acc_dev_sum += s.acc_dev;
                double acc_dev_mean = acc_dev_sum / static_cast<double>(pose_win.size());

                v_hist.push_back({t_sec, v_win});
                while (v_hist.size() > 2 && (t_sec - v_hist.front().first) > 0.85) {
                    v_hist.pop_front();
                }
                double dv_08 = (t_sec - v_hist.front().first >= 0.55)
                    ? (v_win - v_hist.front().second)
                    : 0.0;

                if (v_win > 1.75) {
                    if (hi_speed_bucket < 20) hi_speed_bucket++;
                } else if (hi_speed_bucket > 0) {
                    hi_speed_bucket--;
                }

                if (v_win > 1.35 && dv_08 >= 0.65 && gyr_cur < 1.0 && acc_dev_mean < 1.3) {
                    if (ramp_bucket < 20) ramp_bucket++;
                } else if (ramp_bucket > 0) {
                    ramp_bucket--;
                }

                bool div_jump = (step_d > 0.14f);
                bool div_speed = (hi_speed_bucket >= 6);
                bool div_ramp = (ramp_bucket >= 6);
                if (div_jump || div_speed || div_ramp) {
                    const char* div_tag = div_jump ? "jump" : (div_speed ? "speed" : "ramp");
                    ar_log("VIO Divergence Guard (%s): step=%.3fm v_win=%.2fm/s dv08=%.2f gyr=%.2f acc_dev=%.2f -> hiding lines (status=1)",
                           div_tag, step_d, v_win, dv_08, gyr_cur, acc_dev_mean);
                    status = 1;
                    pred_ok = false;
                    div_latch_until = now + std::chrono::milliseconds(450);
                    clear_div_state();
                    hide_lines_now();
                    if (t_sec >= 3.5 &&
                        std::chrono::duration<double>(now - last_vio_reset_tp).count() >= 2.0) {
                        trigger_level1_reset("divergence_guard", now);
                    }
                }
            }

            if (status == 0) {
                lost_timer_active = false;
                level1_pending = false;
                if (!stable_timer_active) {
                    stable_timer_active = true;
                    stable_since = now;
                } else if (std::chrono::duration<double>(now - stable_since).count() >= 2.0) {
                    level1_attempts_since_stable = 0;
                }
            } else {
                clear_div_state();
                stable_timer_active = false;
                if (!lost_timer_active) {
                    lost_timer_active = true;
                    lost_since = now;
                } else {
                    double lost_s = std::chrono::duration<double>(now - lost_since).count();
                    if (lost_s >= 0.35) {
                        std::lock_guard<std::mutex> lk(g_state.mtx);
                        g_state.ref_locked_stable = false;
                    }
                    bool usb_alive = true;
                    if (lost_s >= 1.5 &&
                        std::chrono::duration<double>(now - last_usb_check).count() >= 1.0) {
                        last_usb_check = now;
                        if (find_carina_pids().empty()) {
                            usb_alive = false;
                            ar_log("VITURE glasses disconnected over USB. Exiting cleanly.");
                            g_running = false;
                            break;
                        }
                    }

                    if (usb_alive && level1_pending) {
                        double since_l1 = std::chrono::duration<double>(now - level1_tp).count();
                        bool cb_frozen = (g_state.imu_cb_count.load() == level1_imu_cnt ||
                                          g_state.stereo_cb_count.load() == level1_stereo_cnt);
                        if (since_l1 >= 1.2 && cb_frozen) {
                            ar_log("VIO Level1 callbacks frozen after %.2fs (imu=%llu stereo=%llu) -> escalating to Level2",
                                   since_l1,
                                   static_cast<unsigned long long>(g_state.imu_cb_count.load()),
                                   static_cast<unsigned long long>(g_state.stereo_cb_count.load()));
                            if (!trigger_level2_restart("level1_callbacks_frozen", now) && !g_running) {
                                break;
                            }
                        } else if (since_l1 >= 2.0) {
                            level1_pending = false;
                        }
                    }

                    if (usb_alive && g_running && !level1_pending && t_sec >= 3.5) {
                        double since_l1_rst = std::chrono::duration<double>(now - last_vio_reset_tp).count();
                        double since_l2_rst = std::chrono::duration<double>(now - last_level2_tp).count();
                        if (level1_attempts_since_stable == 0) {
                            if (lost_s >= 1.0 && since_l1_rst >= 2.0) {
                                trigger_level1_reset("auto_recovery_fast", now);
                            }
                        } else if (level1_attempts_since_stable == 1) {
                            if (lost_s >= 2.5 && since_l1_rst >= 2.5) {
                                trigger_level1_reset("auto_recovery_retry", now);
                            }
                        } else {
                            if (lost_s >= 2.5 && since_l2_rst >= 8.0) {
                                if (!trigger_level2_restart("auto_recovery_level2_escalation", now) && !g_running) {
                                    break;
                                }
                            } else if (lost_s >= 5.0 && since_l1_rst >= 5.0) {
                                trigger_level1_reset("auto_recovery_backoff", now);
                            }
                        }
                    }
                }
            }

            g_state.pose_poll_ok++;
            if (status == 0) g_state.pose_poll_stable++;
            const uint64_t seq_out = ++g_state.pose_seq;

            if (!first_pose_logged) {
                first_pose_logged = true;
                ar_log("First Carina pose: status=%d p=(%.4f,%.4f,%.4f) q=(%.4f,%.4f,%.4f,%.4f)",
                       status, pose[0], pose[1], pose[2], pose[3], pose[4], pose[5], pose[6]);
            }

            float rel_out[7] = {};
            uint64_t gen_out = 1;
            {
                std::lock_guard<std::mutex> lk(g_state.mtx);
                std::memcpy(g_state.raw_pose, pose, sizeof(pose));
                g_state.pose_status = status;

                Mat3 r_wc = quat_to_mat3(pose[3], pose[4], pose[5], pose[6]);
                // Gimbal-safe horizontal yaw: use +X right axis in XZ plane when looking steeply down
                float right_xz = std::hypot(r_wc.m[0], r_wc.m[6]);
                float cur_yaw = (right_xz > 0.25f)
                    ? std::atan2(-r_wc.m[6], r_wc.m[0])
                    : std::atan2(r_wc.m[2], r_wc.m[8]);
                bool lock_stable_now = (!g_state.ref_locked_stable && status == 0);
                bool do_recenter = (g_state.recenter_req && status == 0);
                if (!g_state.ref_init || lock_stable_now || do_recenter) {
                    g_state.pos_ref = {pose[0], pose[1], pose[2]};
                    g_state.yaw_ref = cur_yaw;
                    g_state.ref_init = true;
                    if (status == 0) g_state.ref_locked_stable = true;
                    if (lock_stable_now || do_recenter) {
                        g_state.recenter_gen++;
                        g_state.has_ext_scene = false;
                        g_state.ext_quads.clear();
                        g_state.ext_lines.clear();
                    }
                    if (!g_state.recenter_req || do_recenter) {
                        g_state.recenter_req = false;
                    }
                }
                gen_out = g_state.recenter_gen;

                Mat3 r_cancel = rot_y(-g_state.yaw_ref);
                auto to_rel_pose = [&](const float src[7], float dst[7]) {
                    Mat3 src_r = quat_to_mat3(src[3], src[4], src[5], src[6]);
                    Vec3 dp = {
                        src[0] - g_state.pos_ref.x,
                        src[1] - g_state.pos_ref.y,
                        src[2] - g_state.pos_ref.z
                    };
                    Vec3 t_rel = mat3_mul_vec(r_cancel, dp);
                    Mat3 r_rel = mat3_mul(r_cancel, src_r);
                    float q_rel[4] = {};
                    mat3_to_quat(r_rel, q_rel);
                    dst[0] = t_rel.x;
                    dst[1] = t_rel.y;
                    dst[2] = t_rel.z;
                    dst[3] = q_rel[0];
                    dst[4] = q_rel[1];
                    dst[5] = q_rel[2];
                    dst[6] = q_rel[3];
                };

                to_rel_pose(pose, g_state.rel_pose);
                if (pred_ok) {
                    to_rel_pose(pred_pose, g_state.render_rel_pose);
                } else {
                    std::memcpy(g_state.render_rel_pose, g_state.rel_pose, sizeof(g_state.render_rel_pose));
                }
                std::memcpy(rel_out, g_state.rel_pose, sizeof(rel_out));
            }

            if (!diag_logged && t_sec >= 3.5 && g_state.pose_poll_stable.load() == 0 &&
                g_state.stereo_cb_count.load() > 0) {
                diag_logged = true;
                int sw = 0, sh = 0;
                double ml = 0.0, mr = 0.0;
                {
                    std::lock_guard<std::mutex> lk(g_state.mtx);
                    sw = g_state.stereo_w;
                    sh = g_state.stereo_h;
                    ml = g_state.stereo_mean_l;
                    mr = g_state.stereo_mean_r;
                }
                ar_log("VIO Diagnostic @ %.1fs: pose_stable=0 (raw p=%.4f,%.4f,%.4f), stereo=%dx%d mean_L=%.1f mean_R=%.1f (move glasses gently in lit space to lock 6DoF)",
                       t_sec, pose[0], pose[1], pose[2], sw, sh, ml, mr);
            }

            if (tx_sock >= 0) {
                char msg[1600];
                int len = snprintf(
                    msg, sizeof(msg),
                    "{\"mono_ns\":%llu,\"seq\":%llu,\"t\":%.4f,\"gen\":%llu,\"predict_ms\":%.1f,"
                    "\"pose\":[%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f],"
                    "\"raw_pose\":[%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f],"
                    "\"imu\":[%.5f,%.5f,%.5f,%.5f,%.5f,%.5f],\"imu_ts\":%.4f,"
                    "\"imu_agg\":[%.5f,%.5f,%.5f,%.5f,%.2f,%u],"
                    "\"status\":%d,\"imu_count\":%llu,\"stereo_count\":%llu,\"rgb_count\":%llu}",
                    static_cast<unsigned long long>(sample_mono_ns),
                    static_cast<unsigned long long>(seq_out),
                    t_sec,
                    static_cast<unsigned long long>(gen_out),
                    g_cfg.predict_ms,
                    rel_out[0], rel_out[1], rel_out[2], rel_out[3], rel_out[4], rel_out[5], rel_out[6],
                    pose[0], pose[1], pose[2], pose[3], pose[4], pose[5], pose[6],
                    imu_copy[0], imu_copy[1], imu_copy[2], imu_copy[3], imu_copy[4], imu_copy[5], imu_ts_copy,
                    agg_ax, agg_ay, agg_az, agg_gyr_rms, agg_jerk_max, agg_n,
                    status,
                    g_state.imu_cb_count.load(),
                    g_state.stereo_cb_count.load(),
                    g_state.rgb_cb_count.load());
                if (len > 0 && len < static_cast<int>(sizeof(msg))) {
                    ssize_t sent = sendto(tx_sock, msg, static_cast<size_t>(len), 0,
                                          reinterpret_cast<sockaddr*>(&tx_addr), sizeof(tx_addr));
                    if (sent < 0) {
                        g_state.udp_tx_err++;
                        if (!tx_err_logged) {
                            tx_err_logged = true;
                            ar_log("Warning: UDP TX sendto port %d failed (errno=%d)",
                                   g_cfg.udp_out_port, errno);
                        }
                    } else {
                        g_state.udp_tx_count++;
                    }
                }
            }
        } else {
            g_state.pose_poll_err++;
            clear_div_state();
            hide_lines_now();
            stable_timer_active = false;
            if (!err_timer_active) {
                err_timer_active = true;
                err_since = now;
            }
            double err_s = std::chrono::duration<double>(now - err_since).count();
            bool in_grace = (now < reset_grace_until);
            if (std::chrono::duration<double>(now - last_err_log_tp).count() >= 0.5) {
                last_err_log_tp = now;
                ar_log("SDK pose error: rc=%d finite=%d err_s=%.2f in_grace=%d imu=%llu stereo=%llu",
                       rc, finite_ok ? 1 : 0, err_s, in_grace ? 1 : 0,
                       static_cast<unsigned long long>(g_state.imu_cb_count.load()),
                       static_cast<unsigned long long>(g_state.stereo_cb_count.load()));
            }

            // Emit UDP heartbeat with status=1 so v03_node, video recording, and metronome stay alive
            if (tx_sock >= 0) {
                float raw_copy[7] = {};
                float rel_out[7] = {};
                uint64_t gen_out = 1;
                {
                    std::lock_guard<std::mutex> lk(g_state.mtx);
                    std::memcpy(raw_copy, g_state.raw_pose, sizeof(raw_copy));
                    std::memcpy(rel_out, g_state.rel_pose, sizeof(rel_out));
                    gen_out = g_state.recenter_gen;
                }
                const uint64_t seq_out = ++g_state.pose_seq;
                char msg[1600];
                int len = snprintf(
                    msg, sizeof(msg),
                    "{\"mono_ns\":%llu,\"seq\":%llu,\"t\":%.4f,\"gen\":%llu,\"predict_ms\":%.1f,"
                    "\"pose\":[%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f],"
                    "\"raw_pose\":[%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f],"
                    "\"imu\":[%.5f,%.5f,%.5f,%.5f,%.5f,%.5f],\"imu_ts\":%.4f,"
                    "\"imu_agg\":[%.5f,%.5f,%.5f,%.5f,%.2f,%u],"
                    "\"status\":1,\"imu_count\":%llu,\"stereo_count\":%llu,\"rgb_count\":%llu}",
                    static_cast<unsigned long long>(sample_mono_ns),
                    static_cast<unsigned long long>(seq_out),
                    t_sec,
                    static_cast<unsigned long long>(gen_out),
                    g_cfg.predict_ms,
                    rel_out[0], rel_out[1], rel_out[2], rel_out[3], rel_out[4], rel_out[5], rel_out[6],
                    raw_copy[0], raw_copy[1], raw_copy[2], raw_copy[3], raw_copy[4], raw_copy[5], raw_copy[6],
                    imu_copy[0], imu_copy[1], imu_copy[2], imu_copy[3], imu_copy[4], imu_copy[5], imu_ts_copy,
                    agg_ax, agg_ay, agg_az, agg_gyr_rms, agg_jerk_max, agg_n,
                    g_state.imu_cb_count.load(),
                    g_state.stereo_cb_count.load(),
                    g_state.rgb_cb_count.load());
                if (len > 0 && len < static_cast<int>(sizeof(msg))) {
                    ssize_t sent = sendto(tx_sock, msg, static_cast<size_t>(len), 0,
                                          reinterpret_cast<sockaddr*>(&tx_addr), sizeof(tx_addr));
                    if (sent >= 0) {
                        g_state.udp_tx_count++;
                    } else {
                        g_state.udp_tx_err++;
                    }
                }
            }

            bool usb_alive = true;
            if (err_s >= 1.5 &&
                std::chrono::duration<double>(now - last_usb_check).count() >= 1.0) {
                last_usb_check = now;
                if (find_carina_pids().empty()) {
                    usb_alive = false;
                    ar_log("VITURE glasses disconnected over USB during pose errors. Exiting cleanly.");
                    g_running = false;
                    break;
                }
            }
            if (usb_alive && ((!in_grace && err_s >= 1.0) || (level1_pending && err_s >= 1.5))) {
                if (!trigger_level2_restart("sdk_pose_error_usb_alive", now) && !g_running) {
                    break;
                }
            }
        }

        auto loop_end = std::chrono::steady_clock::now();
        next_tick += period;
        if (next_tick < loop_end) {
            next_tick = loop_end + period;
        }
        std::this_thread::sleep_until(next_tick);
    }

    if (tx_sock >= 0) close(tx_sock);
    if (rx_sock >= 0) close(rx_sock);
}

// Clip a 3D polygon in camera space against z <= near_z (Sutherland-Hodgman)
static std::vector<Vec3> clip_poly_near_z(const Vec3* pts, size_t n, float near_z) {
    std::vector<Vec3> out;
    if (n < 3) return out;
    out.reserve(8);
    for (size_t i = 0; i < n; ++i) {
        Vec3 cur = pts[i];
        Vec3 nxt = pts[(i + 1) % n];
        bool cur_in = (cur.z <= near_z);
        bool nxt_in = (nxt.z <= near_z);
        if (cur_in && nxt_in) {
            out.push_back(nxt);
        } else if (cur_in && !nxt_in) {
            float t = (near_z - cur.z) / (nxt.z - cur.z);
            out.push_back({cur.x + t * (nxt.x - cur.x), cur.y + t * (nxt.y - cur.y), near_z});
        } else if (!cur_in && nxt_in) {
            float t = (near_z - cur.z) / (nxt.z - cur.z);
            out.push_back({cur.x + t * (nxt.x - cur.x), cur.y + t * (nxt.y - cur.y), near_z});
            out.push_back(nxt);
        }
    }
    return out;
}

@interface AndaARWindow : NSWindow
@end

@implementation AndaARWindow
- (BOOL)canBecomeKeyWindow { return g_cfg.windowed ? YES : NO; }
- (BOOL)canBecomeMainWindow { return g_cfg.windowed ? YES : NO; }
- (NSRect)constrainFrameRect:(NSRect)frameRect toScreen:(NSScreen*)screen {
    (void)screen;
    return frameRect;
}
@end

@interface AndaARView : NSView
@end

@implementation AndaARView
- (BOOL)isOpaque { return YES; }
- (BOOL)acceptsFirstResponder { return YES; }

- (void)keyDown:(NSEvent*)event {
    NSString* chars = [event charactersIgnoringModifiers];
    if (event.keyCode == 53 || [chars isEqualToString:@"q"] || [chars isEqualToString:@"Q"]) {
        g_running = false;
        [NSApp terminate:nil];
        return;
    }
    if ([chars isEqualToString:@"r"] || [chars isEqualToString:@"R"]) {
        std::lock_guard<std::mutex> lk(g_state.mtx);
        g_state.recenter_req = true;
    } else if ([chars isEqualToString:@"h"] || [chars isEqualToString:@"H"]) {
        g_cfg.show_hud = !g_cfg.show_hud;
    } else if ([chars isEqualToString:@"a"] || [chars isEqualToString:@"A"]) {
        g_cfg.diag_anchor = !g_cfg.diag_anchor;
    }
}

- (void)drawRect:(NSRect)dirtyRect {
    (void)dirtyRect;
    CGContextRef ctx = [[NSGraphicsContext currentContext] CGContext];
    CGContextSetShouldAntialias(ctx, true);
    NSRect bounds = [self bounds];
    float W = static_cast<float>(bounds.size.width);
    float H = static_cast<float>(bounds.size.height);

    // Pure #000000 black background for optical see-through OLED glasses
    CGContextSetRGBFillColor(ctx, 0.0, 0.0, 0.0, 1.0);
    CGContextFillRect(ctx, NSRectToCGRect(bounds));

    float rel_pose[7];
    int status = 1;
    uint64_t cur_gen = 1;
    std::vector<Quad3D> quads;
    std::vector<LineSeg3D> lines;
    std::string banner;
    const char* src_tag = "BLACK";
    int vis_quads = 0;
    {
        std::lock_guard<std::mutex> lk(g_state.mtx);
        std::memcpy(rel_pose, g_state.render_rel_pose, sizeof(rel_pose));
        status = g_state.pose_status;
        cur_gen = g_state.recenter_gen;
        banner = g_state.hud_banner;

        if (status == 0) {
            if (g_cfg.diag_anchor) {
                quads.push_back(diagnostic_anchor_quad(g_cfg.eye_height));
                lines.push_back(diagnostic_anchor_tick(g_cfg.eye_height));
                src_tag = "ANCHOR";
            } else if (g_state.has_ext_scene) {
                double age = std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - g_state.ext_tp).count();
                bool gen_ok = (g_state.ext_gen == 0 || g_state.ext_gen == cur_gen);
                if (age <= 0.60 && gen_ok) {
                    quads = g_state.ext_quads;
                    lines = g_state.ext_lines;
                    src_tag = quads.empty() && lines.empty() ? "EMPTY" : "ROS2";
                } else {
                    src_tag = age > 0.60 ? "STALE" : "GEN";
                }
            }
        } else {
            src_tag = "LOST";
        }
    }

    if (status == 0 && (!quads.empty() || !lines.empty())) {
        Vec3 t_wc = {rel_pose[0], rel_pose[1], rel_pose[2]};
        Mat3 r_wc = quat_to_mat3(rel_pose[3], rel_pose[4], rel_pose[5], rel_pose[6]);

        const float d2r = static_cast<float>(M_PI / 180.0);
        Mat3 r_disp = mat3_mul(
            rot_z(g_cfg.roll_offset_deg * d2r),
            mat3_mul(rot_x(g_cfg.pitch_offset_deg * d2r), rot_y(g_cfg.yaw_offset_deg * d2r)));

        float hfov_rad = g_cfg.hfov_deg * d2r;
        float fx = (W * 0.5f) / std::tan(hfov_rad * 0.5f);
        float fy = fx;
        float cx = W * 0.5f + g_cfg.cx_offset_px;
        float cy = H * 0.5f + g_cfg.cy_offset_px;
        const float near_z = -0.15f;

        auto world_to_disp_cam = [&](Vec3 p_w) -> Vec3 {
            Vec3 d = {p_w.x - t_wc.x, p_w.y - t_wc.y, p_w.z - t_wc.z};
            Vec3 c = mat3_transpose_mul_vec(r_wc, d);
            return mat3_mul_vec(r_disp, c);
        };

        if (!lines.empty()) {
            CGContextSetRGBStrokeColor(ctx, 0.0, 0.58, 0.45, 0.45);
            CGContextSetLineWidth(ctx, 1.5);
            CGContextSetLineCap(ctx, kCGLineCapRound);
            CGContextBeginPath(ctx);
            for (const auto& seg : lines) {
                Vec3 ca = world_to_disp_cam(seg.a);
                Vec3 cb = world_to_disp_cam(seg.b);
                if (ca.z > near_z && cb.z > near_z) continue;
                if (ca.z > near_z) {
                    float t = (near_z - ca.z) / (cb.z - ca.z);
                    ca = {ca.x + t * (cb.x - ca.x), ca.y + t * (cb.y - ca.y), near_z};
                } else if (cb.z > near_z) {
                    float t = (near_z - cb.z) / (ca.z - cb.z);
                    cb = {cb.x + t * (ca.x - cb.x), cb.y + t * (ca.y - cb.y), near_z};
                }
                float ua = cx + fx * (ca.x / (-ca.z));
                float va = cy + fy * (ca.y / (-ca.z));
                float ub = cx + fx * (cb.x / (-cb.z));
                float vb = cy + fy * (cb.y / (-cb.z));
                CGContextMoveToPoint(ctx, ua, va);
                CGContextAddLineToPoint(ctx, ub, vb);
            }
            CGContextStrokePath(ctx);
        }

        for (const auto& q : quads) {
            if (q.opacity <= 0.01f) continue;
            Vec3 cam_pts[4] = {
                world_to_disp_cam(q.v[0]),
                world_to_disp_cam(q.v[1]),
                world_to_disp_cam(q.v[2]),
                world_to_disp_cam(q.v[3])
            };
            auto clipped = clip_poly_near_z(cam_pts, 4, near_z);
            if (clipped.size() < 3) continue;

            float min_u = 1e9f, max_u = -1e9f, min_v = 1e9f, max_v = -1e9f;
            CGContextSetRGBFillColor(ctx, 0.0, 0.90, 0.25, q.opacity);
            CGContextBeginPath(ctx);
            for (size_t i = 0; i < clipped.size(); ++i) {
                float u = cx + fx * (clipped[i].x / (-clipped[i].z));
                float v = cy + fy * (clipped[i].y / (-clipped[i].z));
                min_u = std::fmin(min_u, u);
                max_u = std::fmax(max_u, u);
                min_v = std::fmin(min_v, v);
                max_v = std::fmax(max_v, v);
                if (i == 0) CGContextMoveToPoint(ctx, u, v);
                else CGContextAddLineToPoint(ctx, u, v);
            }
            CGContextClosePath(ctx);
            CGContextFillPath(ctx);
            if (max_u >= 0.0f && min_u <= W && max_v >= 0.0f && min_v <= H) {
                vis_quads++;
            }
        }
    }

    if (g_cfg.show_hud) {
        static NSDictionary* s_hud_attrs = nil;
        if (!s_hud_attrs) {
            NSMutableDictionary* m = [NSMutableDictionary dictionary];
            NSFont* font = [NSFont monospacedSystemFontOfSize:14 weight:NSFontWeightRegular];
            if (!font) font = [NSFont systemFontOfSize:14];
            if (font) m[NSFontAttributeName] = font;
            NSColor* color = [NSColor colorWithSRGBRed:0.0 green:0.78 blue:0.22 alpha:1.0];
            if (color) m[NSForegroundColorAttributeName] = color;
            s_hud_attrs = [m copy];
        }
        NSString* hud = [NSString stringWithFormat:@"%s | 6DoF=%s gen=%llu p=(%.2f,%.2f,%.2f) src=%s vis=%d/%lu rx=%llu",
                         banner.c_str(),
                         status == 0 ? "OK" : "INIT",
                         static_cast<unsigned long long>(cur_gen),
                         rel_pose[0], rel_pose[1], rel_pose[2],
                         src_tag,
                         vis_quads,
                         static_cast<unsigned long>(quads.size()),
                         g_state.udp_rx_count.load()];
        [hud drawAtPoint:NSMakePoint(24, H - 36) withAttributes:s_hud_attrs];
    }

    g_state.render_frames++;
}
@end

static CGDirectDisplayID screen_display_id(NSScreen* s) {
    if (!s) return 0;
    NSNumber* num = s.deviceDescription[@"NSScreenNumber"];
    return num ? static_cast<CGDirectDisplayID>([num unsignedIntValue]) : 0;
}

static void print_all_screens(const char* prefix) {
    NSArray<NSScreen*>* screens = [NSScreen screens];
    printf("%s (%lu screens):\n", prefix, static_cast<unsigned long>(screens.count));
    for (NSScreen* s in screens) {
        CGDirectDisplayID did = screen_display_id(s);
        NSRect f = s.frame;
        const char* name = s.localizedName ? [s.localizedName UTF8String] : "unknown";
        printf("  - screen=\"%s\" id=%u builtin=%d main=%d mirror=%d frame=(%.0f,%.0f %.0fx%.0f)\n",
               name, did,
               CGDisplayIsBuiltin(did) ? 1 : 0,
               CGDisplayIsMain(did) ? 1 : 0,
               CGDisplayIsInMirrorSet(did) ? 1 : 0,
               f.origin.x, f.origin.y, f.size.width, f.size.height);
    }
}

static CGDisplayModeRef find_best_60hz_mode(CGDirectDisplayID d, size_t target_w, size_t target_h) {
    CFArrayRef modes = CGDisplayCopyAllDisplayModes(d, nullptr);
    if (!modes) return nullptr;
    CGDisplayModeRef best = nullptr;
    CFIndex n = CFArrayGetCount(modes);
    for (CFIndex i = 0; i < n; ++i) {
        CGDisplayModeRef m = (CGDisplayModeRef)CFArrayGetValueAtIndex(modes, i);
        size_t w = CGDisplayModeGetWidth(m);
        size_t h = CGDisplayModeGetHeight(m);
        size_t pw = CGDisplayModeGetPixelWidth(m);
        double hz = CGDisplayModeGetRefreshRate(m);
        if (w == target_w && h == target_h && hz >= 59.0 && hz <= 61.0) {
            if (!best || (pw == target_w && CGDisplayModeGetPixelWidth(best) != target_w)) {
                best = m;
            }
        }
    }
    if (best) CFRetain(best);
    CFRelease(modes);
    return best;
}

static void ensure_external_display_extended() {
    uint32_t count = 0;
    if (CGGetOnlineDisplayList(0, nullptr, &count) != kCGErrorSuccess || count == 0) return;
    std::vector<CGDirectDisplayID> ids(count);
    if (CGGetOnlineDisplayList(count, ids.data(), &count) != kCGErrorSuccess) return;
    ids.resize(count);

    CGDirectDisplayID builtin_id = kCGNullDirectDisplay;
    std::vector<CGDirectDisplayID> ext_ids;
    bool any_mirror = false;
    for (CGDirectDisplayID d : ids) {
        if (CGDisplayIsInMirrorSet(d)) any_mirror = true;
        if (CGDisplayIsBuiltin(d)) builtin_id = d;
        else ext_ids.push_back(d);
    }
    if (ext_ids.empty()) return;

    if (any_mirror) {
        CGDisplayConfigRef cfg = nullptr;
        if (CGBeginDisplayConfiguration(&cfg) == kCGErrorSuccess) {
            for (CGDirectDisplayID d : ids) {
                CGConfigureDisplayMirrorOfDisplay(cfg, d, kCGNullDirectDisplay);
            }
            int32_t next_x = 0;
            if (builtin_id != kCGNullDirectDisplay) {
                CGConfigureDisplayOrigin(cfg, builtin_id, 0, 0);
                CGRect bb = CGDisplayBounds(builtin_id);
                next_x = static_cast<int32_t>(bb.size.width > 0 ? bb.size.width : 1920);
            }
            for (CGDirectDisplayID ext : ext_ids) {
                CGConfigureDisplayOrigin(cfg, ext, next_x, 0);
                CGRect eb = CGDisplayBounds(ext);
                next_x += static_cast<int32_t>(eb.size.width > 0 ? eb.size.width : 1920);
            }
            CGCompleteDisplayConfiguration(cfg, kCGConfigureForSession);
            usleep(400000);
        }
    }

    for (CGDirectDisplayID ext : ext_ids) {
        CGDisplayModeRef cur = CGDisplayCopyDisplayMode(ext);
        double cur_hz = cur ? CGDisplayModeGetRefreshRate(cur) : 0.0;
        size_t cur_w = cur ? CGDisplayModeGetWidth(cur) : 0;
        size_t cur_h = cur ? CGDisplayModeGetHeight(cur) : 0;
        if (cur) CFRelease(cur);
        if (cur_w != 1920 || cur_h != 1200 || cur_hz < 59.0 || cur_hz > 61.0) {
            CGDisplayModeRef m60 = find_best_60hz_mode(ext, 1920, 1200);
            if (!m60) m60 = find_best_60hz_mode(ext, 1920, 1080);
            if (m60) {
                CGDisplaySetDisplayMode(ext, m60, nullptr);
                CFRelease(m60);
            }
        }
    }
}

static NSScreen* pick_external_or_viture_screen() {
    NSArray<NSScreen*>* screens = [NSScreen screens];
    NSScreen* ext_fallback = nil;
    for (NSScreen* s in screens) {
        CGDirectDisplayID did = screen_display_id(s);
        if (did == 0 || CGDisplayIsBuiltin(did)) continue;
        if (!ext_fallback) ext_fallback = s;
        if (s.localizedName &&
            [s.localizedName rangeOfString:@"VITURE" options:NSCaseInsensitiveSearch].location != NSNotFound) {
            return s;
        }
    }
    return ext_fallback;
}

static NSScreen* wait_for_target_screen(bool windowed, bool allow_builtin, int timeout_ms) {
    if (windowed) {
        return [NSScreen mainScreen] ?: [NSScreen screens].firstObject;
    }

    auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (true) {
        [[NSRunLoop currentRunLoop] runUntilDate:[NSDate dateWithTimeIntervalSinceNow:0.05]];
        ensure_external_display_extended();
        NSScreen* ext = pick_external_or_viture_screen();
        if (ext) return ext;
        if (std::chrono::steady_clock::now() >= deadline) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
    }

    if (allow_builtin) {
        return [NSScreen mainScreen] ?: [NSScreen screens].firstObject;
    }
    return nil;
}

static bool ensure_camera_permission_macos() {
    AVAuthorizationStatus st = [AVCaptureDevice authorizationStatusForMediaType:AVMediaTypeVideo];
    printf("macOS Camera AVAuthorizationStatus: %ld (0=NotDetermined, 1=Restricted, 2=Denied, 3=Authorized)\n",
           static_cast<long>(st));
    if (st == AVAuthorizationStatusAuthorized) return true;
    if (st == AVAuthorizationStatusDenied || st == AVAuthorizationStatusRestricted) {
        fprintf(stderr,
                "Camera permission denied/restricted by macOS TCC. Enable camera access in System Settings -> Privacy & Security -> Camera.\n");
        return false;
    }

    [NSApp setActivationPolicy:NSApplicationActivationPolicyRegular];
    [NSApp activateIgnoringOtherApps:YES];

    std::atomic<bool> done{false};
    std::atomic<bool> granted{false};
    std::atomic<bool>* done_ptr = &done;
    std::atomic<bool>* granted_ptr = &granted;
    [AVCaptureDevice requestAccessForMediaType:AVMediaTypeVideo completionHandler:^(BOOL g) {
        granted_ptr->store(g == YES);
        done_ptr->store(true);
    }];

    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    while (!done && std::chrono::steady_clock::now() < deadline) {
        @autoreleasepool {
            NSEvent* ev = [NSApp nextEventMatchingMask:NSEventMaskAny
                                             untilDate:[NSDate dateWithTimeIntervalSinceNow:0.05]
                                                inMode:NSDefaultRunLoopMode
                                               dequeue:YES];
            if (ev) [NSApp sendEvent:ev];
        }
    }

    AVAuthorizationStatus after = [AVCaptureDevice authorizationStatusForMediaType:AVMediaTypeVideo];
    printf("macOS Camera AVAuthorizationStatus after request: %ld\n", static_cast<long>(after));
    return (after == AVAuthorizationStatusAuthorized) || granted.load();
}

int main(int argc, const char* argv[]) {
    setvbuf(stdout, nullptr, _IOLBF, 0);
    setvbuf(stderr, nullptr, _IOLBF, 0);
    std::signal(SIGPIPE, SIG_IGN);
    std::signal(SIGINT, sig_handler);
    std::signal(SIGTERM, sig_handler);

    if (const char* env_cache = std::getenv("ANDA_VITURE_CACHE")) {
        g_cfg.cache_dir = env_cache;
    } else {
        g_cfg.cache_dir = "/Volumes/HumanDev/anda_env/cache/viture";
    }

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--duration") == 0 && i + 1 < argc) {
            g_cfg.duration_sec = std::atof(argv[++i]);
        } else if (std::strcmp(argv[i], "--hz") == 0 && i + 1 < argc) {
            g_cfg.render_hz = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--pose-hz") == 0 && i + 1 < argc) {
            g_cfg.pose_hz = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--brightness") == 0 && i + 1 < argc) {
            g_cfg.brightness = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--eye-height") == 0 && i + 1 < argc) {
            g_cfg.eye_height = static_cast<float>(std::atof(argv[++i]));
        } else if (std::strcmp(argv[i], "--hfov") == 0 && i + 1 < argc) {
            g_cfg.hfov_deg = static_cast<float>(std::atof(argv[++i]));
        } else if (std::strcmp(argv[i], "--cx-offset") == 0 && i + 1 < argc) {
            g_cfg.cx_offset_px = static_cast<float>(std::atof(argv[++i]));
        } else if (std::strcmp(argv[i], "--cy-offset") == 0 && i + 1 < argc) {
            g_cfg.cy_offset_px = static_cast<float>(std::atof(argv[++i]));
        } else if (std::strcmp(argv[i], "--pitch-offset-deg") == 0 && i + 1 < argc) {
            g_cfg.pitch_offset_deg = static_cast<float>(std::atof(argv[++i]));
        } else if (std::strcmp(argv[i], "--yaw-offset-deg") == 0 && i + 1 < argc) {
            g_cfg.yaw_offset_deg = static_cast<float>(std::atof(argv[++i]));
        } else if (std::strcmp(argv[i], "--roll-offset-deg") == 0 && i + 1 < argc) {
            g_cfg.roll_offset_deg = static_cast<float>(std::atof(argv[++i]));
        } else if (std::strcmp(argv[i], "--predict-ms") == 0 && i + 1 < argc) {
            g_cfg.predict_ms = std::atof(argv[++i]);
        } else if (std::strcmp(argv[i], "--hud") == 0) {
            g_cfg.show_hud = true;
        } else if (std::strcmp(argv[i], "--diag-anchor") == 0) {
            g_cfg.diag_anchor = true;
        } else if (std::strcmp(argv[i], "--windowed") == 0) {
            g_cfg.windowed = true;
        } else if (std::strcmp(argv[i], "--allow-builtin") == 0) {
            g_cfg.allow_builtin = true;
        } else if (std::strcmp(argv[i], "--rgb-cam") == 0) {
            g_cfg.use_rgb_cam = true;
        } else if (std::strcmp(argv[i], "--authorize-camera-only") == 0) {
            g_cfg.authorize_camera_only = true;
        } else if (std::strcmp(argv[i], "--cache-dir") == 0 && i + 1 < argc) {
            g_cfg.cache_dir = argv[++i];
        } else if (std::strcmp(argv[i], "--udp-out-port") == 0 && i + 1 < argc) {
            g_cfg.udp_out_port = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--udp-in-port") == 0 && i + 1 < argc) {
            g_cfg.udp_in_port = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--rgb-tcp-port") == 0 && i + 1 < argc) {
            g_cfg.rgb_tcp_port = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--rgb-fps") == 0 && i + 1 < argc) {
            g_cfg.rgb_fps = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--save-rgb") == 0 && i + 1 < argc) {
            g_cfg.save_rgb_path = argv[++i];
        } else if (std::strcmp(argv[i], "--log-file") == 0 && i + 1 < argc) {
            g_cfg.log_file_path = argv[++i];
        }
    }

    open_native_log(g_cfg.log_file_path);
    ar_log("AndaAR starting (pose_hz=%d render_hz=%d predict_ms=%.1f)",
           g_cfg.pose_hz, g_cfg.render_hz, g_cfg.predict_ms);

    @autoreleasepool {
        [NSApplication sharedApplication];
        [NSApp setActivationPolicy:NSApplicationActivationPolicyAccessory];

        if (g_cfg.authorize_camera_only) {
            bool ok = ensure_camera_permission_macos();
            AVAuthorizationStatus st = [AVCaptureDevice authorizationStatusForMediaType:AVMediaTypeVideo];
            close_native_log();
            if (ok) return 0;
            if (st == AVAuthorizationStatusDenied || st == AVAuthorizationStatusRestricted) return 20;
            return 21;
        }

        std::error_code ec;
        std::filesystem::create_directories(g_cfg.cache_dir, ec);

        xr_device_provider_set_log_hook(sdk_log_hook);
        xr_device_provider_set_log_level(2);
        auto pids = find_carina_pids();
        if (pids.empty()) {
            ar_log("ERROR: No VITURE Carina device found over USB.");
            xr_device_provider_set_log_hook(nullptr);
            close_native_log();
            return 1;
        }
        int selected_pid = pids[0];
        XRDeviceProviderHandle handle = create_and_start_carina(selected_pid, true);
        if (!handle) {
            xr_device_provider_set_log_hook(nullptr);
            close_native_log();
            return 3;
        }

        XRCameraProviderHandle cam_handle = nullptr;
        if (g_cfg.use_rgb_cam) {
            if (ensure_camera_permission_macos()) {
                [NSApp setActivationPolicy:NSApplicationActivationPolicyAccessory];
                int cvid = xr_camera_provider_get_camera_vid(selected_pid);
                int cpid = xr_camera_provider_get_camera_pid(selected_pid);
                if (cpid != 0) {
                    cam_handle = xr_camera_provider_create(cvid, cpid);
                    if (!cam_handle) {
                        fprintf(stderr, "Warning: xr_camera_provider_create failed\n");
                    } else if (xr_camera_provider_start(cam_handle, rgb_cb, nullptr) != VITURE_GLASSES_SUCCESS) {
                        fprintf(stderr, "Warning: xr_camera_provider_start failed\n");
                        xr_camera_provider_destroy(cam_handle);
                        cam_handle = nullptr;
                    } else {
                        printf("Front RGB camera started (VID=0x%04X PID=0x%04X)\n", cvid, cpid);
                    }
                }
            } else {
                printf("Note: RGB camera skipped (not authorized by macOS).\n");
            }
        }

        NSScreen* screen = wait_for_target_screen(g_cfg.windowed, g_cfg.allow_builtin, 6000);
        print_all_screens("Detected macOS displays");
        if (!screen) {
            fprintf(stderr, "ERROR: No external VITURE display found within 6s timeout.\n");
            if (cam_handle) {
                xr_camera_provider_stop(cam_handle);
                xr_camera_provider_destroy(cam_handle);
            }
            xr_device_provider_stop(handle);
            xr_device_provider_shutdown(handle);
            xr_device_provider_destroy(handle);
            return 5;
        }

        NSRect sframe = screen.frame;
        NSRect win_frame = g_cfg.windowed
            ? NSMakeRect(sframe.origin.x + 80, sframe.origin.y + 80, 960, 600)
            : sframe;

        CGDirectDisplayID did = screen_display_id(screen);
        const char* sname = screen.localizedName ? [screen.localizedName UTF8String] : "unknown";
        printf("Target screen selected: \"%s\" id=%u builtin=%d frame=(%.0f,%.0f %.0fx%.0f)\n",
               sname, did, CGDisplayIsBuiltin(did) ? 1 : 0,
               win_frame.origin.x, win_frame.origin.y, win_frame.size.width, win_frame.size.height);

        NSRect local_content = g_cfg.windowed
            ? win_frame
            : NSMakeRect(0, 0, sframe.size.width, sframe.size.height);
        AndaARWindow* win = [[AndaARWindow alloc]
            initWithContentRect:local_content
                      styleMask:(g_cfg.windowed ? (NSWindowStyleMaskTitled | NSWindowStyleMaskClosable) : NSWindowStyleMaskBorderless)
                        backing:NSBackingStoreBuffered
                          defer:NO
                         screen:screen];
        [win setBackgroundColor:[NSColor blackColor]];
        [win setOpaque:YES];
        if (!g_cfg.windowed) {
            [win setLevel:NSScreenSaverWindowLevel];
            [win setCollectionBehavior:NSWindowCollectionBehaviorCanJoinAllSpaces |
                                       NSWindowCollectionBehaviorFullScreenAuxiliary |
                                       NSWindowCollectionBehaviorStationary];
        }

        AndaARView* view = [[AndaARView alloc] initWithFrame:NSMakeRect(0, 0, win_frame.size.width, win_frame.size.height)];
        [win setContentView:view];
        [win setFrame:win_frame display:YES];
        if (g_cfg.windowed) {
            [win makeKeyAndOrderFront:nil];
            [win makeFirstResponder:view];
            [NSApp activateIgnoringOtherApps:YES];
        } else {
            [win orderFrontRegardless];
        }

        NSScreen* actual_screen = win.screen ?: screen;
        CGDirectDisplayID actual_did = screen_display_id(actual_screen);
        if (!g_cfg.windowed && CGDisplayIsBuiltin(actual_did) && !g_cfg.allow_builtin) {
            [win setFrame:sframe display:YES];
            actual_screen = win.screen ?: screen;
            actual_did = screen_display_id(actual_screen);
        }
        const char* actual_name = actual_screen.localizedName ? [actual_screen.localizedName UTF8String] : "unknown";
        NSRect actual_frame = win.frame;
        printf("Window active on screen=\"%s\" (id=%u builtin=%d) frame=(%.0f,%.0f %.0fx%.0f)\n",
               actual_name, actual_did, CGDisplayIsBuiltin(actual_did) ? 1 : 0,
               actual_frame.origin.x, actual_frame.origin.y, actual_frame.size.width, actual_frame.size.height);

        id screen_obs = [[NSNotificationCenter defaultCenter]
            addObserverForName:NSApplicationDidChangeScreenParametersNotification
                        object:nil
                         queue:[NSOperationQueue mainQueue]
                    usingBlock:^(NSNotification*) {
            if (g_cfg.windowed || g_cfg.allow_builtin) return;
            NSScreen* s = pick_external_or_viture_screen();
            if (s) {
                [win setFrame:s.frame display:YES];
            } else {
                [win setLevel:NSNormalWindowLevel];
                [win orderOut:nil];
                g_running = false;
                printf("External VITURE display disconnected. Restored Mac screen and stopping.\n");
            }
        }];

        std::thread worker(sdk_and_udp_worker, &handle, selected_pid);
        std::thread rgb_srv;
        if (cam_handle != nullptr) {
            rgb_srv = std::thread(rgb_tcp_server_worker);
        }

        double interval = 1.0 / (g_cfg.render_hz > 0 ? g_cfg.render_hz : 60);
        NSTimer* timer = [NSTimer scheduledTimerWithTimeInterval:interval
                                                         repeats:YES
                                                           block:^(NSTimer* t) {
            if (!g_cfg.windowed && !g_cfg.allow_builtin) {
                NSScreen* cur_s = win.screen;
                CGDirectDisplayID cur_did = cur_s ? screen_display_id(cur_s) : 0;
                if (!cur_s || cur_did == 0 || CGDisplayIsBuiltin(cur_did)) {
                    [win setLevel:NSNormalWindowLevel];
                    [win orderOut:nil];
                    g_running = false;
                    printf("Window moved to builtin/nil screen on disconnect. Hiding window cleanly.\n");
                }
            }
            if (!g_running) {
                [win setLevel:NSNormalWindowLevel];
                [win orderOut:nil];
                [t invalidate];
                [NSApp stop:nil];
                NSEvent* ev = [NSEvent otherEventWithType:NSEventTypeApplicationDefined
                                                 location:NSZeroPoint
                                            modifierFlags:0
                                                timestamp:0
                                             windowNumber:0
                                                  context:nil
                                                  subtype:0
                                                    data1:0
                                                    data2:0];
                [NSApp postEvent:ev atStart:YES];
                return;
            }
            [view setNeedsDisplay:YES];
        }];
        (void)timer;

        [NSApp run];
        g_running = false;
        g_rgb.cv.notify_all();
        [[NSNotificationCenter defaultCenter] removeObserver:screen_obs];
        [win setLevel:NSNormalWindowLevel];
        [win orderOut:nil];
        [win close];
        if (worker.joinable()) worker.join();
        if (rgb_srv.joinable()) rgb_srv.join();

        if (cam_handle) {
            xr_camera_provider_stop(cam_handle);
            xr_camera_provider_destroy(cam_handle);
        }
        if (handle) {
            xr_device_provider_stop(handle);
            xr_device_provider_shutdown(handle);
            xr_device_provider_destroy(handle);
        }
    }

    ar_log("AR Session Summary: render_frames=%llu pose_ok=%llu pose_stable=%llu pose_err=%llu pose_cb=%llu vsync_cb=%llu imu_cb=%llu stereo_cb=%llu rgb_cb=%llu rgb_tcp_sent=%llu udp_tx=%llu udp_tx_err=%llu udp_rx=%llu",
           g_state.render_frames.load(),
           g_state.pose_poll_ok.load(),
           g_state.pose_poll_stable.load(),
           g_state.pose_poll_err.load(),
           g_state.pose_cb_count.load(),
           g_state.vsync_cb_count.load(),
           g_state.imu_cb_count.load(),
           g_state.stereo_cb_count.load(),
           g_state.rgb_cb_count.load(),
           g_state.rgb_tcp_sent.load(),
           g_state.udp_tx_count.load(),
           g_state.udp_tx_err.load(),
           g_state.udp_rx_count.load());
    xr_device_provider_set_log_hook(nullptr);
    close_native_log();
    return g_exit_code.load();
}
