#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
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

#ifndef ANDA_NO_SDL
#include <SDL2/SDL.h>
#include <GLES2/gl2.h>
#endif

#include "carina_process.hpp"

#include "../../carina_lab/lab_trace.hpp"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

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

#ifndef ANDA_NO_SDL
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

static Mat3 rot_z(float rad) {
    float c = std::cos(rad), s = std::sin(rad);
    return {{ c, -s, 0, s, c, 0, 0, 0, 1 }};
}
#endif

static Mat3 rot_y(float rad) {
    float c = std::cos(rad), s = std::sin(rad);
    return {{ c, 0, s, 0, 1, 0, -s, 0, c }};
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
    int volume = -1; // -1 preserves glasses current audio volume (V0.3.4 compatibility)
    float eye_height = 2.15f;
    std::atomic<float> hfov_deg = 44.5f;
    std::atomic<float> cx_offset_px = 0.0f;
    std::atomic<float> cy_offset_px = 0.0f;
    std::atomic<float> pitch_offset_deg = 0.0f;
    std::atomic<float> yaw_offset_deg = 0.0f;
    std::atomic<float> roll_offset_deg = 0.0f;
    double predict_ms = 12.0;
    bool show_hud = false;
    std::atomic<bool> diag_anchor{false};
    bool windowed = false;
    bool headless = false;
    bool mock_mode = false;
    bool use_rgb_cam = false;
    int forced_pid = 0;
    int display_index = -1;
    std::string display_mode = "keep"; // keep | 1200p | 1080p
    std::string video_driver = "auto"; // auto | wayland | x11 | kmsdrm
    int udp_out_port = 50051;
    int udp_in_port = 50052;
    int rgb_tcp_port = 50053;
    int rgb_fps = 15;
    int udp_tx_hz = 30;
    bool vio_diag = false;
    bool always_swap = false;
    std::string cache_dir;
    std::string save_rgb_path;
    std::string stats_file;
    std::string log_file_path;
    // Laboratorio Carina (lab_trace.hpp): trazas, callbacks opcionales del SDK, recuperacion y fuente de render
    std::string trace_dir;
    bool sdk_pose_cb = true;
    bool sdk_vsync_cb = true;
    std::string recovery = "on";   // on | observe (registra disparos sin reset/L2; las lineas se ocultan igual)
    std::string render_pose = "pred";  // pred | poll
};

struct SharedState {
    std::mutex mtx;
    float rel_pose[7] = {0, 0, 0, 1, 0, 0, 0};
    float render_rel_pose[7] = {0, 0, 0, 1, 0, 0, 0};
    uint64_t latest_pose_ns = 0;
    std::atomic<const char*> carina_state{"starting"};
    std::atomic<int> carina_pid{-1};
    int pose_status = 1;
    bool ref_locked_stable = false;
    Vec3 pos_ref{0, 0, 0};
    float yaw_ref = 0.0f;
    uint64_t recenter_gen = 1;
    bool recenter_req = false;
    std::string hud_banner = "ANDA UNO Q v0.3.6";
    std::atomic<uint64_t> pose_seq{0};
    std::atomic<bool> has_nonempty_scene{false};
    std::atomic<bool> vio_drift_suspect{false};
    std::atomic<uint64_t> vio_drift_events{0};
    double pose_speed_mps = 0.0;


    std::atomic<uint64_t> pose_poll_ok{0};
    std::atomic<uint64_t> pose_poll_stable{0};
    std::atomic<uint64_t> pose_poll_err{0};
    std::atomic<uint64_t> imu_cb_count{0};
    std::atomic<uint64_t> stereo_cb_count{0};
    std::atomic<uint64_t> rgb_cb_count{0};
    std::atomic<uint64_t> udp_tx_count{0};
    std::atomic<uint64_t> udp_tx_err{0};
    std::atomic<uint64_t> udp_rx_count{0};
    std::atomic<uint64_t> render_frames{0};
    std::atomic<uint64_t> dropped_frames{0};
    std::atomic<uint64_t> rgb_tcp_sent{0};

    std::vector<Quad3D> ext_quads;
    std::vector<LineSeg3D> ext_lines;
    uint64_t ext_gen = 0;
    std::chrono::steady_clock::time_point ext_tp{};
    bool has_ext_scene = false;

    std::string gl_vendor = "headless";
    std::string gl_renderer = "headless";
    std::string gl_version = "none";
    std::string video_driver = "headless";
    int render_w = 0;
    int render_h = 0;
};

static AppConfig g_cfg;
static lab::Trace g_trace;
static SharedState g_state;
static std::atomic<bool> g_running{true};

// ---------------------------------------------------------------- log nativo (portado de macOS v0.3.6)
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
    if (auto* truncate = std::fopen(path.c_str(), "w")) std::fclose(truncate);
    g_log_fp = std::fopen(path.c_str(), "a");
    if (g_log_fp) setvbuf(g_log_fp, nullptr, _IOLBF, 0);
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
    if (g_trace.enabled()) {
        char tb[512];
        va_list tap;
        va_start(tap, fmt);
        std::vsnprintf(tb, sizeof(tb), fmt, tap);
        va_end(tap);
        g_trace.event("NATIVE_LOG", "%s", tb);
    }
    char msg[2048];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);
    double elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - g_log_t0).count();
    std::lock_guard<std::mutex> lk(g_log_mtx);
    std::printf("[+%7.3fs] %s\n", elapsed_s, msg);
    std::fflush(stdout);
    if (g_log_fp) {
        std::fprintf(g_log_fp, "[+%7.3fs] %s\n", elapsed_s, msg);
        std::fflush(g_log_fp);
    }
}

static void sig_handler(int) { g_running = false; }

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

    if (std::strstr(buf, "\"cmd\"")) {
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
        if (std::strstr(buf, "\"reset_vio\"")) {
            out_is_cmd = true;
            out_cmd = "reset_vio";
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

#ifndef ANDA_NO_SDL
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
#endif

static void generate_mock_pose_and_imu(double t_sec, float pose[7], float imu[6], int& status) {
    // Smooth walking-like forward motion + slight downward gaze pitch for testing GLES2 & core without glasses
    const float speed = (t_sec >= 1.5) ? 0.65f : 0.0f;
    const float dist = (t_sec >= 1.5) ? speed * static_cast<float>(t_sec - 1.5) : 0.0f;
    const float pitch_rad = -46.0f * static_cast<float>(M_PI / 180.0); // looking down in GL (-Z forward, X right)
    const float cp = std::cos(pitch_rad * 0.5f);
    const float sp = std::sin(pitch_rad * 0.5f);
    pose[0] = 0.0f;
    pose[1] = 0.0f;
    pose[2] = -dist;
    pose[3] = cp;
    pose[4] = sp;
    pose[5] = 0.0f;
    pose[6] = 0.0f;
    status = 0;

    float bob = (t_sec >= 1.5) ? 1.4f * std::sin(2.0f * static_cast<float>(M_PI) * 1.85f * static_cast<float>(t_sec)) : 0.0f;
    imu[0] = 0.0f;
    imu[1] = 0.0f;
    imu[2] = 9.72f + bob;
    imu[3] = 0.0f;
    imu[4] = 0.0f;
    imu[5] = 0.0f;
}

static void sdk_and_udp_worker(const char* argv0) {
    carina::OwnerProcess owner(carina::sibling_owner(argv0), {
        std::to_string(g_cfg.forced_pid), std::to_string(g_cfg.pose_hz), std::to_string(g_cfg.brightness),
        std::to_string(g_cfg.volume), std::to_string(g_cfg.rgb_tcp_port), std::to_string(g_cfg.rgb_fps),
        std::to_string(g_cfg.predict_ms), std::to_string(g_cfg.sdk_pose_cb), std::to_string(g_cfg.sdk_vsync_cb),
        std::to_string(g_cfg.use_rgb_cam), g_cfg.display_mode, g_cfg.cache_dir, g_cfg.log_file_path,
        g_cfg.trace_dir, g_cfg.save_rgb_path
    }, g_cfg.recovery == "observe", g_cfg.sdk_pose_cb, ar_log);
    int tx_sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (tx_sock >= 0) {
        fcntl(tx_sock, F_SETFD, FD_CLOEXEC);
        fcntl(tx_sock, F_SETFL, O_NONBLOCK);
    }
    sockaddr_in tx_addr{};
    tx_addr.sin_family = AF_INET;
    tx_addr.sin_port = htons(static_cast<uint16_t>(g_cfg.udp_out_port));
    inet_pton(AF_INET, "127.0.0.1", &tx_addr.sin_addr);

    int rx_sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (rx_sock >= 0) {
        int yes = 1;
        setsockopt(rx_sock, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
        fcntl(rx_sock, F_SETFD, FD_CLOEXEC);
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
    const auto tx_period = std::chrono::microseconds(1000000 / (g_cfg.udp_tx_hz > 0 ? g_cfg.udp_tx_hz : 30));
    // Tolerancia de medio tick: con el bucle a 60 Hz y UDP a 30 Hz, el jitter del reloj hacia que 2 ticks
    // midieran 33.2 ms < 33.3 ms y el envio esperaba un tercer tick (~21 Hz reales en vez de 30 Hz).
    const auto tx_gate = tx_period - period / 2;
    auto last_udp_tx_tp = t0 - tx_period;
    int prev_tx_status = -1;
    uint64_t prev_tx_gen = 0, prev_tx_ns = 0, prev_tx_epoch = 0, epoch = 0, traced_poll = 0;
    carina::Imu tx_imu{};

    bool has_prev_pose = false;
    float prev_pose_pos[3] = {0.0f, 0.0f, 0.0f};
    auto prev_pose_tp = t0;
    uint64_t prev_speed_gen = 0;
    double pose_speed_ema = 0.0;
    double drift_hold_s = 0.0;
    auto last_drift_check_tp = t0;

    bool tx_err_logged = false;
    bool diag_logged = false;
    bool first_pose_logged = false;
    char rx_buf[65536];
    std::vector<Quad3D> parsed_quads;
    std::vector<LineSeg3D> parsed_lines;

    // ---- Recuperacion Carina, guardia de divergencia y salud (portado de macOS v0.3.6)
    struct PoseWinSample { double t_s; float x, y, z; double acc_dev; double gyr; };
    std::deque<PoseWinSample> pose_win;
    std::deque<std::pair<double, double>> v_hist;
    int hi_speed_bucket = 0;
    int ramp_bucket = 0;
    auto div_latch_until = t0;
    auto clear_div_state = [&]() {
        pose_win.clear();
        v_hist.clear();
        hi_speed_bucket = 0;
        ramp_bucket = 0;
    };

    auto clear_scene = []() {
        g_state.has_ext_scene = false;
        g_state.ext_quads.clear();
        g_state.ext_lines.clear();
        g_state.has_nonempty_scene = false;
    };

    auto hide_lines_now = [&]() {
        std::lock_guard<std::mutex> lk(g_state.mtx);
        g_state.pose_status = 1;
        g_state.latest_pose_ns = 0;
        g_state.pose_speed_mps = 0.0;
        g_state.ref_locked_stable = false;
        clear_scene();
    };

    while (g_running) {
        auto now = std::chrono::steady_clock::now();
        double t_sec = std::chrono::duration<double>(now - t0).count();
        if (g_cfg.duration_sec > 0.0 && t_sec >= g_cfg.duration_sec) {
            g_running = false;
            break;
        }

        bool manual_reset = false;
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
                            if (g_state.pose_status != 0) manual_reset = true;
                        } else if (cmd == "reset_vio") {
                            manual_reset = true;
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
                        // Reject scenes authored for any other world, including during recovery.
                        if (g_state.pose_status == 0 && (pkt_gen == g_state.recenter_gen ||
                                                        (g_cfg.mock_mode && pkt_gen == 0))) {
                            g_state.ext_quads = parsed_quads;
                            g_state.ext_lines = parsed_lines;
                            g_state.ext_gen = pkt_gen;
                            g_state.ext_tp = now;
                            g_state.has_ext_scene = true;
                            g_state.udp_rx_count++;
                            g_state.has_nonempty_scene = !parsed_quads.empty() || !parsed_lines.empty();
                        }
                    }
                }
            }
        }

        carina::Snapshot sample;
        carina::Imu imu;
        bool usable = false;
        if (g_cfg.mock_mode) {
            generate_mock_pose_and_imu(t_sec, sample.pose, imu.values, sample.status);
            sample.req_ns = sample.done_ns = sample.pose_ns = steady_now_ns();
            sample.rc = 0;
            imu.sdk_ts = t_sec;
            imu.count = 1;
            for (int k = 0; k < 3; ++k) {
                imu.acc_sum[k] = imu.values[k];
                imu.gyr_sq_sum += double(imu.values[k + 3]) * imu.values[k + 3];
            }
            g_state.imu_cb_count++;
            usable = sample.status == 0;
            g_state.carina_state = "mock";
            if (manual_reset) {
                std::lock_guard<std::mutex> lk(g_state.mtx);
                g_state.recenter_req = true;
            }
        } else {
            const auto health = owner.tick(steady_now_ns(), g_cfg.render_pose == "pred" &&
                g_cfg.predict_ms > 0 && (g_cfg.diag_anchor || g_state.has_nonempty_scene), manual_reset);
            usable = health.usable;
            sample = owner.latest();
            imu = owner.imu();
            g_state.carina_state = health.state;
            g_state.carina_pid = owner.pid();
            const auto& counts = owner.counts();
            g_state.imu_cb_count = counts.imu_count;
            g_state.stereo_cb_count = counts.stereo_count;
            g_state.rgb_cb_count = counts.rgb_count;
            g_state.rgb_tcp_sent = counts.rgb_sent;
            if (epoch != owner.epoch()) {
                hide_lines_now();
                epoch = owner.epoch();
                tx_imu = {};
                clear_div_state();
                div_latch_until = now;
            }
        }
        const uint64_t tick_ns = steady_now_ns();
        const bool new_poll = sample.done_ns > traced_poll;
        if (new_poll) {
            traced_poll = sample.done_ns;
            if (sample.rc == 0 && carina::valid_pose(sample.pose)) g_state.pose_poll_ok++;
            else g_state.pose_poll_err++;
            if (g_trace.enabled()) {
                lab::PollRec tr{};
                tr.t_req_ns = sample.req_ns;
                tr.t_done_ns = sample.done_ns;
                tr.rc = sample.rc;
                tr.status = sample.status;
                std::memcpy(tr.pose, sample.pose, sizeof(tr.pose));
                tr.predict_s = static_cast<float>(g_cfg.predict_ms * 1e-3);
                tr.pred_rc = sample.pred_rc;
                tr.pred_status = sample.pred_status;
                std::memcpy(tr.pred, sample.pred, sizeof(tr.pred));
                {
                    std::lock_guard<std::mutex> lk(g_state.mtx);
                    tr.gen = g_state.recenter_gen;
                }
                g_trace.poll.push(&tr);
            }
        }
        carina::accumulate(tx_imu, imu);
        const auto& pose = sample.pose;
        const auto& pred_pose = sample.pred;
        int status = usable ? 0 : 1;
        const bool pred_ok = sample.pred_rc == 0 && sample.pred_status == 0 && carina::valid_pose(pred_pose);
        const double inv_n = imu.count ? 1.0 / imu.count : 0;
        const double acc_mag_cur = std::hypot(imu.acc_sum[0], imu.acc_sum[1], imu.acc_sum[2]) * inv_n;
        const double acc_dev_cur = std::fabs(acc_mag_cur - 9.81);
        const double gyr_cur = std::sqrt(imu.gyr_sq_sum * inv_n);
        float rel_out[7]{0, 0, 0, 1, 0, 0, 0};
        uint64_t gen_out = 0;

        if (now < div_latch_until) status = 1;
        if (!g_running) break;
        if (status == 0 && !g_cfg.mock_mode && new_poll) {
        float step_d = 0.0f;
        if (!pose_win.empty() && (t_sec - pose_win.back().t_s) <= 0.25) {
            const auto& prev_s = pose_win.back();
            float dx = pose[0] - prev_s.x;
            float dy = pose[1] - prev_s.y;
            float dz = pose[2] - prev_s.z;
            step_d = std::sqrt(dx * dx + dy * dy + dz * dz);
        }
        pose_win.push_back({t_sec, pose[0], pose[1], pose[2], acc_dev_cur, gyr_cur});
        while (pose_win.size() > 2 && (t_sec - pose_win.front().t_s) > 0.28) pose_win.pop_front();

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
        for (const auto& sp : pose_win) acc_dev_sum += sp.acc_dev;
        double acc_dev_mean = acc_dev_sum / static_cast<double>(pose_win.size());

        v_hist.push_back({t_sec, v_win});
        while (v_hist.size() > 2 && (t_sec - v_hist.front().first) > 0.85) v_hist.pop_front();
        double dv_08 = (t_sec - v_hist.front().first >= 0.55) ? (v_win - v_hist.front().second) : 0.0;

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
            div_latch_until = now + std::chrono::milliseconds(450);
        }
        }

        if (status == 0) {
            if (new_poll) g_state.pose_poll_stable++;
            if (!first_pose_logged) {
                first_pose_logged = true;
                ar_log("First Carina pose stable%s: status=%d p=(%.4f,%.4f,%.4f) q=(%.4f,%.4f,%.4f,%.4f)",
                       g_cfg.mock_mode ? " [MOCK]" : "",
                       status, pose[0], pose[1], pose[2], pose[3], pose[4], pose[5], pose[6]);
            }

            {
                std::lock_guard<std::mutex> lk(g_state.mtx);
                g_state.pose_status = status;
                g_state.latest_pose_ns = sample.pose_ns;

                Mat3 r_wc = quat_to_mat3(pose[3], pose[4], pose[5], pose[6]);
                float right_xz = std::hypot(r_wc.m[0], r_wc.m[6]);
                float cur_yaw = (right_xz > 0.25f)
                    ? std::atan2(-r_wc.m[6], r_wc.m[0])
                    : std::atan2(r_wc.m[2], r_wc.m[8]);
                bool lock_stable_now = (!g_state.ref_locked_stable && status == 0);
                bool do_recenter = (g_state.recenter_req && status == 0);
                if (lock_stable_now || do_recenter) {
                    g_state.pos_ref = {pose[0], pose[1], pose[2]};
                    g_state.yaw_ref = cur_yaw;
                    g_state.ref_locked_stable = true;
                    g_state.recenter_req = false;
                    ++g_state.recenter_gen;
                    clear_scene();
                }
                gen_out = g_state.recenter_gen;

                if (status != 0 || gen_out != prev_speed_gen) {
                    has_prev_pose = false;
                    pose_speed_ema = 0.0;
                    prev_speed_gen = gen_out;
                } else {
                    if (has_prev_pose) {
                        double dt_p = std::chrono::duration<double>(now - prev_pose_tp).count();
                        if (dt_p >= 0.01) {
                            double dx = static_cast<double>(pose[0]) - prev_pose_pos[0];
                            double dy = static_cast<double>(pose[1]) - prev_pose_pos[1];
                            double dz = static_cast<double>(pose[2]) - prev_pose_pos[2];
                            double inst_spd = std::sqrt(dx * dx + dy * dy + dz * dz) / dt_p;
                            if (std::isfinite(inst_spd)) {
                                pose_speed_ema = 0.75 * pose_speed_ema + 0.25 * inst_spd;
                            }
                            prev_pose_pos[0] = pose[0];
                            prev_pose_pos[1] = pose[1];
                            prev_pose_pos[2] = pose[2];
                            prev_pose_tp = now;
                        }
                    } else {
                        prev_pose_pos[0] = pose[0];
                        prev_pose_pos[1] = pose[1];
                        prev_pose_pos[2] = pose[2];
                        prev_pose_tp = now;
                        has_prev_pose = true;
                    }
                }
                g_state.pose_speed_mps = pose_speed_ema;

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
                if (g_cfg.render_pose == "pred" && pred_ok) {
                    to_rel_pose(pred_pose, g_state.render_rel_pose);
                } else {
                    std::memcpy(g_state.render_rel_pose, g_state.rel_pose, sizeof(g_state.render_rel_pose));
                }
                std::memcpy(rel_out, g_state.rel_pose, sizeof(rel_out));
            }

        } else {
            hide_lines_now();
            clear_div_state();
            has_prev_pose = false;
            pose_speed_ema = 0.0;
            std::lock_guard<std::mutex> lk(g_state.mtx);
            gen_out = g_state.recenter_gen;
        }

        if (g_cfg.vio_diag && !diag_logged && !first_pose_logged && t_sec >= 3.5 && sample.stereo_w > 0) {
            diag_logged = true;
            ar_log("VIO acquiring stereo=%dx%d mean_L=%.1f mean_R=%.1f",
                   sample.stereo_w, sample.stereo_h, sample.stereo_mean_l, sample.stereo_mean_r);
        }

        const auto packet_ns = status == 0 ? sample.done_ns : tick_ns;
        const bool changed = status != prev_tx_status || gen_out != prev_tx_gen || epoch != prev_tx_epoch;
        // A pose queued before the latest heartbeat must never overtake it.
        if (packet_ns > prev_tx_ns && (changed || now - last_udp_tx_tp >= tx_gate)) {
            const double weight = tx_imu.count ? 1.0 / tx_imu.count : 0.0;
            const double ax = tx_imu.acc_sum[0] * weight;
            const double ay = tx_imu.acc_sum[1] * weight;
            const double az = tx_imu.acc_sum[2] * weight;
            const double gyr = std::sqrt(tx_imu.gyr_sq_sum * weight);
            const auto n = tx_imu.count;
            const double dt = std::chrono::duration<double>(now - last_drift_check_tp).count();
            last_drift_check_tp = now;
            const bool still = n > 0 && gyr < 0.08 && std::fabs(std::hypot(ax, ay, az) - 9.75) < 0.25;
            if (!g_cfg.mock_mode && status == 0 && pose_speed_ema > 0.35 && still) {
                drift_hold_s += dt <= 0.25 ? dt : 0.0;
                if (drift_hold_s >= 0.40 && !g_state.vio_drift_suspect.exchange(true)) {
                    g_state.vio_drift_events++;
                    ar_log("VIO drift suspected (speed=%.2fm/s while IMU still)", pose_speed_ema);
                }
            } else {
                drift_hold_s = 0.0;
                g_state.vio_drift_suspect = false;
            }

            if (tx_sock >= 0) {
                char msg[1800];
                const float invalid[7]{0, 0, 0, 1, 0, 0, 0};
                const float* raw = carina::valid_pose(pose) ? pose : invalid;
                const auto& values = tx_imu.values;
                int len = snprintf(msg, sizeof(msg),
                    "{\"mono_ns\":%llu,\"seq\":%llu,\"t\":%.4f,\"gen\":%llu,\"predict_ms\":%.1f,"
                    "\"pose\":[%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f],"
                    "\"raw_pose\":[%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f],"
                    "\"imu\":[%.5f,%.5f,%.5f,%.5f,%.5f,%.5f],\"imu_ts\":%.7f,"
                    "\"imu_agg\":[%.5f,%.5f,%.5f,%.5f,%.2f,%u],\"status\":%d,"
                    "\"imu_count\":%llu,\"stereo_count\":%llu,\"rgb_count\":%llu,"
                    "\"sdk_epoch\":%llu,\"sdk_health\":\"%s\",\"sdk_owner_pid\":%d}",
                    static_cast<unsigned long long>(packet_ns), static_cast<unsigned long long>(++g_state.pose_seq),
                    t_sec, static_cast<unsigned long long>(gen_out), g_cfg.predict_ms,
                    rel_out[0], rel_out[1], rel_out[2], rel_out[3], rel_out[4], rel_out[5], rel_out[6],
                    raw[0], raw[1], raw[2], raw[3], raw[4], raw[5], raw[6],
                    values[0], values[1], values[2], values[3], values[4], values[5], tx_imu.sdk_ts,
                    ax, ay, az, gyr, tx_imu.jerk_max, n, status,
                    static_cast<unsigned long long>(g_state.imu_cb_count.load()),
                    static_cast<unsigned long long>(g_state.stereo_cb_count.load()),
                    static_cast<unsigned long long>(g_state.rgb_cb_count.load()),
                    static_cast<unsigned long long>(epoch), g_state.carina_state.load(), g_state.carina_pid.load());
                if (len > 0 && len < static_cast<int>(sizeof(msg))) {
                    ssize_t sent = sendto(tx_sock, msg, static_cast<size_t>(len), 0,
                                          reinterpret_cast<sockaddr*>(&tx_addr), sizeof(tx_addr));
                    if (sent < 0) {
                        g_state.udp_tx_err++;
                        if (!tx_err_logged) {
                            tx_err_logged = true;
                            ar_log("Warning: UDP TX port %d failed (errno=%d)", g_cfg.udp_out_port, errno);
                        }
                    } else {
                        g_state.udp_tx_count++;
                    }
                }
            }
            tx_imu = {};
            last_udp_tx_tp = now;
            prev_tx_status = status;
            prev_tx_gen = gen_out;
            prev_tx_epoch = epoch;
            prev_tx_ns = packet_ns;
        }

        next_tick += period;
        auto after = std::chrono::steady_clock::now();
        if (next_tick < after) {
            next_tick = after;
        }
        std::this_thread::sleep_until(next_tick);
    }

    if (tx_sock >= 0) close(tx_sock);
    if (rx_sock >= 0) close(rx_sock);
    owner.stop();
}

#ifndef ANDA_NO_SDL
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
#endif

static void write_stats_json_atomic(
    const std::string& path,
    double render_fps,
    double frame_ms_avg,
    double frame_ms_p95,
    double pose_hz,
    double imu_hz,
    double rgb_hz,
    double udp_tx_hz,
    double udp_rx_hz,
    double scene_age_ms,
    double pose_to_render_ms
) {
    if (path.empty()) return;
    std::error_code ec;
    auto parent = std::filesystem::path(path).parent_path();
    if (!parent.empty()) std::filesystem::create_directories(parent, ec);

    std::string tmp = path + ".tmp";
    FILE* f = std::fopen(tmp.c_str(), "w");
    if (!f) return;
    std::string gl_r, gl_v, vid_d;
    int rw = 0, rh = 0, pstat = 1;
    double pspd = 0.0;
    {
        std::lock_guard<std::mutex> lk(g_state.mtx);
        gl_r = g_state.gl_renderer;
        gl_v = g_state.gl_version;
        vid_d = g_state.video_driver;
        rw = g_state.render_w;
        rh = g_state.render_h;
        pstat = g_state.pose_status;
        pspd = g_state.pose_speed_mps;
    }
    fprintf(
        f,
        "{\"render_fps\":%.2f,\"frame_ms_avg\":%.3f,\"frame_ms_p95\":%.3f,"
        "\"dropped_frames\":%llu,\"pose_hz\":%.2f,\"imu_hz\":%.2f,\"rgb_hz\":%.2f,"
        "\"udp_tx_hz\":%.2f,\"udp_rx_hz\":%.2f,\"scene_age_ms\":%.2f,"
        "\"pose_to_render_ms\":%.2f,\"pose_status\":%d,\"pose_speed_mps\":%.3f,"
        "\"vio_drift_suspect\":%s,\"vio_drift_events\":%llu,"
        "\"sdk_health\":\"%s\",\"sdk_owner_pid\":%d,"
        "\"gl_renderer\":\"%s\",\"gl_version\":\"%s\","
        "\"video_driver\":\"%s\",\"width\":%d,\"height\":%d}\n",
        render_fps,
        frame_ms_avg,
        frame_ms_p95,
        static_cast<unsigned long long>(g_state.dropped_frames.load()),
        pose_hz,
        imu_hz,
        rgb_hz,
        udp_tx_hz,
        udp_rx_hz,
        scene_age_ms,
        pose_to_render_ms,
        pstat,
        pspd,
        g_state.vio_drift_suspect.load() ? "true" : "false",
        static_cast<unsigned long long>(g_state.vio_drift_events.load()),
        g_state.carina_state.load(), g_state.carina_pid.load(),
        gl_r.c_str(),
        gl_v.c_str(),
        vid_d.c_str(),
        rw,
        rh
    );
    std::fclose(f);
    std::rename(tmp.c_str(), path.c_str());
}

#ifndef ANDA_NO_SDL
static GLuint compile_shader(GLenum type, const char* src) {
    GLuint s = glCreateShader(type);
    glShaderSource(s, 1, &src, nullptr);
    glCompileShader(s);
    GLint ok = 0;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[512];
        glGetShaderInfoLog(s, sizeof(log), nullptr, log);
        fprintf(stderr, "GLES2 shader compile error: %s\n", log);
        glDeleteShader(s);
        return 0;
    }
    return s;
}

static GLuint create_gles2_program(GLint& out_a_pos, GLint& out_u_color) {
    const char* vs_src =
        "attribute vec2 a_pos;\n"
        "void main() {\n"
        "  gl_Position = vec4(a_pos, 0.0, 1.0);\n"
        "}\n";
    const char* fs_src =
        "precision mediump float;\n"
        "uniform vec4 u_color;\n"
        "void main() {\n"
        "  gl_FragColor = u_color;\n"
        "}\n";
    GLuint vs = compile_shader(GL_VERTEX_SHADER, vs_src);
    GLuint fs = compile_shader(GL_FRAGMENT_SHADER, fs_src);
    if (!vs || !fs) {
        if (vs) glDeleteShader(vs);
        if (fs) glDeleteShader(fs);
        return 0;
    }
    GLuint prog = glCreateProgram();
    glAttachShader(prog, vs);
    glAttachShader(prog, fs);
    glLinkProgram(prog);
    glDeleteShader(vs);
    glDeleteShader(fs);
    GLint ok = 0;
    glGetProgramiv(prog, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[512];
        glGetProgramInfoLog(prog, sizeof(log), nullptr, log);
        fprintf(stderr, "GLES2 program link error: %s\n", log);
        glDeleteProgram(prog);
        return 0;
    }
    out_a_pos = glGetAttribLocation(prog, "a_pos");
    out_u_color = glGetUniformLocation(prog, "u_color");
    return prog;
}

static int pick_target_display_index() {
    int n = SDL_GetNumVideoDisplays();
    if (n <= 0) return 0;
    if (g_cfg.display_index >= 0 && g_cfg.display_index < n) {
        return g_cfg.display_index;
    }
    for (int i = 0; i < n; ++i) {
        const char* nm = SDL_GetDisplayName(i);
        if (!nm) continue;
        std::string s(nm);
        for (char& c : s) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
        if (s.find("VITURE") != std::string::npos) {
            return i;
        }
    }
    return (n > 1) ? 1 : 0;
}

static int run_gles2_render_loop() {
    if (g_cfg.video_driver != "auto") {
        setenv("SDL_VIDEODRIVER", g_cfg.video_driver.c_str(), 1);
    }
    if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_EVENTS) != 0) {
        if (g_cfg.video_driver == "auto") {
            fprintf(stderr, "SDL_Init default failed (%s); retrying with SDL_VIDEODRIVER=kmsdrm...\n", SDL_GetError());
            setenv("SDL_VIDEODRIVER", "kmsdrm", 1);
            if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_EVENTS) != 0) {
                fprintf(stderr, "ERROR: SDL_Init failed: %s\n", SDL_GetError());
                return 6;
            }
        } else {
            fprintf(stderr, "ERROR: SDL_Init(%s) failed: %s\n", g_cfg.video_driver.c_str(), SDL_GetError());
            return 6;
        }
    }

    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_ES);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 2);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 0);
    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
    SDL_GL_SetAttribute(SDL_GL_RED_SIZE, 8);
    SDL_GL_SetAttribute(SDL_GL_GREEN_SIZE, 8);
    SDL_GL_SetAttribute(SDL_GL_BLUE_SIZE, 8);
    SDL_GL_SetAttribute(SDL_GL_ALPHA_SIZE, 8);

    int disp_idx = pick_target_display_index();
    int n_disp = SDL_GetNumVideoDisplays();
    printf("Detected SDL displays (%d), driver=%s:\n", n_disp, SDL_GetCurrentVideoDriver() ?: "unknown");
    for (int i = 0; i < n_disp; ++i) {
        SDL_Rect b{};
        SDL_GetDisplayBounds(i, &b);
        printf("  - [%d] \"%s\" bounds=(%d,%d %dx%d)%s\n",
               i, SDL_GetDisplayName(i) ?: "unknown", b.x, b.y, b.w, b.h,
               i == disp_idx ? " [SELECTED]" : "");
    }

    SDL_Rect db{};
    if (SDL_GetDisplayBounds(disp_idx, &db) != 0) {
        db = {0, 0, 1920, 1080};
    }

    Uint32 win_flags = SDL_WINDOW_OPENGL | SDL_WINDOW_SHOWN;
    int wx = db.x, wy = db.y, ww = db.w, wh = db.h;
    if (g_cfg.windowed) {
        win_flags |= SDL_WINDOW_RESIZABLE;
        wx = db.x + 60;
        wy = db.y + 60;
        ww = 960;
        wh = 600;
    } else {
        win_flags |= SDL_WINDOW_FULLSCREEN_DESKTOP;
    }

    SDL_Window* win = SDL_CreateWindow("ANDA V0.3.3 AR", wx, wy, ww, wh, win_flags);
    if (!win) {
        fprintf(stderr, "ERROR: SDL_CreateWindow failed: %s\n", SDL_GetError());
        SDL_Quit();
        return 7;
    }
    SDL_GLContext gl_ctx = SDL_GL_CreateContext(win);
    if (!gl_ctx) {
        fprintf(stderr, "ERROR: SDL_GL_CreateContext (GLES 2.0) failed: %s\n", SDL_GetError());
        SDL_DestroyWindow(win);
        SDL_Quit();
        return 8;
    }
    if (SDL_GL_SetSwapInterval(1) != 0) {
        fprintf(stderr, "Note: SDL_GL_SetSwapInterval(1) unsupported (%s); using steady_clock pacing.\n", SDL_GetError());
    }
    if (!g_cfg.windowed) {
        SDL_ShowCursor(SDL_DISABLE);
    }

    GLint a_pos = -1, u_color = -1;
    GLuint prog = create_gles2_program(a_pos, u_color);
    if (!prog) {
        SDL_GL_DeleteContext(gl_ctx);
        SDL_DestroyWindow(win);
        SDL_Quit();
        return 9;
    }

    int draw_w = ww, draw_h = wh;
    SDL_GL_GetDrawableSize(win, &draw_w, &draw_h);
    const char* gl_vendor = reinterpret_cast<const char*>(glGetString(GL_VENDOR)) ?: "unknown";
    const char* gl_renderer = reinterpret_cast<const char*>(glGetString(GL_RENDERER)) ?: "unknown";
    const char* gl_version = reinterpret_cast<const char*>(glGetString(GL_VERSION)) ?: "unknown";
    const char* vid_drv = SDL_GetCurrentVideoDriver() ?: "unknown";
    {
        std::lock_guard<std::mutex> lk(g_state.mtx);
        g_state.gl_vendor = gl_vendor;
        g_state.gl_renderer = gl_renderer;
        g_state.gl_version = gl_version;
        g_state.video_driver = vid_drv;
        g_state.render_w = draw_w;
        g_state.render_h = draw_h;
    }
    printf("GLES2 active | driver=%s | %dx%d | vendor=\"%s\" | renderer=\"%s\" | version=\"%s\" | swap=%d\n",
           vid_drv, draw_w, draw_h, gl_vendor, gl_renderer, gl_version, SDL_GL_GetSwapInterval());

    const double target_period_ms = 1000.0 / (g_cfg.render_hz > 0 ? g_cfg.render_hz : 60);
    const auto target_period_ns = std::chrono::microseconds(1000000 / (g_cfg.render_hz > 0 ? g_cfg.render_hz : 60));
    std::deque<double> frame_ms_win;
    auto stats_tp = std::chrono::steady_clock::now();
    uint64_t prev_frames = 0, prev_pose = 0, prev_imu = 0, prev_rgb = 0, prev_tx = 0, prev_rx = 0;
    std::vector<float> vtx_buf;
    vtx_buf.reserve(32);

    glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glUseProgram(prog);
    glEnableVertexAttribArray(static_cast<GLuint>(a_pos));

    int cached_w = -1;
    int cached_h = -1;
    bool optics_cached = false;
    float cached_hfov = 0.0f;
    float cached_pitch = 0.0f;
    float cached_yaw = 0.0f;
    float cached_roll = 0.0f;
    float cached_cx = 0.0f;
    float cached_cy = 0.0f;
    Mat3 cached_r_disp{};
    float cached_fx = 1.0f, cached_fy = 1.0f, cached_cx_px = 0.0f, cached_cy_px = 0.0f;
    int blank_swaps = 0;

    while (g_running) {
        auto f_start = std::chrono::steady_clock::now();
        SDL_Event ev;
        while (SDL_PollEvent(&ev)) {
            if (ev.type == SDL_QUIT) {
                g_running = false;
            } else if (ev.type == SDL_KEYDOWN) {
                SDL_Keycode k = ev.key.keysym.sym;
                if (k == SDLK_ESCAPE || k == SDLK_q) {
                    g_running = false;
                } else if (k == SDLK_r) {
                    std::lock_guard<std::mutex> lk(g_state.mtx);
                    g_state.recenter_req = true;
                } else if (k == SDLK_a) {
                    g_cfg.diag_anchor = !g_cfg.diag_anchor;
                }
            }
        }
        if (!g_running) break;

        SDL_GL_GetDrawableSize(win, &draw_w, &draw_h);
        if (draw_w <= 0) draw_w = 1;
        if (draw_h <= 0) draw_h = 1;
        const bool size_changed = (draw_w != cached_w || draw_h != cached_h);
        if (size_changed) {
            cached_w = draw_w;
            cached_h = draw_h;
            glViewport(0, 0, draw_w, draw_h);
        }
        const float W = static_cast<float>(cached_w);
        const float H = static_cast<float>(cached_h);

        float rel_pose[7];
        int status = 1;
        uint64_t cur_gen = 1;
        uint64_t pose_ns = 0;
        double scene_age_ms = 0.0;
        std::vector<Quad3D> quads;
        std::vector<LineSeg3D> lines;
        {
            std::lock_guard<std::mutex> lk(g_state.mtx);
            std::memcpy(rel_pose, g_state.render_rel_pose, sizeof(rel_pose));
            status = g_state.pose_status;
            cur_gen = g_state.recenter_gen;
            pose_ns = g_state.latest_pose_ns;
            if (status == 0 && !carina::fresh(steady_now_ns(), pose_ns, carina::pose_max_age)) status = 1;
            if (status == 0) {
                if (g_cfg.diag_anchor) {
                    quads.push_back(diagnostic_anchor_quad(g_cfg.eye_height));
                    lines.push_back(diagnostic_anchor_tick(g_cfg.eye_height));
                } else if (g_state.has_ext_scene) {
                    double age = std::chrono::duration<double>(f_start - g_state.ext_tp).count();
                    scene_age_ms = age * 1000.0;
                    bool gen_ok = (g_state.ext_gen == cur_gen || (g_cfg.mock_mode && g_state.ext_gen == 0));
                    if (age <= 0.60 && gen_ok) {
                        quads = g_state.ext_quads;
                        lines = g_state.ext_lines;
                    }
                }
            }
        }

        const bool has_content = (status == 0) && (!quads.empty() || !lines.empty());
        bool swapped_this_frame = false;

        if (!has_content && !g_cfg.always_swap && blank_swaps >= 3 && !size_changed) {
            // Blank screen already flushed to OLED; sleep to save CPU/GPU work
            auto next_frame = f_start + target_period_ns;
            auto f_now = std::chrono::steady_clock::now();
            if (next_frame > f_now) {
                std::this_thread::sleep_until(next_frame);
            }
        } else {
            glClear(GL_COLOR_BUFFER_BIT);

            if (has_content) {
                blank_swaps = 0;
                if (!optics_cached || size_changed ||
                    cached_hfov != g_cfg.hfov_deg ||
                    cached_pitch != g_cfg.pitch_offset_deg ||
                    cached_yaw != g_cfg.yaw_offset_deg ||
                    cached_roll != g_cfg.roll_offset_deg ||
                    cached_cx != g_cfg.cx_offset_px ||
                    cached_cy != g_cfg.cy_offset_px) {
                    optics_cached = true;
                    cached_hfov = g_cfg.hfov_deg;
                    cached_pitch = g_cfg.pitch_offset_deg;
                    cached_yaw = g_cfg.yaw_offset_deg;
                    cached_roll = g_cfg.roll_offset_deg;
                    cached_cx = g_cfg.cx_offset_px;
                    cached_cy = g_cfg.cy_offset_px;
                    const float d2r = static_cast<float>(M_PI / 180.0);
                    cached_r_disp = mat3_mul(
                        rot_z(cached_roll * d2r),
                        mat3_mul(rot_x(cached_pitch * d2r), rot_y(cached_yaw * d2r)));
                    float hfov_rad = cached_hfov * d2r;
                    cached_fx = (W * 0.5f) / std::tan(hfov_rad * 0.5f);
                    cached_fy = cached_fx;
                    cached_cx_px = W * 0.5f + cached_cx;
                    cached_cy_px = H * 0.5f + cached_cy;
                }

                Vec3 t_wc = {rel_pose[0], rel_pose[1], rel_pose[2]};
                Mat3 r_wc = quat_to_mat3(rel_pose[3], rel_pose[4], rel_pose[5], rel_pose[6]);
                const float near_z = -0.15f;

                auto world_to_disp_cam = [&](Vec3 p_w) -> Vec3 {
                    Vec3 d = {p_w.x - t_wc.x, p_w.y - t_wc.y, p_w.z - t_wc.z};
                    Vec3 c = mat3_transpose_mul_vec(r_wc, d);
                    return mat3_mul_vec(cached_r_disp, c);
                };
                auto px_to_ndc_x = [&](float u) -> float { return (2.0f * u / W) - 1.0f; };
                auto px_to_ndc_y = [&](float v) -> float { return (2.0f * v / H) - 1.0f; };

                if (!lines.empty()) {
                    vtx_buf.clear();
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
                        float ua = cached_cx_px + cached_fx * (ca.x / (-ca.z));
                        float va = cached_cy_px + cached_fy * (ca.y / (-ca.z));
                        float ub = cached_cx_px + cached_fx * (cb.x / (-cb.z));
                        float vb = cached_cy_px + cached_fy * (cb.y / (-cb.z));
                        vtx_buf.push_back(px_to_ndc_x(ua));
                        vtx_buf.push_back(px_to_ndc_y(va));
                        vtx_buf.push_back(px_to_ndc_x(ub));
                        vtx_buf.push_back(px_to_ndc_y(vb));
                    }
                    if (!vtx_buf.empty()) {
                        glLineWidth(1.5f);
                        glUniform4f(u_color, 0.0f, 0.58f, 0.45f, 0.45f);
                        glVertexAttribPointer(static_cast<GLuint>(a_pos), 2, GL_FLOAT, GL_FALSE, 0, vtx_buf.data());
                        glDrawArrays(GL_LINES, 0, static_cast<GLsizei>(vtx_buf.size() / 2));
                    }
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
                    vtx_buf.clear();
                    for (const auto& pt : clipped) {
                        float u = cached_cx_px + cached_fx * (pt.x / (-pt.z));
                        float v = cached_cy_px + cached_fy * (pt.y / (-pt.z));
                        vtx_buf.push_back(px_to_ndc_x(u));
                        vtx_buf.push_back(px_to_ndc_y(v));
                    }
                    glUniform4f(u_color, 0.0f, 0.90f, 0.25f, q.opacity);
                    glVertexAttribPointer(static_cast<GLuint>(a_pos), 2, GL_FLOAT, GL_FALSE, 0, vtx_buf.data());
                    glDrawArrays(GL_TRIANGLE_FAN, 0, static_cast<GLsizei>(clipped.size()));
                }
            } else {
                blank_swaps++;
            }

            if (has_content) {
                std::lock_guard<std::mutex> lk(g_state.mtx);
                if (g_state.pose_status != 0 || g_state.recenter_gen != cur_gen ||
                    !carina::fresh(steady_now_ns(), pose_ns, carina::pose_max_age)) {
                    glClear(GL_COLOR_BUFFER_BIT);
                    quads.clear();
                    lines.clear();
                    ++blank_swaps;
                }
            }
            SDL_GL_SwapWindow(win);
            swapped_this_frame = true;
        }

        uint64_t f_end_ns = steady_now_ns();
        auto f_end = std::chrono::steady_clock::now();
        if (g_trace.enabled()) {
            lab::RenderRec tr{};
            tr.f_start_ns = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                f_start.time_since_epoch()).count());
            tr.swap_done_ns = f_end_ns;
            tr.pose_ns = pose_ns;
            tr.gen = cur_gen;
            std::memcpy(tr.pose, rel_pose, sizeof(tr.pose));
            tr.n_quads = static_cast<int32_t>(quads.size());
            tr.n_lines = static_cast<int32_t>(lines.size());
            tr.swapped = swapped_this_frame ? 1 : 0;
            tr.pose_source = g_cfg.render_pose == "poll" ? 0 : 1;
            g_trace.render.push(&tr);
        }
        double f_ms = std::chrono::duration<double, std::milli>(f_end - f_start).count();
        g_state.render_frames++;
        if (swapped_this_frame && f_ms > target_period_ms * 1.55) {
            g_state.dropped_frames++;
        }
        frame_ms_win.push_back(f_ms);
        if (frame_ms_win.size() > 120) frame_ms_win.pop_front();

        if (swapped_this_frame && SDL_GL_GetSwapInterval() == 0) {
            auto next_frame = f_start + target_period_ns;
            if (next_frame > f_end) std::this_thread::sleep_until(next_frame);
        }

        double dt_stats = std::chrono::duration<double>(f_end - stats_tp).count();
        if (dt_stats >= 1.0 && !g_cfg.stats_file.empty()) {
            uint64_t cf = g_state.render_frames.load();
            uint64_t cp = g_state.pose_poll_ok.load();
            uint64_t ci = g_state.imu_cb_count.load();
            uint64_t cr = g_state.rgb_cb_count.load();
            uint64_t ctx = g_state.udp_tx_count.load();
            uint64_t crx = g_state.udp_rx_count.load();

            std::vector<double> sorted_ms(frame_ms_win.begin(), frame_ms_win.end());
            double avg_ms = 0.0, p95_ms = 0.0;
            if (!sorted_ms.empty()) {
                for (double v : sorted_ms) avg_ms += v;
                avg_ms /= static_cast<double>(sorted_ms.size());
                std::sort(sorted_ms.begin(), sorted_ms.end());
                size_t idx95 = static_cast<size_t>(std::floor(0.95 * static_cast<double>(sorted_ms.size() - 1)));
                p95_ms = sorted_ms[idx95];
            }
            double p2r_ms = (pose_ns > 0 && f_end_ns > pose_ns)
                ? static_cast<double>(f_end_ns - pose_ns) * 1e-6
                : 0.0;
            write_stats_json_atomic(
                g_cfg.stats_file,
                static_cast<double>(cf - prev_frames) / dt_stats,
                avg_ms,
                p95_ms,
                static_cast<double>(cp - prev_pose) / dt_stats,
                static_cast<double>(ci - prev_imu) / dt_stats,
                static_cast<double>(cr - prev_rgb) / dt_stats,
                static_cast<double>(ctx - prev_tx) / dt_stats,
                static_cast<double>(crx - prev_rx) / dt_stats,
                scene_age_ms,
                p2r_ms
            );
            prev_frames = cf;
            prev_pose = cp;
            prev_imu = ci;
            prev_rgb = cr;
            prev_tx = ctx;
            prev_rx = crx;
            stats_tp = f_end;
        }
    }

    glDeleteProgram(prog);
    SDL_GL_DeleteContext(gl_ctx);
    SDL_DestroyWindow(win);
    SDL_Quit();
    return 0;
}
#endif

static int run_headless_loop() {
    auto stats_tp = std::chrono::steady_clock::now();
    uint64_t prev_pose = 0, prev_imu = 0, prev_rgb = 0, prev_tx = 0, prev_rx = 0;
    while (g_running) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        auto now = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(now - stats_tp).count();
        if (dt >= 1.0 && !g_cfg.stats_file.empty()) {
            uint64_t cp = g_state.pose_poll_ok.load();
            uint64_t ci = g_state.imu_cb_count.load();
            uint64_t cr = g_state.rgb_cb_count.load();
            uint64_t ctx = g_state.udp_tx_count.load();
            uint64_t crx = g_state.udp_rx_count.load();
            write_stats_json_atomic(
                g_cfg.stats_file,
                0.0, 0.0, 0.0,
                static_cast<double>(cp - prev_pose) / dt,
                static_cast<double>(ci - prev_imu) / dt,
                static_cast<double>(cr - prev_rgb) / dt,
                static_cast<double>(ctx - prev_tx) / dt,
                static_cast<double>(crx - prev_rx) / dt,
                0.0, 0.0
            );
            prev_pose = cp; prev_imu = ci; prev_rgb = cr; prev_tx = ctx; prev_rx = crx;
            stats_tp = now;
        }
    }
    return 0;
}

int main(int argc, const char* argv[]) {
    setvbuf(stdout, nullptr, _IOLBF, 0);
    setvbuf(stderr, nullptr, _IOLBF, 0);
    std::signal(SIGPIPE, SIG_IGN);
    std::signal(SIGINT, sig_handler);
    std::signal(SIGTERM, sig_handler);
    if (const char* env_cache = std::getenv("ANDA_VITURE_CACHE")) {
        g_cfg.cache_dir = env_cache;
    } else if (const char* home = std::getenv("HOME")) {
        g_cfg.cache_dir = std::string(home) + "/.cache/anda_viture";
    } else {
        g_cfg.cache_dir = "/tmp/anda_viture_cache";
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
        } else if (std::strcmp(argv[i], "--volume") == 0 && i + 1 < argc) {
            g_cfg.volume = std::atoi(argv[++i]);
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
        } else if (std::strcmp(argv[i], "--headless") == 0) {
            g_cfg.headless = true;
        } else if (std::strcmp(argv[i], "--mock") == 0) {
            g_cfg.mock_mode = true;
        } else if (std::strcmp(argv[i], "--rgb-cam") == 0) {
            g_cfg.use_rgb_cam = true;
        } else if (std::strcmp(argv[i], "--pid") == 0 && i + 1 < argc) {
            g_cfg.forced_pid = static_cast<int>(std::strtol(argv[++i], nullptr, 0));
        } else if (std::strcmp(argv[i], "--display-index") == 0 && i + 1 < argc) {
            g_cfg.display_index = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--display-mode") == 0 && i + 1 < argc) {
            g_cfg.display_mode = argv[++i];
        } else if (std::strcmp(argv[i], "--video-driver") == 0 && i + 1 < argc) {
            g_cfg.video_driver = argv[++i];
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
        } else if (std::strcmp(argv[i], "--udp-tx-hz") == 0 && i + 1 < argc) {
            g_cfg.udp_tx_hz = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--vio-diag") == 0) {
            g_cfg.vio_diag = true;
        } else if (std::strcmp(argv[i], "--always-swap") == 0) {
            g_cfg.always_swap = true;
        } else if (std::strcmp(argv[i], "--save-rgb") == 0 && i + 1 < argc) {
            g_cfg.save_rgb_path = argv[++i];
        } else if (std::strcmp(argv[i], "--stats-file") == 0 && i + 1 < argc) {
            g_cfg.stats_file = argv[++i];
        } else if (std::strcmp(argv[i], "--log-file") == 0 && i + 1 < argc) {
            g_cfg.log_file_path = argv[++i];
        } else if (std::strcmp(argv[i], "--trace") == 0 && i + 1 < argc) {
            g_cfg.trace_dir = argv[++i];
        } else if (std::strcmp(argv[i], "--sdk-pose-cb") == 0) {
            g_cfg.sdk_pose_cb = true;
        } else if (std::strcmp(argv[i], "--no-sdk-pose-cb") == 0) {
            g_cfg.sdk_pose_cb = false;
        } else if (std::strcmp(argv[i], "--no-sdk-vsync-cb") == 0) {
            g_cfg.sdk_vsync_cb = false;
        } else if (std::strcmp(argv[i], "--sdk-vsync-cb") == 0) {
            g_cfg.sdk_vsync_cb = true;
        } else if (std::strcmp(argv[i], "--recovery") == 0 && i + 1 < argc) {
            g_cfg.recovery = argv[++i];
        } else if (std::strcmp(argv[i], "--render-pose") == 0 && i + 1 < argc) {
            g_cfg.render_pose = argv[++i];
        }
    }

    if (g_cfg.render_pose != "pred" && g_cfg.render_pose != "poll") {
        fprintf(stderr, "Use --render-pose pred|poll. The VIO callback frame is available in traces.\n");
        return 2;
    }
    if (g_cfg.recovery != "on" && g_cfg.recovery != "observe") {
        fprintf(stderr, "Use --recovery on|observe.\n");
        return 2;
    }
    g_cfg.pose_hz = std::clamp(g_cfg.pose_hz > 0 ? g_cfg.pose_hz : 60, 10, 500);
    if (!std::isfinite(g_cfg.predict_ms)) g_cfg.predict_ms = 0;
    if (!g_cfg.mock_mode && access(carina::sibling_owner(argv[0]).c_str(), X_OK) != 0) {
        fprintf(stderr, "Carina owner executable missing. Build with the SDK or use --mock.\n");
        return 2;
    }

    std::error_code ec;
    std::filesystem::create_directories(g_cfg.cache_dir, ec);
    if (!g_cfg.trace_dir.empty()) {
        std::filesystem::create_directories(g_cfg.trace_dir, ec);
        if (!g_trace.start(g_cfg.trace_dir)) {
            fprintf(stderr, "ERROR: no se pudo abrir la traza en %s\n", g_cfg.trace_dir.c_str());
            return 1;
        }
        g_trace.event("NATIVE_START", "predict_ms=%.1f pose_hz=%d sdk_pose_cb=%d sdk_vsync_cb=%d recovery=%s render_pose=%s headless=%d diag_anchor=%d",
                      g_cfg.predict_ms, g_cfg.pose_hz, g_cfg.sdk_pose_cb, g_cfg.sdk_vsync_cb, g_cfg.recovery.c_str(),
                      g_cfg.render_pose.c_str(), g_cfg.headless, g_cfg.diag_anchor.load());
    }

    open_native_log(g_cfg.log_file_path);
    ar_log("AndaAR (UNO Q v0.3.6) starting (pose_hz=%d predict_ms=%.1f mock=%d)",
           g_cfg.pose_hz, g_cfg.predict_ms, g_cfg.mock_mode ? 1 : 0);

    if (!g_cfg.mock_mode) g_state.recenter_gen = steady_now_ns() / 1000;
    std::thread worker(sdk_and_udp_worker, argv[0]);

    int rc = 0;
#ifndef ANDA_NO_SDL
    if (g_cfg.headless) {
        rc = run_headless_loop();
    } else {
        rc = run_gles2_render_loop();
    }
#else
    rc = run_headless_loop();
#endif

    g_running = false;
    worker.join();

    ar_log("AR Session Summary: render_frames=%llu dropped=%llu pose_ok=%llu pose_stable=%llu pose_err=%llu imu_cb=%llu stereo_cb=%llu rgb_cb=%llu udp_tx=%llu udp_rx=%llu\n",
           static_cast<unsigned long long>(g_state.render_frames.load()),
           static_cast<unsigned long long>(g_state.dropped_frames.load()),
           static_cast<unsigned long long>(g_state.pose_poll_ok.load()),
           static_cast<unsigned long long>(g_state.pose_poll_stable.load()),
           static_cast<unsigned long long>(g_state.pose_poll_err.load()),
           static_cast<unsigned long long>(g_state.imu_cb_count.load()),
           static_cast<unsigned long long>(g_state.stereo_cb_count.load()),
           static_cast<unsigned long long>(g_state.rgb_cb_count.load()),
           static_cast<unsigned long long>(g_state.udp_tx_count.load()),
           static_cast<unsigned long long>(g_state.udp_rx_count.load()));
    g_trace.event("NATIVE_END");
    g_trace.stop();
    close_native_log();
    return rc;
}
