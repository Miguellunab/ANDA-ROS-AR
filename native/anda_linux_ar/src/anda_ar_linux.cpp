#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cerrno>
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
#include <functional>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#ifndef ANDA_NO_SDL
#include <SDL2/SDL.h>
#include <GLES2/gl2.h>
#endif

#ifndef ANDA_NO_VITURE_SDK
#include "viture_camera_provider.h"
#include "viture_device_carina.h"
#include "viture_glasses_provider.h"
#include "viture_protocol_public.h"
#include "viture_result.h"
#include "viture_version.h"
#else
using XRDeviceProviderHandle = void*;
using XRCameraProviderHandle = void*;
#ifndef VITURE_GLASSES_SUCCESS
#define VITURE_GLASSES_SUCCESS 0
#define VITURE_GLASSES_ERROR_INVALID_PARAM -1
#define VITURE_DISPLAY_MODE_1920_1080_60HZ 0x31
#define VITURE_DISPLAY_MODE_1920_1200_60HZ 0x41
#define VITURE_DUTY_CYCLE_L 30
#endif
#endif

#include "../../carina_lab/lab_trace.hpp"
#include "../../viture_bridge/include/anda_spatial_fusion.hpp"
#include "carina_tracking.hpp"
#include "lite_pose.hpp"
#include "vibration_filter.hpp"
#include "../../viture_bridge/include/anda_remote_diag.hpp"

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
    bool sdk_pose_cb = false;      // macOS registra pose_cb/vsync_cb; el port Linux pasaba nullptr
    bool sdk_vsync_cb = false;
    bool recovery_still = true;    // reinicios L1/L2 solo con la cabeza quieta (Carina no reinicializa caminando)
    std::string recovery = "on";   // on | observe (registra disparos sin reset/L2; las lineas se ocultan igual)
    std::string render_pose = "pred";  // pred (por defecto, predict_ms) | poll (sin prediccion) | cb (pose VIO 25 Hz)
    // Fuente de pose (lite_pose.hpp): carina (VIO del SDK) | lite (ANDA VIO Lite; Carina en 3DoF, solo datos RAW)
    std::string pose_source = "carina";
    bool lite_tuned = false;
    unsigned lite_batch = 1;
    Vec3 lite_eye_m = {};
    std::string lite_engine;                 // ruta del envoltorio anda_engine del paquete ARM64
    std::string lite_config;                 // estimator_config.yaml de la unidad
    std::string lite_log;                    // salida completa del motor (opcional)
    std::vector<std::string> lite_args;      // clave=valor extra para el motor (--lite-arg, repetible)
    // Fusion espacial IMU + Carina (anda_spatial_fusion.hpp, docs/ANDA_UNOQ_SPATIAL_FUSION.md)
    std::string spatial_fusion = "off";     // off | on (dibuja y envia la pose fusionada) | shadow (solo registra)
    std::string fusion_profile = "medio";   // conservador | medio | firme
    // Diagnostico remoto (anda_remote_diag.hpp, docs/ANDA_UNOQ_REMOTE_DIAG.md): el Mac recibe lo que se active
    int diag_port = 0;                       // 0 = desactivado; las imagenes usan diag_port + 1
    std::string diag_sources = "pose,imu,stereo,rgb,scene,perf,events";   // fuentes PERMITIDAS (rgb/estereo arrancan camaras)
    int diag_stereo_div = 3;
    int diag_rgb_div = 1;
    int diag_preroll_mb = 16;
    double diag_burst_s = 4.0;
    std::string diag_label;
};

struct ImuState {
    std::mutex mtx;
    float last_imu[6] = {0, 0, 0, 0, 0, 0};
    double last_imu_ts = 0.0;
    double imu_acc_sum[3] = {0.0, 0.0, 0.0};
    double imu_gyr_sq_sum = 0.0;
    double imu_jerk_max = 0.0;
    double imu_jerk_lp_max = 0.0;              // igual, sin la vibracion del altavoz (vibration_filter.hpp)
    anda_vibration::JerkLowpass jerk_lp;
    uint32_t imu_agg_count = 0;
    float imu_prev_acc[3] = {0.0f, 0.0f, 0.0f};
    uint64_t imu_prev_ns = 0;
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
    uint64_t latest_pose_ns = 0;
    int pose_status = 1;
    bool ref_init = false;
    bool ref_locked_stable = false;
    Vec3 pos_ref{0, 0, 0};
    float yaw_ref = 0.0f;
    long lite_epoch = -1;  // mundo de ANDA VIO Lite que vio el hilo de pose (para la pose tomada en el render)
    uint64_t recenter_gen = 1;
    bool recenter_req = false;
    std::string hud_banner = "ANDA UNO Q v0.3.6";
    std::atomic<uint64_t> pose_seq{0};
    std::atomic<bool> has_nonempty_scene{false};
    std::atomic<bool> reset_vio_req{false};
    std::atomic<bool> vio_drift_suspect{false};
    std::atomic<uint64_t> vio_drift_events{0};
    double pose_speed_mps = 0.0;

    int stereo_w = 0;
    int stereo_h = 0;
    std::atomic<uint32_t> stereo_low_tex_streak{0};
    std::atomic<uint64_t> stereo_low_tex_ns{0};
    double stereo_mean_l = 0.0;
    double stereo_mean_r = 0.0;

    std::atomic<uint64_t> pose_poll_ok{0};
    std::atomic<uint64_t> pose_poll_stable{0};
    std::atomic<uint64_t> pose_poll_err{0};
    std::atomic<uint64_t> imu_cb_count{0};
    std::atomic<uint64_t> stereo_cb_count{0};
    std::atomic<uint64_t> imu_arrival_ns{0};
    std::atomic<uint64_t> stereo_arrival_ns{0};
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
static std::mutex g_cbpose_mtx;
static float g_cbpose[7] = {0, 0, 0, 1, 0, 0, 0};
static uint64_t g_cbpose_ns = 0;
static std::atomic<uint64_t> g_posecb_count{0};
static std::atomic<uint64_t> g_vsync_count{0};
// Fusion espacial: el callback IMU encola, el bucle de pose corrige. g_fusion_live: la pose fusionada se usa
// (on) o solo se registra (shadow); se puede alternar en caliente (tecla f, comando UDP spatial_fusion).
static std::unique_ptr<anda_sf::Fusion> g_fusion;
static std::atomic<bool> g_fusion_live{false};
static std::atomic<uint64_t> g_fusion_ns_sum{0};
static std::atomic<uint64_t> g_fusion_n{0};
static std::atomic<uint64_t> g_fusion_rot_blend{0};
static std::atomic<uint64_t> g_fusion_trans_blend{0};
static SharedState g_state;
static anda_diag::Streamer g_diag;
static bool g_diag_on = false;   // se fija una vez en main, antes de crear hilos
static ImuState g_imu;
static RgbFrameBuffer g_rgb;
static std::atomic<bool> g_running{true};
static std::atomic<int> g_exit_code{0};

// ---------------------------------------------------------------- log nativo (portado de macOS v0.3.6)
static std::mutex g_log_mtx;
static FILE* g_log_fp = nullptr;
static std::chrono::steady_clock::time_point g_log_t0 = std::chrono::steady_clock::now();

// Escrituras a disco fuera de los hilos de pose, render y lectura del motor. El 14-dic la eMMC del UNO Q bloqueó
// escrituras 0,2-0,6 s (a la vez en la app y en el núcleo Python) y con ello la pose envejecía y las líneas se
// apagaban ~1,2 s sin pérdida real del motor. Un único hilo ejecuta las tareas en orden; si no está en marcha
// (antes de abrir el log o al cerrar) la tarea se ejecuta en el acto, como antes.
static std::mutex g_io_mtx;
static std::condition_variable g_io_cv;
static std::deque<std::function<void()>> g_io_q;
static std::thread g_io_thread;
static bool g_io_run = false;
static long g_io_dropped = 0;

static void io_post(std::function<void()> job) {
    {
        std::lock_guard<std::mutex> lk(g_io_mtx);
        if (g_io_run) {
            if (g_io_q.size() >= 4000) { ++g_io_dropped; return; }
            g_io_q.push_back(std::move(job));
            g_io_cv.notify_one();
            return;
        }
    }
    job();
}

static void io_loop() {
    std::deque<std::function<void()>> batch;
    for (;;) {
        {
            std::unique_lock<std::mutex> lk(g_io_mtx);
            g_io_cv.wait(lk, [] { return !g_io_run || !g_io_q.empty(); });
            if (g_io_q.empty() && !g_io_run) return;
            batch.swap(g_io_q);
        }
        for (auto& job : batch) job();
        batch.clear();
    }
}

static void open_native_log(const std::string& path) {
    {
        std::lock_guard<std::mutex> lk(g_log_mtx);
        g_log_t0 = std::chrono::steady_clock::now();
        if (!path.empty()) {
            std::error_code ec;
            auto parent = std::filesystem::path(path).parent_path();
            if (!parent.empty()) std::filesystem::create_directories(parent, ec);
            g_log_fp = std::fopen(path.c_str(), "w");
            if (g_log_fp) setvbuf(g_log_fp, nullptr, _IOLBF, 0);
        }
    }
    std::lock_guard<std::mutex> lk(g_io_mtx);
    if (!g_io_run) {
        g_io_run = true;
        g_io_thread = std::thread(io_loop);
    }
}

static void close_native_log() {
    {
        std::lock_guard<std::mutex> lk(g_io_mtx);
        if (g_io_run) {
            g_io_run = false;
            g_io_cv.notify_one();
        }
    }
    if (g_io_thread.joinable() && g_io_thread.get_id() != std::this_thread::get_id()) g_io_thread.join();
    std::lock_guard<std::mutex> lk(g_log_mtx);
    if (g_log_fp) {
        if (g_io_dropped) std::fprintf(g_log_fp, "[io] %ld escrituras descartadas (disco lento)\n", g_io_dropped);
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
    if (g_diag_on) g_diag.event("NATIVE_LOG", "%.400s", msg);
    double elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - g_log_t0).count();
    char line[2100];
    std::snprintf(line, sizeof(line), "[+%7.3fs] %s\n", elapsed_s, msg);
    io_post([text = std::string(line)]() {
        std::lock_guard<std::mutex> lk(g_log_mtx);
        std::fputs(text.c_str(), stdout);
        std::fflush(stdout);
        if (g_log_fp) {
            std::fputs(text.c_str(), g_log_fp);
            std::fflush(g_log_fp);
        }
    });
}

#ifndef ANDA_NO_VITURE_SDK
static void sdk_log_hook(int level, const char* tag, const char* message) {
    double elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - g_log_t0).count();
    const char* safe_tag = tag ? tag : "sdk";
    const char* safe_msg = message ? message : "";
    char line[1200];
    std::snprintf(line, sizeof(line), "[+%7.3fs] [SDK L%d %s] %.1100s\n", elapsed_s, level, safe_tag, safe_msg);
    io_post([text = std::string(line), level]() {
        std::lock_guard<std::mutex> lk(g_log_mtx);
        if (g_log_fp) {
            std::fputs(text.c_str(), g_log_fp);
            std::fflush(g_log_fp);
        }
        if (level <= 1) {
            std::fputs(text.c_str(), stderr);
            std::fflush(stderr);
        }
    });
}
#endif

static void sig_handler(int) {
    // Segunda senal con el cierre colgado (SDK bloqueado en USB): salir ya, sin esperar al SDK.
    if (!g_running.load()) _exit(130);
    g_running = false;
}

static anda_lite::PoseSource* g_lite = nullptr;
// Marco de prueba: {"cmd":"frame","on":true|false}. Lo escribe el hilo UDP y lo lee el de dibujo.
static std::atomic<bool> g_frame_on{false};
// Con Lite, el render toma la pose justo antes de dibujar y la predice este horizonte (ms) desde ese instante hasta
// que la luz sale de la pantalla. <0: desactivado (el render usa la pose del hilo de 60 Hz, como hasta el 14-dic).
// Ajustable en marcha con {"cmd":"predict","ms":X}.
static std::atomic<float> g_render_predict_ms{-1.0f};  // no nulo solo con --pose-source lite

#ifndef ANDA_NO_VITURE_SDK
static void state_cb(int state_id, int value) {
    ar_log("  [StateCB] id=%d val=%d", state_id, value);
}

static void imu_cb(float* imu, double ts) {
    g_state.imu_cb_count++;
    if (!imu) return;
    if (g_lite) g_lite->imu(imu, ts);
    const uint64_t now_ns = steady_now_ns();
    if (g_trace.enabled()) {
        lab::ImuRec tr{now_ns, ts, {imu[0], imu[1], imu[2], imu[3], imu[4], imu[5]}};
        g_trace.imu.push(&tr);
    }
    if (g_fusion) g_fusion->push_imu(ts, imu, imu + 3);
    if (g_diag_on) g_diag.push_imu(now_ns, ts, imu);
    std::lock_guard<std::mutex> lk(g_imu.mtx);
    std::memcpy(g_imu.last_imu, imu, sizeof(float) * 6);
    g_imu.last_imu_ts = ts;
    if (std::isfinite(imu[0]) && std::isfinite(imu[1]) && std::isfinite(imu[2]) &&
        std::isfinite(imu[3]) && std::isfinite(imu[4]) && std::isfinite(imu[5])) {
        if (std::isfinite(ts)) g_state.imu_arrival_ns.store(now_ns, std::memory_order_relaxed);
        g_imu.imu_acc_sum[0] += imu[0];
        g_imu.imu_acc_sum[1] += imu[1];
        g_imu.imu_acc_sum[2] += imu[2];
        double g2 = static_cast<double>(imu[3]) * imu[3]
                  + static_cast<double>(imu[4]) * imu[4]
                  + static_cast<double>(imu[5]) * imu[5];
        g_imu.imu_gyr_sq_sum += g2;
        if (std::isfinite(ts)) g_imu.imu_jerk_lp_max = std::max(g_imu.imu_jerk_lp_max, g_imu.jerk_lp.push(ts, imu));
        if (g_imu.imu_prev_ns != 0) {
            double dt = static_cast<double>(now_ns - g_imu.imu_prev_ns) * 1e-9;
            if (dt >= 0.0002 && dt <= 0.05) {
                double dx = static_cast<double>(imu[0]) - g_imu.imu_prev_acc[0];
                double dy = static_cast<double>(imu[1]) - g_imu.imu_prev_acc[1];
                double dz = static_cast<double>(imu[2]) - g_imu.imu_prev_acc[2];
                double j = std::sqrt(dx * dx + dy * dy + dz * dz) / dt;
                if (j > g_imu.imu_jerk_max) {
                    g_imu.imu_jerk_max = j;
                }
            }
        }
        g_imu.imu_prev_acc[0] = imu[0];
        g_imu.imu_prev_acc[1] = imu[1];
        g_imu.imu_prev_acc[2] = imu[2];
        g_imu.imu_prev_ns = now_ns;
        g_imu.imu_agg_count++;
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

static void pose_cb_lab(float* pose, double ts) {
    g_posecb_count++;
    if (!pose) return;
    const uint64_t now_ns = steady_now_ns();
    if (g_cfg.render_pose == "cb") {
        // Matriz 4x4 por columnas -> [px,py,pz,qw,qx,qy,qz]. La convencion de mundo/cuerpo del callback aun se
        // esta verificando (tools/carina_lab/lab_conventions.py); --render-pose cb es solo experimental.
        Mat3 r{};
        r.m[0] = pose[0]; r.m[3] = pose[1]; r.m[6] = pose[2];
        r.m[1] = pose[4]; r.m[4] = pose[5]; r.m[7] = pose[6];
        r.m[2] = pose[8]; r.m[5] = pose[9]; r.m[8] = pose[10];
        float q[4];
        mat3_to_quat(r, q);
        std::lock_guard<std::mutex> lk(g_cbpose_mtx);
        g_cbpose[0] = pose[12]; g_cbpose[1] = pose[13]; g_cbpose[2] = pose[14];
        g_cbpose[3] = q[0]; g_cbpose[4] = q[1]; g_cbpose[5] = q[2]; g_cbpose[6] = q[3];
        g_cbpose_ns = now_ns;
    }
    if (g_diag_on) g_diag.push_posecb(now_ns, ts, pose);
    if (g_trace.enabled()) {
        lab::PoseCbRec tr{};
        tr.mono_ns = now_ns;
        tr.sdk_ts = ts;
        std::memcpy(tr.m, pose, sizeof(tr.m));  // matriz 4x4 por columnas
        g_trace.posecb.push(&tr);
    }
}

static void vsync_cb_lab(double ts) {
    g_vsync_count++;
    if (g_trace.enabled()) {
        lab::VsyncRec tr{steady_now_ns(), ts};
        g_trace.vsync.push(&tr);
    }
}

static void stereo_cb(char* l0, char* r0, char* /*l1*/, char* /*r1*/,
                      double ts, int w, int h) {
    const uint64_t now_ns = steady_now_ns();
    if (g_lite) g_lite->stereo(l0, r0, ts, w, h);
    if (l0 && r0 && w > 0 && h > 0) {
        g_state.stereo_arrival_ns.store(now_ns, std::memory_order_relaxed);
    }
    // Textura por ojo (muestreo 1/8, ~µs): una camara tapada o cegada baja el gradiente medio
    // de ~10 a 2-3 antes de que Carina declare la perdida (S4 2026-12-11).
    float mean_l = 0.0f, grad_l = 0.0f, mean_r = 0.0f, grad_r = 0.0f;
    lab::image_stats(reinterpret_cast<const uint8_t*>(l0), w, h, mean_l, grad_l);
    lab::image_stats(reinterpret_cast<const uint8_t*>(r0), w, h, mean_r, grad_r);
    if (l0 && r0 && w > 0 && h > 0) {
        if (std::min(grad_l, grad_r) < carina_tracking::low_texture_grad) {
            if (g_state.stereo_low_tex_streak.fetch_add(1, std::memory_order_relaxed) + 1 >= 2) {
                g_state.stereo_low_tex_ns.store(now_ns, std::memory_order_relaxed);
            }
        } else {
            g_state.stereo_low_tex_streak.store(0, std::memory_order_relaxed);
        }
    }
    if (g_trace.enabled()) {
        lab::StereoRec tr{};
        tr.mono_ns = now_ns;
        tr.sdk_ts = ts;
        tr.w = w;
        tr.h = h;
        tr.mean_l = mean_l; tr.grad_l = grad_l; tr.mean_r = mean_r; tr.grad_r = grad_r;
        g_trace.stereo.push(&tr);
    }
    if (g_diag_on) g_diag.push_stereo(steady_now_ns(), ts, w, h, l0, r0);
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
    if (g_diag_on) g_diag.push_rgb(cap_ns, frame->width, frame->height, frame->sequence, frame->timestamp, frame->data, frame->size);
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
#endif

static bool read_hex_sysfs(const std::filesystem::path& p, int& out_val) {
    std::ifstream ifs(p);
    if (!ifs.is_open()) return false;
    std::string s;
    ifs >> s;
    if (s.empty()) return false;
    char* end = nullptr;
    long v = std::strtol(s.c_str(), &end, 16);
    if (end == s.c_str()) return false;
    out_val = static_cast<int>(v);
    return true;
}

static std::vector<int> find_carina_pids_linux() {
    std::vector<int> pids;
    if (g_cfg.forced_pid > 0) {
        pids.push_back(g_cfg.forced_pid);
        return pids;
    }
    std::error_code ec;
    const std::filesystem::path usb_root("/sys/bus/usb/devices");
    if (!std::filesystem::exists(usb_root, ec)) {
        return pids;
    }
    for (const auto& entry : std::filesystem::directory_iterator(usb_root, ec)) {
        int vid = 0, pid = 0;
        if (!read_hex_sysfs(entry.path() / "idVendor", vid)) continue;
        if (vid != 0x35CA) continue;
        if (!read_hex_sysfs(entry.path() / "idProduct", pid)) continue;
#ifndef ANDA_NO_VITURE_SDK
        if (xr_device_provider_is_product_id_valid(pid) == 1) {
            if (std::find(pids.begin(), pids.end(), pid) == pids.end()) {
                pids.push_back(pid);
            }
        }
#else
        if (std::find(pids.begin(), pids.end(), pid) == pids.end()) {
            pids.push_back(pid);
        }
#endif
    }
    return pids;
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

// Diagnostico remoto: referencias visuales (marco relativo, el mismo que recibe el render) + parametros de render.
static void diag_push_scene(const std::vector<Quad3D>& quads, const std::vector<LineSeg3D>& lines, uint64_t gen) {
    std::string j;
    j.reserve(256 + quads.size() * 120 + lines.size() * 80);
    char b[160];
    std::snprintf(b, sizeof(b), "{\"gen\":%llu,\"hfov\":%.2f,\"eye_height\":%.3f,\"cx\":%.1f,\"cy\":%.1f,\"pitch\":%.2f,\"yaw\":%.2f,\"roll\":%.2f,\"predict_ms\":%.1f,\"quads\":[",
                  static_cast<unsigned long long>(gen), g_cfg.hfov_deg, g_cfg.eye_height, g_cfg.cx_offset_px, g_cfg.cy_offset_px,
                  g_cfg.pitch_offset_deg, g_cfg.yaw_offset_deg, g_cfg.roll_offset_deg, g_cfg.predict_ms);
    j += b;
    for (size_t i = 0; i < quads.size(); ++i) {
        const Quad3D& q = quads[i];
        std::snprintf(b, sizeof(b), "%s[[%.3f,%.3f,%.3f],[%.3f,%.3f,%.3f],[%.3f,%.3f,%.3f],[%.3f,%.3f,%.3f],%.2f]", i ? "," : "",
                      q.v[0].x, q.v[0].y, q.v[0].z, q.v[1].x, q.v[1].y, q.v[1].z, q.v[2].x, q.v[2].y, q.v[2].z,
                      q.v[3].x, q.v[3].y, q.v[3].z, q.opacity);
        j += b;
    }
    j += "],\"lines\":[";
    for (size_t i = 0; i < lines.size(); ++i) {
        const LineSeg3D& l = lines[i];
        std::snprintf(b, sizeof(b), "%s[[%.3f,%.3f,%.3f],[%.3f,%.3f,%.3f]]", i ? "," : "", l.a.x, l.a.y, l.a.z, l.b.x, l.b.y, l.b.z);
        j += b;
    }
    j += "]}";
    g_diag.push_scene(steady_now_ns(), j);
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
        if (std::strstr(buf, "\"frame\"")) {
            out_is_cmd = true;
            out_cmd = "frame";
            out_flag_val = (std::strstr(buf, "true") != nullptr);
            return true;
        }
        if (std::strstr(buf, "\"hud\"")) {
            out_is_cmd = true;
            out_cmd = "hud";
            out_flag_val = (std::strstr(buf, "true") != nullptr);
            return true;
        }
        if (std::strstr(buf, "\"spatial_fusion\"")) {
            out_is_cmd = true;
            out_cmd = "spatial_fusion";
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
        if (std::strstr(buf, "\"predict\"")) {
            out_is_cmd = true;
            out_cmd = "predict";
            float ms = 0.0f;
            if (extract_float_for_key(buf, len, "\"ms\"", ms)) out_text_val = std::to_string(ms);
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

static bool send_all(int fd, const uint8_t* data, size_t len) {
    size_t sent = 0;
    while (sent < len && g_running) {
        ssize_t n = send(fd, data + sent, len - sent, MSG_NOSIGNAL);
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
    uint32_t magic;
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
            hdr.magic = 0x41524732u;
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

#ifndef ANDA_NO_VITURE_SDK
// Crea, inicia y configura un proveedor Carina. configure_display=false en reinicios Nivel 2 para no
// tocar la pantalla (evita renegociar DP). Equivale a create_and_start_carina() de macOS v0.3.6.
static XRDeviceProviderHandle create_and_start_carina_linux(int pid, bool configure_display) {
    XRDeviceProviderHandle h = xr_device_provider_create(pid);
    if (!h) {
        ar_log("ERROR: xr_device_provider_create(pid=0x%04X) failed", pid);
        return nullptr;
    }
    // 6DoF; con ANDA VIO Lite 3DoF: el VIO interno no corre y siguen llegando IMU y estéreo RAW.
    const int rc_dof = xr_device_provider_set_dof_type_carina(h, g_lite ? 0 : 1);
    if (rc_dof != VITURE_GLASSES_SUCCESS) {
        ar_log("ERROR: xr_device_provider_set_dof_type_carina failed rc=%d", rc_dof);
        xr_device_provider_destroy(h);
        return nullptr;
    }
    int rc_init = xr_device_provider_initialize(h, nullptr, g_cfg.cache_dir.c_str());
    if (rc_init != VITURE_GLASSES_SUCCESS) {
        ar_log("ERROR: xr_device_provider_initialize failed rc=%d (revisa udev y libcarina_vio.so)", rc_init);
        xr_device_provider_destroy(h);
        return nullptr;
    }
    xr_device_provider_register_state_callback(h, state_cb);
    const int rc_callbacks = xr_device_provider_register_callbacks_carina(
        h, g_cfg.sdk_pose_cb ? pose_cb_lab : nullptr, g_cfg.sdk_vsync_cb ? vsync_cb_lab : nullptr,
        imu_cb, stereo_cb);
    if (rc_callbacks != VITURE_GLASSES_SUCCESS) {
        ar_log("ERROR: xr_device_provider_register_callbacks_carina failed rc=%d", rc_callbacks);
        xr_device_provider_shutdown(h);
        xr_device_provider_destroy(h);
        return nullptr;
    }
    g_state.imu_arrival_ns = 0;
    g_state.stereo_arrival_ns = 0;
    int rc_start = xr_device_provider_start(h);
    if (rc_start != VITURE_GLASSES_SUCCESS) {
        ar_log("ERROR: xr_device_provider_start failed rc=%d", rc_start);
        xr_device_provider_shutdown(h);
        xr_device_provider_destroy(h);
        return nullptr;
    }
    xr_device_provider_set_brightness_level(h, g_cfg.brightness);
    xr_device_provider_set_duty_cycle(h, VITURE_DUTY_CYCLE_L);
    if (configure_display && g_cfg.volume >= 0) {
        xr_device_provider_set_volume_level(h, g_cfg.volume);
    }
    xr_device_provider_set_film_mode(h, 0.0f);
    const int rc_exposure = xr_device_provider_set_auto_exposure_carina(h);
    if (rc_exposure != VITURE_GLASSES_SUCCESS) {
        ar_log("Warning: xr_device_provider_set_auto_exposure_carina failed rc=%d", rc_exposure);
    }
    if (configure_display) {
        int cur_mode = xr_device_provider_get_display_mode(h);
        ar_log("Current VITURE display mode: 0x%02X (requested=%s)", cur_mode, g_cfg.display_mode.c_str());
        int target_mode = -1;
        if (g_cfg.display_mode == "1200p") target_mode = VITURE_DISPLAY_MODE_1920_1200_60HZ;
        else if (g_cfg.display_mode == "1080p") target_mode = VITURE_DISPLAY_MODE_1920_1080_60HZ;
        if (target_mode >= 0 && cur_mode != target_mode) {
            ar_log("Switching VITURE display mode 0x%02X -> 0x%02X...", cur_mode, target_mode);
            if (xr_device_provider_set_display_mode(h, target_mode) == VITURE_GLASSES_SUCCESS) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1800));
            } else {
                ar_log("Warning: failed to switch display mode to 0x%02X", target_mode);
            }
        }
    }
    {
        int tids[8] = {-1, -1, -1, -1, -1, -1, -1, -1};  // 2.4.3 escribe hasta 4 (VITURE_THREAD_ID_COUNT)
        int trc = xr_device_provider_get_thread_id(h, tids);
        ar_log("Carina provider started (pid=0x%04X configure_display=%d sdk=%s tids=%d,%d,%d,%d rc=%d)", pid,
               configure_display ? 1 : 0, GetVersionString(), tids[0], tids[1], tids[2], tids[3], trc);
        g_trace.event("SDK_IDENTITY", "version=%s header=%d.%d.%d libs=%s", GetVersionString(), VITURE_VERSION_MAJOR,
                      VITURE_VERSION_MINOR, VITURE_VERSION_PATCH, lab::loaded_sdk_libs().c_str());
    }
    return h;
}
#endif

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
    const auto tx_period = std::chrono::microseconds(1000000 / (g_cfg.udp_tx_hz > 0 ? g_cfg.udp_tx_hz : 30));
    // Tolerancia de medio tick: con el bucle a 60 Hz y UDP a 30 Hz, el jitter del reloj hacia que 2 ticks
    // midieran 33.2 ms < 33.3 ms y el envio esperaba un tercer tick (~21 Hz reales en vez de 30 Hz).
    const auto tx_gate = tx_period - period / 2;
    auto last_udp_tx_tp = t0 - tx_period;
    int prev_tx_status = -1;
    uint64_t prev_tx_gen = 0;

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
    bool lost_timer_active = false;
    auto lost_since = t0;
    auto last_usb_check = t0;
    char rx_buf[65536];
    std::vector<Quad3D> parsed_quads;
    std::vector<LineSeg3D> parsed_lines;

    // ---- Recuperacion Carina, guardia de divergencia y salud (portado de macOS v0.3.6)
    carina_tracking::DivergenceGuard divergence_guard;
    carina_tracking::DivergenceHold divergence_hold;
    auto provider_started = t0;
    bool acquired = false;
    bool err_timer_active = false;
    auto err_since = t0;
    auto last_err_log_tp = t0 - std::chrono::seconds(10);
    auto last_vio_reset_tp = t0 - std::chrono::seconds(10);
    long lite_epoch = -1;                                        // mundo actual de ANDA VIO Lite
    int lite_prev_status = 1;
    auto lite_status_log = t0;
    auto last_level2_tp = t0 - std::chrono::seconds(10);
    auto reset_grace_until = t0;
    bool stable_timer_active = false;
    auto stable_since = t0;
    bool level1_pending = false;
    auto level1_tp = t0;
    uint64_t level1_imu_cnt = 0;
    uint64_t level1_stereo_cnt = 0;
    int level1_attempts_since_stable = 0;
    carina_tracking::Stillness stillness;
    auto last_wait_still_log = t0;
    uint64_t vio_reset_count = 0;
    uint64_t vio_level2_count = 0;
    // Acumulador IMU entre envios UDP (el agregado se drena en cada vuelta de 60 Hz; el UDP sale a udp_tx_hz).
    double tx_acc_sum[3] = {0.0, 0.0, 0.0};
    double tx_gyr_sq = 0.0;
    double tx_jerk_max = 0.0;
    double tx_jerk_lp = 0.0;
    uint32_t tx_agg_n = 0;

    auto hide_lines_now = [&]() {
        std::lock_guard<std::mutex> lk(g_state.mtx);
        g_state.pose_status = 1;
        g_state.ref_locked_stable = false;
        g_state.has_ext_scene = false;
        g_state.ext_quads.clear();
        g_state.ext_lines.clear();
        g_state.has_nonempty_scene = false;
    };

    auto trigger_level1_reset = [&](const char* reason_tag, std::chrono::steady_clock::time_point now_tp) {
        (void)now_tp;
        if (handle == nullptr || g_cfg.mock_mode) return;
        if (g_cfg.recovery == "observe") {
            static auto last_obs = now_tp - std::chrono::seconds(10);
            if ((now_tp - last_obs) >= std::chrono::seconds(1)) {
                last_obs = now_tp;
                ar_log("LAB observe: Level1 reset (%s) omitido", reason_tag);
            }
            last_vio_reset_tp = now_tp;
            hide_lines_now();
            return;
        }
        divergence_guard.clear();
        divergence_hold.clear();
        hide_lines_now();
        uint64_t imu0 = g_state.imu_cb_count.load();
        uint64_t stereo0 = g_state.stereo_cb_count.load();
        auto c0 = std::chrono::steady_clock::now();
        int rrc = -1;
#ifndef ANDA_NO_VITURE_SDK
        rrc = xr_device_provider_reset_pose_carina(handle);
#endif
        auto c1 = std::chrono::steady_clock::now();
        double elapsed_ms = std::chrono::duration<double, std::milli>(c1 - c0).count();
        uint64_t imu1 = g_state.imu_cb_count.load();
        uint64_t stereo1 = g_state.stereo_cb_count.load();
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
        ar_log("VIO Level1 Reset #%llu (%s): rc=%d took=%.1fms imu=%llu->%llu stereo=%llu->%llu",
               static_cast<unsigned long long>(vio_reset_count), reason_tag, rrc, elapsed_ms,
               static_cast<unsigned long long>(imu0), static_cast<unsigned long long>(imu1),
               static_cast<unsigned long long>(stereo0), static_cast<unsigned long long>(stereo1));
    };

    auto trigger_level2_restart = [&](const char* reason_tag, std::chrono::steady_clock::time_point now_tp) -> bool {
        if (g_cfg.mock_mode) return false;
        if (handle != nullptr && std::chrono::duration<double>(now_tp - last_level2_tp).count() < 8.0) {
            return false;
        }
        if (g_cfg.recovery == "observe") {
            ar_log("LAB observe: Level2 restart (%s) omitido", reason_tag);
            last_level2_tp = now_tp;
            return false;
        }
        divergence_guard.clear();
        divergence_hold.clear();
        hide_lines_now();
        ++vio_level2_count;
        ar_log("VIO Level2 Restart #%llu (%s): stopping/recreating Carina provider...",
               static_cast<unsigned long long>(vio_level2_count), reason_tag);
        auto c0 = std::chrono::steady_clock::now();
#ifndef ANDA_NO_VITURE_SDK
        if (handle != nullptr) {
            auto s0 = std::chrono::steady_clock::now();
            ar_log("VIO Level2 teardown: stop... (imu=%llu stereo=%llu)",
                   static_cast<unsigned long long>(g_state.imu_cb_count.load()),
                   static_cast<unsigned long long>(g_state.stereo_cb_count.load()));
            xr_device_provider_stop(handle);
            auto s1 = std::chrono::steady_clock::now();
            ar_log("VIO Level2 teardown: stop %.1f ms; shutdown...", std::chrono::duration<double, std::milli>(s1 - s0).count());
            xr_device_provider_shutdown(handle);
            auto s2 = std::chrono::steady_clock::now();
            ar_log("VIO Level2 teardown: shutdown %.1f ms; destroy...", std::chrono::duration<double, std::milli>(s2 - s1).count());
            xr_device_provider_destroy(handle);
            ar_log("VIO Level2 teardown: destroy %.1f ms",
                   std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - s2).count());
            handle = nullptr;
        }
        auto cur_pids = find_carina_pids_linux();
        if (cur_pids.empty()) {
            ar_log("VITURE glasses disconnected over USB during Level2 restart. Exiting cleanly.");
            g_running = false;
            return false;
        }
        handle = create_and_start_carina_linux(cur_pids[0], false);
#endif
        auto c1 = std::chrono::steady_clock::now();
        double elapsed_ms = std::chrono::duration<double, std::milli>(c1 - c0).count();
        provider_started = c1;
        acquired = false;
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
                            if (g_state.pose_status != 0) manual_recenter_vio = true;
                        } else if (cmd == "reset_vio") {
                            g_state.reset_vio_req = true;
                        } else if (cmd == "hud") {
                            g_cfg.show_hud = flag_val;
                        } else if (cmd == "frame") {
                            g_frame_on = flag_val;
                            ar_log("Marco del area proyectable: %s", flag_val ? "ON" : "OFF");
                        } else if (cmd == "diag_anchor") {
                            g_cfg.diag_anchor = flag_val;
                        } else if (cmd == "spatial_fusion") {
                            if (g_fusion) {
                                g_fusion_live = flag_val;
                                ar_log("Spatial fusion %s (UDP)", flag_val ? "ON" : "SHADOW");
                                if (g_trace.enabled()) g_trace.event("FUSION_MODE", "%s via udp", flag_val ? "on" : "shadow");
                            }
                        } else if (cmd == "banner") {
                            if (!text_val.empty()) {
                                std::lock_guard<std::mutex> lk(g_state.mtx);
                                g_state.hud_banner = text_val;
                            }
                        } else if (cmd == "quit") {
                            g_running = false;
                        } else if (cmd == "predict") {
                            if (!text_val.empty()) {
                                const float ms = std::max(-1.0f, std::min(80.0f, static_cast<float>(std::atof(text_val.c_str()))));
                                g_render_predict_ms = ms;
                                ar_log("Prediccion del render: %.1f ms%s", ms, ms < 0 ? " (desactivada)" : "");
                            }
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
                        bool nonempty = !parsed_quads.empty() || !parsed_lines.empty();
                        {
                            std::lock_guard<std::mutex> lk(g_state.mtx);
                            g_state.ext_quads = parsed_quads;
                            g_state.ext_lines = parsed_lines;
                            g_state.ext_gen = pkt_gen;
                            g_state.ext_tp = now;
                            g_state.has_ext_scene = true;
                            g_state.udp_rx_count++;
                        }
                        g_state.has_nonempty_scene = nonempty;
                        if (g_diag_on && g_diag.want(anda_diag::S_SCENE)) diag_push_scene(parsed_quads, parsed_lines, pkt_gen);
                    }
                }
            }
        }

        if (manual_recenter_vio && !g_cfg.mock_mode) {
            bool cb_frozen = (g_state.imu_cb_count.load() == level1_imu_cnt ||
                              g_state.stereo_cb_count.load() == level1_stereo_cnt);
            if (level1_pending && cb_frozen &&
                std::chrono::duration<double>(now - level1_tp).count() >= 1.0) {
                if (!trigger_level2_restart("manual_recenter_frozen", now) && !g_running) break;
            } else if (std::chrono::duration<double>(now - last_vio_reset_tp).count() >= 1.0) {
                trigger_level1_reset("manual_recenter_while_lost", now);
            }
            now = std::chrono::steady_clock::now();
            t_sec = std::chrono::duration<double>(now - t0).count();
        }

        if (g_state.reset_vio_req.exchange(false)) {
            trigger_level1_reset("manual_reset_vio", now);
            now = std::chrono::steady_clock::now();
            t_sec = std::chrono::duration<double>(now - t0).count();
            {
                std::lock_guard<std::mutex> lk(g_state.mtx);
                g_state.recenter_req = true;
                g_state.ref_locked_stable = false;
                g_state.has_ext_scene = false;
                g_state.ext_quads.clear();
                g_state.ext_lines.clear();
                g_state.pose_speed_mps = 0.0;
            }
            g_state.has_nonempty_scene = false;
            g_state.vio_drift_suspect = false;
            has_prev_pose = false;
            pose_speed_ema = 0.0;
            drift_hold_s = 0.0;
        }

        float pose[7] = {0, 0, 0, 1, 0, 0, 0};
        float pred_pose[7] = {0, 0, 0, 1, 0, 0, 0};
        int status = 1;
        int pred_status = 1;
        int rc = VITURE_GLASSES_ERROR_INVALID_PARAM;
        int pred_rc = VITURE_GLASSES_ERROR_INVALID_PARAM;
        uint64_t sample_mono_ns = steady_now_ns();
        const uint64_t poll_req_ns = sample_mono_ns;
        const bool fusion_live = g_fusion && g_fusion_live.load();
        // Instante de la pose para la fusion: get_gl_pose propaga hasta la ultima IMU recibida (reloj del SDK)
        double fusion_pose_t = 0.0;
        if (g_fusion) {
            std::lock_guard<std::mutex> lk(g_imu.mtx);
            fusion_pose_t = g_imu.last_imu_ts;
        }

        if (g_cfg.mock_mode) {
            float mock_imu[6] = {};
            generate_mock_pose_and_imu(t_sec, pose, mock_imu, status);
            std::memcpy(pred_pose, pose, sizeof(pose));
            rc = VITURE_GLASSES_SUCCESS;
            pred_rc = VITURE_GLASSES_SUCCESS;
            pred_status = 0;
            g_state.imu_cb_count++;
            std::lock_guard<std::mutex> lk(g_imu.mtx);
            std::memcpy(g_imu.last_imu, mock_imu, sizeof(mock_imu));
            g_imu.last_imu_ts = t_sec;
            g_imu.imu_acc_sum[0] += mock_imu[0];
            g_imu.imu_acc_sum[1] += mock_imu[1];
            g_imu.imu_acc_sum[2] += mock_imu[2];
            g_imu.imu_agg_count++;
            if (g_fusion) {
                g_fusion->push_imu(t_sec, mock_imu, mock_imu + 3);
                fusion_pose_t = t_sec;
            }
        } else if (g_lite) {
            const double horizon = g_cfg.render_pose == "poll" ? 0 : g_cfg.predict_ms * 1e-3;
            const long epoch = g_lite->sample(pose, status, pred_pose, horizon);
            if (epoch != lite_epoch) {
                if (lite_epoch >= 0) {  // mundo nuevo: volver a anclar antes de dibujar
                    std::lock_guard<std::mutex> lk(g_state.mtx);
                    g_state.recenter_req = true;
                    g_state.has_ext_scene = false;
                    g_state.ext_quads.clear();
                    g_state.ext_lines.clear();
                    ar_log("ANDA VIO Lite: mundo nuevo (%ld), se vuelve a anclar", epoch);
                }
                lite_epoch = epoch;
                std::lock_guard<std::mutex> lk(g_state.mtx);
                g_state.lite_epoch = epoch;
            }
            // Sin seguimiento se descarta la escena: al volver no se pinta una escena anterior a la perdida
            // mientras el nucleo aun no ha respondido (lineas saltando a otro sitio).
            if (status != lite_prev_status) {
                if (status != 0) {
                    std::lock_guard<std::mutex> lk(g_state.mtx);
                    g_state.has_ext_scene = false;
                    g_state.ext_quads.clear();
                    g_state.ext_lines.clear();
                    g_state.has_nonempty_scene = false;
                }
                ar_log("ANDA VIO Lite: seguimiento %s", status == 0 ? "recuperado" : "perdido");
                lite_prev_status = status;
            }
            rc = VITURE_GLASSES_SUCCESS;
            // Del origen IMU al centro binocular, expresado en ejes de cabeza GL.
            auto eye_pose = [](float v[7]) {
                const Vec3 d = mat3_mul_vec(quat_to_mat3(v[3], v[4], v[5], v[6]), g_cfg.lite_eye_m);
                v[0] += d.x; v[1] += d.y; v[2] += d.z;
            };
            if (status == 0) eye_pose(pose);
            sample_mono_ns = steady_now_ns();
            if (status == 0 && g_cfg.render_pose != "poll" && g_cfg.predict_ms > 0.0) {
                pred_rc = VITURE_GLASSES_SUCCESS;
                pred_status = status;
                eye_pose(pred_pose);
            }
            if (std::chrono::duration<double>(now - lite_status_log).count() >= 5.0) {
                lite_status_log = now;
                ar_log("ANDA VIO Lite status=%d p=(%.3f,%.3f,%.3f) motor=%s", status, pose[0], pose[1], pose[2],
                       g_lite->status_line().c_str());
            }
        } else if (handle != nullptr) {
#ifndef ANDA_NO_VITURE_SDK
            rc = xr_device_provider_get_gl_pose_carina(handle, pose, 0.0, &status);
            sample_mono_ns = steady_now_ns();
            if (rc == VITURE_GLASSES_SUCCESS && status == 0 && !fusion_live &&
                g_cfg.render_pose != "poll" && g_cfg.predict_ms > 0.0 &&
                (g_cfg.diag_anchor || g_state.has_nonempty_scene.load())) {
                double predict_s = g_cfg.predict_ms * 1e-3;
                pred_rc = xr_device_provider_get_gl_pose_carina(handle, pred_pose, predict_s, &pred_status);
            }
#endif
        }
        if (g_trace.enabled()) {
            lab::PollRec tr{};
            tr.t_req_ns = poll_req_ns;
            tr.t_done_ns = steady_now_ns();
            tr.rc = rc;
            tr.status = status;
            std::memcpy(tr.pose, pose, sizeof(tr.pose));
            tr.predict_s = static_cast<float>(g_cfg.predict_ms * 1e-3);
            tr.pred_rc = pred_rc;
            tr.pred_status = pred_status;
            std::memcpy(tr.pred, pred_pose, sizeof(tr.pred));
            {
                std::lock_guard<std::mutex> lk(g_state.mtx);
                tr.gen = g_state.recenter_gen;
            }
            g_trace.poll.push(&tr);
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

        // Agregado IMU antes de la guardia de divergencia: la cinematica usa estadisticas frescas.
        float imu_copy[6] = {};
        double imu_ts_copy = 0.0;
        double agg_ax = 0.0, agg_ay = 0.0, agg_az = 0.0;
        double agg_gyr_rms = 0.0, agg_jerk_max = 0.0, agg_jerk_lp = 0.0;
        uint32_t agg_n = 0;
        {
            std::lock_guard<std::mutex> lk(g_imu.mtx);
            std::memcpy(imu_copy, g_imu.last_imu, sizeof(imu_copy));
            imu_ts_copy = g_imu.last_imu_ts;
            agg_n = g_imu.imu_agg_count;
            if (agg_n > 0) {
                double inv_n = 1.0 / static_cast<double>(agg_n);
                agg_ax = g_imu.imu_acc_sum[0] * inv_n;
                agg_ay = g_imu.imu_acc_sum[1] * inv_n;
                agg_az = g_imu.imu_acc_sum[2] * inv_n;
                agg_gyr_rms = std::sqrt(g_imu.imu_gyr_sq_sum * inv_n);
                agg_jerk_max = g_imu.imu_jerk_max;
                agg_jerk_lp = g_imu.imu_jerk_lp_max;
                g_imu.imu_acc_sum[0] = 0.0;
                g_imu.imu_acc_sum[1] = 0.0;
                g_imu.imu_acc_sum[2] = 0.0;
                g_imu.imu_gyr_sq_sum = 0.0;
                g_imu.imu_jerk_max = 0.0;
                g_imu.imu_jerk_lp_max = 0.0;
                g_imu.imu_agg_count = 0;
            }
        }
        if (agg_n > 0) {
            tx_acc_sum[0] += agg_ax * agg_n;
            tx_acc_sum[1] += agg_ay * agg_n;
            tx_acc_sum[2] += agg_az * agg_n;
            tx_gyr_sq += agg_gyr_rms * agg_gyr_rms * agg_n;
            tx_jerk_max = std::max(tx_jerk_max, agg_jerk_max);
            tx_jerk_lp = std::max(tx_jerk_lp, agg_jerk_lp);
            tx_agg_n += agg_n;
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

        const double still_s = stillness.update(t_sec, acc_mag_cur, gyr_cur);
        // Reiniciar solo con la cabeza quieta y la vista despejada (S5: un L1 con las camaras
        // tapadas no sirve y escala a un L2 de 3 s).
        const bool view_clear = !carina_tracking::fresh(
            steady_now_ns(), g_state.stereo_low_tex_ns.load(std::memory_order_relaxed),
            carina_tracking::low_texture_hold_ns);
        const bool head_still = still_s >= carina_tracking::still_needed_s && view_clear;

        const bool usable_rc = rc == VITURE_GLASSES_SUCCESS && finite_ok;
        bool sensors_live = false;
        bool waiting_for_acquisition = false;
        if (!g_cfg.mock_mode) {
            const carina_tracking::SensorArrival arrivals{
                g_state.imu_arrival_ns.load(std::memory_order_relaxed),
                g_state.stereo_arrival_ns.load(std::memory_order_relaxed),
            };
            sensors_live = arrivals.live(steady_now_ns());
            waiting_for_acquisition = carina_tracking::acquiring(now - provider_started, acquired, sensors_live);
            const bool sdk_stable = usable_rc && status == 0 && sensors_live;
            carina_tracking::Divergence divergence{};
            if (sdk_stable) {
                divergence = divergence_guard.update(t_sec, pose, acc_dev_cur, gyr_cur);
            } else {
                divergence_guard.clear();
            }
            // Camaras tapadas/cegadas: Carina sigue con status=0 propagando solo con la IMU.
            const uint64_t low_tex_ns = g_state.stereo_low_tex_ns.load(std::memory_order_relaxed);
            if (sdk_stable && !divergence.reason &&
                carina_tracking::fresh(steady_now_ns(), low_tex_ns, carina_tracking::low_texture_hold_ns)) {
                divergence.reason = "occlusion";
            }

            const bool was_held = divergence_hold.active();
            divergence_hold.update(now, divergence.reason != nullptr, sdk_stable);
            if (!was_held && divergence_hold.active()) {
                hide_lines_now();
                ar_log("VIO Divergence Guard (%s): step=%.3fm v_win=%.2fm/s dv08=%.2f gyr=%.2f acc_dev=%.2f -> hiding lines (status=1)",
                       divergence.reason, divergence.step_m, divergence.speed_mps, divergence.speed_increase,
                       gyr_cur, divergence.mean_accel_deviation);
            } else if (was_held && !divergence_hold.active()) {
                ar_log("VIO divergence cleared with stable poses, without SDK reset");
            }

            const bool held = divergence_hold.active();
            if (!sdk_stable || held) {
                status = 1;
                pred_ok = false;
            }
            if (!waiting_for_acquisition && divergence_hold.needs_reset(now, sensors_live) &&
                (head_still || !sensors_live || !g_cfg.recovery_still) &&
                now - last_vio_reset_tp >= std::chrono::seconds(2)) {
                trigger_level1_reset("divergence_guard_persistent", now);
                // The current sample was taken before the reset.
                now = std::chrono::steady_clock::now();
            }
        }

        if (usable_rc) {
            err_timer_active = false;
            if (status == 0) {
                lost_timer_active = false;
                level1_pending = false;
                if (!stable_timer_active) {
                    stable_timer_active = true;
                    stable_since = now;
                } else {
                    if (now - stable_since >= std::chrono::milliseconds(500)) acquired = true;
                    if (now - stable_since >= std::chrono::seconds(2)) level1_attempts_since_stable = 0;
                }
            } else if (!g_cfg.mock_mode) {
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
                    if (lost_s >= 1.5 && std::chrono::duration<double>(now - last_usb_check).count() >= 1.0) {
                        last_usb_check = now;
                        if (find_carina_pids_linux().empty()) {
                            usb_alive = false;
                            ar_log("VITURE glasses disconnected over USB. Exiting cleanly.");
                            g_running = false;
                            break;
                        }
                    }
                    if (usb_alive && level1_pending) {
                        double since_l1 = std::chrono::duration<double>(now - level1_tp).count();
                        bool cb_frozen = (g_state.imu_cb_count.load() == level1_imu_cnt ||
                                          (level1_stereo_cnt > 0 && g_state.stereo_cb_count.load() == level1_stereo_cnt));
                        if (since_l1 >= 1.2 && cb_frozen) {
                            static auto last_frozen_log = now - std::chrono::seconds(10);
                            if ((now - last_frozen_log) >= std::chrono::seconds(2)) {
                                last_frozen_log = now;
                                ar_log("VIO Level1 callbacks frozen after %.2fs (imu=%llu stereo=%llu) -> escalating to Level2",
                                       since_l1,
                                       static_cast<unsigned long long>(g_state.imu_cb_count.load()),
                                       static_cast<unsigned long long>(g_state.stereo_cb_count.load()));
                            }
                            if (!trigger_level2_restart("level1_callbacks_frozen", now) && !g_running) break;
                        } else if (since_l1 >= 2.0) {
                            level1_pending = false;
                        }
                    }
                    const bool motion_gate = sensors_live && !head_still && g_cfg.recovery_still;
                    if (motion_gate && lost_s >= 2.0 &&
                        std::chrono::duration<double>(now - last_wait_still_log).count() >= 3.0) {
                        last_wait_still_log = now;
                        ar_log("VIO perdido %.1fs: se espera quietud y vista despejada para reiniciar (quieta %.2fs, vista %s)",
                               lost_s, still_s, view_clear ? "ok" : "tapada");
                    }
                    if (g_cfg.recovery_still && sensors_live && head_still && usb_alive && g_running &&
                        !level1_pending && !waiting_for_acquisition && !divergence_hold.active() && t_sec >= 3.5) {
                        // Quieto y perdido: L1 en cuanto lleva >=1.5 s perdido; si no vuelve en 2.5 s quieto, L2.
                        double since_l1_rst = std::chrono::duration<double>(now - last_vio_reset_tp).count();
                        double since_l2_rst = std::chrono::duration<double>(now - last_level2_tp).count();
                        if (level1_attempts_since_stable == 0) {
                            if (lost_s >= 1.5 && since_l1_rst >= 2.0) trigger_level1_reset("still_lost", now);
                        } else if (lost_s >= 2.5 && since_l1_rst >= 2.5 && since_l2_rst >= 8.0) {
                            if (!trigger_level2_restart("still_lost_escalation", now) && !g_running) break;
                        }
                    } else if (!motion_gate && usb_alive && g_running && !level1_pending && !waiting_for_acquisition &&
                        !divergence_hold.active() && t_sec >= 3.5) {
                        double since_l1_rst = std::chrono::duration<double>(now - last_vio_reset_tp).count();
                        double since_l2_rst = std::chrono::duration<double>(now - last_level2_tp).count();
                        if (level1_attempts_since_stable == 0) {
                            if (carina_tracking::first_loss_needs_reset(now - lost_since, sensors_live) &&
                                since_l1_rst >= 2.0) {
                                trigger_level1_reset(sensors_live ? "tracking_not_reacquired" : "sensor_gap", now);
                            }
                        } else if (level1_attempts_since_stable == 1) {
                            if (lost_s >= 2.5 && since_l1_rst >= 2.5) trigger_level1_reset("auto_recovery_retry", now);
                        } else {
                            if (lost_s >= 2.5 && since_l2_rst >= 8.0) {
                                if (!trigger_level2_restart("auto_recovery_level2_escalation", now) && !g_running) break;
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
                ar_log("First Carina pose%s: status=%d p=(%.4f,%.4f,%.4f) q=(%.4f,%.4f,%.4f,%.4f)",
                       g_cfg.mock_mode ? " [MOCK]" : "",
                       status, pose[0], pose[1], pose[2], pose[3], pose[4], pose[5], pose[6]);
            }

            // ---- Fusion espacial: despues de todas las guardias (usan la pose cruda), antes de la pose relativa.
            anda_sf::Output fus;
            bool fused_ok = false;
            if (g_fusion) {
                const uint64_t f0 = steady_now_ns();
                const uint64_t epoch = vio_reset_count * 1000ULL + vio_level2_count;
                fus = g_fusion->update(fusion_pose_t, pose, pose + 3, status, epoch);
                g_fusion_ns_sum += steady_now_ns() - f0;
                g_fusion_n++;
                if (fus.flags & anda_sf::kRotBlend) g_fusion_rot_blend++;
                if (fus.flags & anda_sf::kTransBlend) g_fusion_trans_blend++;
                if (fus.flags & (anda_sf::kRotJump | anda_sf::kTransJump)) {
                    ar_log("Spatial fusion: salto de Carina mostrado de golpe (innov %.3fm %.1fdeg flags=%d)",
                           fus.innov_m, fus.innov_deg, fus.flags);
                }
                fused_ok = fus.valid && status == 0 && fusion_live;
                if (g_trace.enabled()) {
                    lab::FusionRec tr{};
                    tr.mono_ns = sample_mono_ns;
                    tr.t_pose = fusion_pose_t;
                    std::memcpy(tr.raw, pose, sizeof(tr.raw));
                    for (int k = 0; k < 3; ++k) {
                        tr.fused[k] = static_cast<float>(fus.pos[k]);
                        tr.vel[k] = static_cast<float>(fus.vel[k]);
                        tr.omega[k] = static_cast<float>(fus.omega_b[k]);
                        tr.ba[k] = static_cast<float>(g_fusion->accel_bias()[k]);
                        tr.bg[k] = static_cast<float>(g_fusion->gyro_bias()[k]);
                    }
                    for (int k = 0; k < 4; ++k) tr.fused[3 + k] = static_cast<float>(fus.quat[k]);
                    tr.dev_m = static_cast<float>(fus.dev_m);
                    tr.dev_deg = static_cast<float>(fus.dev_deg);
                    tr.innov_m = static_cast<float>(fus.innov_m);
                    tr.innov_deg = static_cast<float>(fus.innov_deg);
                    tr.valid = fus.valid ? 1 : 0;
                    tr.flags = fus.flags;
                    tr.live = fusion_live ? 1 : 0;
                    tr.status = status;
                    g_trace.fusion.push(&tr);
                }
            }
            float fused_pose[7] = {0, 0, 0, 1, 0, 0, 0};
            float fused_render[7] = {0, 0, 0, 1, 0, 0, 0};
            if (fused_ok) {
                anda_sf::Fusion::extrapolate(fus, 0.0, fused_pose);
                const double h = (g_cfg.render_pose == "poll") ? 0.0 : g_cfg.predict_ms * 1e-3;
                anda_sf::Fusion::extrapolate(fus, h, fused_render);
            }

            float rel_out[7] = {};
            float render_out[7] = {};
            uint64_t gen_out = 1;
            {
                std::lock_guard<std::mutex> lk(g_state.mtx);
                std::memcpy(g_state.raw_pose, pose, sizeof(pose));
                g_state.pose_status = status;
                g_state.latest_pose_ns = sample_mono_ns;

                Mat3 r_wc = quat_to_mat3(pose[3], pose[4], pose[5], pose[6]);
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
                        g_state.has_nonempty_scene = false;
                    }
                    if (!g_state.recenter_req || do_recenter) {
                        g_state.recenter_req = false;
                    }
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

                // pose relativa (la que recibe Python y la que dibuja el render): fusionada si la fusion esta activa
                to_rel_pose(fused_ok ? fused_pose : pose, g_state.rel_pose);
                bool cb_used = false;
                if (g_cfg.render_pose == "cb") {
                    float cbp[7];
                    uint64_t cb_ns = 0;
                    {
                        std::lock_guard<std::mutex> lk2(g_cbpose_mtx);
                        std::memcpy(cbp, g_cbpose, sizeof(cbp));
                        cb_ns = g_cbpose_ns;
                    }
                    if (cb_ns != 0 && sample_mono_ns >= cb_ns && (sample_mono_ns - cb_ns) < 120000000ULL) {
                        to_rel_pose(cbp, g_state.render_rel_pose);
                        cb_used = true;
                    }
                }
                if (cb_used) {
                } else if (fused_ok) {
                    to_rel_pose(fused_render, g_state.render_rel_pose);
                } else if (g_cfg.render_pose == "poll") {
                    std::memcpy(g_state.render_rel_pose, g_state.rel_pose, sizeof(g_state.render_rel_pose));
                } else if (pred_ok) {
                    to_rel_pose(pred_pose, g_state.render_rel_pose);
                } else {
                    std::memcpy(g_state.render_rel_pose, g_state.rel_pose, sizeof(g_state.render_rel_pose));
                }
                std::memcpy(rel_out, g_state.rel_pose, sizeof(rel_out));
                std::memcpy(render_out, g_state.render_rel_pose, sizeof(render_out));
            }

            if (g_cfg.vio_diag && !diag_logged && !g_cfg.mock_mode && t_sec >= 3.5 &&
                g_state.pose_poll_stable.load() == 0 && g_state.stereo_cb_count.load() > 0) {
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
                printf("VIO Diagnostic @ %.1fs: pose_stable=0, stereo=%dx%d mean_L=%.1f mean_R=%.1f\n",
                       t_sec, sw, sh, ml, mr);
            }

            if (g_diag_on && g_diag.want(anda_diag::S_POSE)) {
                anda_diag::PoseRec dr{};
                dr.t_req_ns = poll_req_ns;
                dr.t_done_ns = sample_mono_ns;
                dr.gen = gen_out;
                dr.rc = rc;
                dr.status = status;
                dr.pred_rc = pred_rc;
                dr.pred_status = pred_status;
                std::memcpy(dr.raw, pose, sizeof(dr.raw));
                if (pred_ok) std::memcpy(dr.pred, pred_pose, sizeof(dr.pred));
                std::memcpy(dr.rel, rel_out, sizeof(dr.rel));
                std::memcpy(dr.render_rel, render_out, sizeof(dr.render_rel));
                if (g_fusion && fus.valid) anda_sf::Fusion::extrapolate(fus, 0.0, dr.fused);   // tambien en shadow
                dr.fus_mode = g_fusion ? (g_fusion_live.load() ? 1 : 2) : 0;
                dr.fus_valid = fus.valid ? 1 : 0;
                dr.fus_flags = fus.flags;
                dr.dev_mm = static_cast<float>(fus.dev_m * 1000.0);
                dr.dev_deg = static_cast<float>(fus.dev_deg);
                dr.innov_mm = static_cast<float>(fus.innov_m * 1000.0);
                dr.innov_deg = static_cast<float>(fus.innov_deg);
                dr.speed_mps = static_cast<float>(pose_speed_ema);
                dr.lines_visible = g_state.has_nonempty_scene.load() ? 1 : 0;
                dr.drift_suspect = g_state.vio_drift_suspect.load() ? 1 : 0;
                dr.recovery_flags = level1_pending ? 1 : 0;
                dr.imu_count = g_state.imu_cb_count.load();
                dr.stereo_count = g_state.stereo_cb_count.load();
                dr.rgb_count = g_state.rgb_cb_count.load();
                dr.posecb_count = g_posecb_count.load();
                g_diag.push_pose(dr, sample_mono_ns);
            }
            if (g_diag_on) g_diag.note_tracking(status == 0, sample_mono_ns, "status!=0");
            const bool send_udp_now = ((now - last_udp_tx_tp) >= tx_gate) ||
                                      (status != prev_tx_status) ||
                                      (gen_out != prev_tx_gen);
            if (send_udp_now) {
                // IMU agregado desde el ultimo envio (acumulado vuelta a vuelta; ver tx_*)
                double agg_ax_t = 0.0, agg_ay_t = 0.0, agg_az_t = 0.0, agg_gyr_rms_t = 0.0, agg_jerk_t = 0.0;
                const double agg_jerk_lp_t = tx_jerk_lp;
                uint32_t agg_n_t = tx_agg_n;
                if (agg_n_t > 0) {
                    double inv_n = 1.0 / static_cast<double>(agg_n_t);
                    agg_ax_t = tx_acc_sum[0] * inv_n;
                    agg_ay_t = tx_acc_sum[1] * inv_n;
                    agg_az_t = tx_acc_sum[2] * inv_n;
                    agg_gyr_rms_t = std::sqrt(tx_gyr_sq * inv_n);
                    agg_jerk_t = tx_jerk_max;
                }
                tx_acc_sum[0] = tx_acc_sum[1] = tx_acc_sum[2] = 0.0;
                tx_gyr_sq = 0.0;
                tx_jerk_max = 0.0;
                tx_jerk_lp = 0.0;
                tx_agg_n = 0;

                double dt_tx = std::chrono::duration<double>(now - last_drift_check_tp).count();
                if (dt_tx < 0.0 || dt_tx > 0.25) dt_tx = 0.0;
                last_drift_check_tp = now;

                if (!g_cfg.mock_mode && agg_n_t > 0) {
                    double acc_norm = std::sqrt(agg_ax_t * agg_ax_t + agg_ay_t * agg_ay_t + agg_az_t * agg_az_t);
                    bool imu_still = (agg_gyr_rms_t < 0.08) && (std::fabs(acc_norm - 9.75) < 0.25);
                    if (status == 0 && pose_speed_ema > 0.35 && imu_still) {
                        drift_hold_s += dt_tx;
                        if (drift_hold_s >= 0.40 && !g_state.vio_drift_suspect.load()) {
                            g_state.vio_drift_suspect = true;
                            g_state.vio_drift_events++;
                            fprintf(stderr,
                                    "Warning: VIO drift suspected (pose_speed=%.2fm/s while IMU still gyr=%.3f |a|=%.2f)\n",
                                    pose_speed_ema, agg_gyr_rms_t, acc_norm);
                        }
                    } else {
                        drift_hold_s = 0.0;
                        g_state.vio_drift_suspect = false;
                    }
                } else {
                    drift_hold_s = 0.0;
                    g_state.vio_drift_suspect = false;
                }

                if (tx_sock >= 0) {
                    char msg[1600];
                    int len = snprintf(
                        msg, sizeof(msg),
                        "{\"mono_ns\":%llu,\"seq\":%llu,\"t\":%.4f,\"gen\":%llu,\"predict_ms\":%.1f,"
                        "\"pose\":[%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f],"
                        "\"raw_pose\":[%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f],"
                        "\"imu\":[%.5f,%.5f,%.5f,%.5f,%.5f,%.5f],\"imu_ts\":%.4f,"
                        "\"imu_agg\":[%.5f,%.5f,%.5f,%.5f,%.2f,%u],\"jerk_lp\":%.2f,"
                        "\"status\":%d,\"fusion\":[%d,%d,%d,%.2f,%.3f,%.2f,%.3f],"
                        "\"imu_count\":%llu,\"stereo_count\":%llu,\"rgb_count\":%llu}",
                        static_cast<unsigned long long>(sample_mono_ns),
                        static_cast<unsigned long long>(seq_out),
                        t_sec,
                        static_cast<unsigned long long>(gen_out),
                        g_cfg.predict_ms,
                        rel_out[0], rel_out[1], rel_out[2], rel_out[3], rel_out[4], rel_out[5], rel_out[6],
                        pose[0], pose[1], pose[2], pose[3], pose[4], pose[5], pose[6],
                        imu_copy[0], imu_copy[1], imu_copy[2], imu_copy[3], imu_copy[4], imu_copy[5], imu_ts_copy,
                        agg_ax_t, agg_ay_t, agg_az_t, agg_gyr_rms_t, agg_jerk_t, agg_n_t, agg_jerk_lp_t,
                        status,
                        g_fusion ? (fusion_live ? 1 : 2) : 0, fused_ok ? 1 : 0, fus.flags,
                        fus.dev_m * 1000.0, fus.dev_deg, fus.innov_m * 1000.0, fus.innov_deg,
                        static_cast<unsigned long long>(g_state.imu_cb_count.load()),
                        static_cast<unsigned long long>(g_state.stereo_cb_count.load()),
                        static_cast<unsigned long long>(g_state.rgb_cb_count.load()));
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
                last_udp_tx_tp = now;
                prev_tx_status = status;
                prev_tx_gen = gen_out;
            }
        } else {
            {
                std::lock_guard<std::mutex> lk(g_state.mtx);
                g_state.pose_speed_mps = 0.0;
            }
            has_prev_pose = false;
            pose_speed_ema = 0.0;
            drift_hold_s = 0.0;
            g_state.vio_drift_suspect = false;

            g_state.pose_poll_err++;
            if (g_diag_on) {
                if (g_diag.want(anda_diag::S_POSE)) {
                    anda_diag::PoseRec dr{};
                    dr.t_req_ns = poll_req_ns;
                    dr.t_done_ns = sample_mono_ns;
                    dr.rc = rc;
                    dr.status = status;
                    dr.pred_rc = pred_rc;
                    dr.pred_status = pred_status;
                    dr.raw[3] = dr.pred[3] = dr.fused[3] = dr.rel[3] = dr.render_rel[3] = 1.0f;
                    dr.fus_mode = g_fusion ? (g_fusion_live.load() ? 1 : 2) : 0;
                    dr.recovery_flags = (level1_pending ? 1 : 0) | 2;   // bit1: error de la consulta SDK
                    dr.imu_count = g_state.imu_cb_count.load();
                    dr.stereo_count = g_state.stereo_cb_count.load();
                    dr.rgb_count = g_state.rgb_cb_count.load();
                    dr.posecb_count = g_posecb_count.load();
                    g_diag.push_pose(dr, sample_mono_ns);
                }
                g_diag.note_tracking(false, sample_mono_ns, "error de consulta SDK");
            }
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

            // Latido UDP con status=1 para que el nucleo, la grabacion y el estado sigan vivos y vean la perdida.
            if (tx_sock >= 0 && (now - last_udp_tx_tp) >= tx_gate) {
                last_udp_tx_tp = now;
                float raw_copy[7] = {};
                float rel_hb[7] = {};
                uint64_t gen_hb = 1;
                {
                    std::lock_guard<std::mutex> lk(g_state.mtx);
                    std::memcpy(raw_copy, g_state.raw_pose, sizeof(raw_copy));
                    std::memcpy(rel_hb, g_state.rel_pose, sizeof(rel_hb));
                    gen_hb = g_state.recenter_gen;
                }
                const uint64_t seq_hb = ++g_state.pose_seq;
                char hb[1600];
                int hlen = snprintf(
                    hb, sizeof(hb),
                    "{\"mono_ns\":%llu,\"seq\":%llu,\"t\":%.4f,\"gen\":%llu,\"predict_ms\":%.1f,"
                    "\"pose\":[%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f],"
                    "\"raw_pose\":[%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f],"
                    "\"imu\":[%.5f,%.5f,%.5f,%.5f,%.5f,%.5f],\"imu_ts\":%.4f,"
                    "\"imu_agg\":[%.5f,%.5f,%.5f,%.5f,%.2f,%u],\"jerk_lp\":%.2f,"
                    "\"status\":1,\"imu_count\":%llu,\"stereo_count\":%llu,\"rgb_count\":%llu}",
                    static_cast<unsigned long long>(sample_mono_ns),
                    static_cast<unsigned long long>(seq_hb), t_sec,
                    static_cast<unsigned long long>(gen_hb), g_cfg.predict_ms,
                    rel_hb[0], rel_hb[1], rel_hb[2], rel_hb[3], rel_hb[4], rel_hb[5], rel_hb[6],
                    raw_copy[0], raw_copy[1], raw_copy[2], raw_copy[3], raw_copy[4], raw_copy[5], raw_copy[6],
                    imu_copy[0], imu_copy[1], imu_copy[2], imu_copy[3], imu_copy[4], imu_copy[5], imu_ts_copy,
                    agg_ax, agg_ay, agg_az, agg_gyr_rms, agg_jerk_max, agg_n, agg_jerk_lp,
                    static_cast<unsigned long long>(g_state.imu_cb_count.load()),
                    static_cast<unsigned long long>(g_state.stereo_cb_count.load()),
                    static_cast<unsigned long long>(g_state.rgb_cb_count.load()));
                if (hlen > 0 && hlen < static_cast<int>(sizeof(hb))) {
                    ssize_t sent = sendto(tx_sock, hb, static_cast<size_t>(hlen), 0,
                                          reinterpret_cast<sockaddr*>(&tx_addr), sizeof(tx_addr));
                    if (sent >= 0) g_state.udp_tx_count++;
                    else g_state.udp_tx_err++;
                }
                prev_tx_status = 1;
            }

            if (!g_cfg.mock_mode) {
                bool usb_alive = true;
                if (err_s >= 1.5 && std::chrono::duration<double>(now - last_usb_check).count() >= 1.0) {
                    last_usb_check = now;
                    if (find_carina_pids_linux().empty()) {
                        usb_alive = false;
                        ar_log("VITURE glasses disconnected over USB during pose errors. Exiting cleanly.");
                        g_running = false;
                        break;
                    }
                }
                if (usb_alive && !waiting_for_acquisition && !divergence_hold.active() &&
                    ((!in_grace && err_s >= 1.0) || (level1_pending && err_s >= 1.5))) {
                    if (!trigger_level2_restart("sdk_pose_error_usb_alive", now) && !g_running) break;
                }
            }
        }

        next_tick += period;
        auto after = std::chrono::steady_clock::now();
        if (next_tick < after) {
            next_tick = after + period;
        }
        std::this_thread::sleep_until(next_tick);
    }

    if (tx_sock >= 0) close(tx_sock);
    if (rx_sock >= 0) close(rx_sock);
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

static void write_stats_json_atomic_now(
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
        "\"spatial_fusion\":\"%s\",\"fusion_profile\":\"%s\",\"fusion_us_per_update\":%.2f,"
        "\"fusion_resets\":%llu,\"fusion_jumps_shown\":%llu,\"fusion_rot_blends\":%llu,\"fusion_trans_blends\":%llu,"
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
        g_fusion ? (g_fusion_live.load() ? "on" : "shadow") : "off",
        g_cfg.fusion_profile.c_str(),
        g_fusion_n.load() ? static_cast<double>(g_fusion_ns_sum.load()) / g_fusion_n.load() / 1000.0 : 0.0,
        static_cast<unsigned long long>(g_fusion ? g_fusion->resets() : 0),
        static_cast<unsigned long long>(g_fusion ? g_fusion->rot_jumps() + g_fusion->trans_jumps() : 0),
        static_cast<unsigned long long>(g_fusion_rot_blend.load()),
        static_cast<unsigned long long>(g_fusion_trans_blend.load()),
        gl_r.c_str(),
        gl_v.c_str(),
        vid_d.c_str(),
        rw,
        rh
    );
    std::fclose(f);
    std::rename(tmp.c_str(), path.c_str());
}

// En el hilo de E/S: el render no espera al disco.
static void write_stats_json_atomic(const std::string& path, double render_fps, double frame_ms_avg, double frame_ms_p95,
                                    double pose_hz, double imu_hz, double rgb_hz, double udp_tx_hz, double udp_rx_hz,
                                    double scene_age_ms, double pose_to_render_ms) {
    if (path.empty()) return;
    io_post([=]() {
        write_stats_json_atomic_now(path, render_fps, frame_ms_avg, frame_ms_p95, pose_hz, imu_hz, rgb_hz, udp_tx_hz,
                                    udp_rx_hz, scene_age_ms, pose_to_render_ms);
    });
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

    const float kFramePx = 8.0f;   // grosor del marco de prueba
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
                } else if (k == SDLK_f && g_fusion) {
                    g_fusion_live = !g_fusion_live.load();
                    ar_log("Spatial fusion %s (tecla f)", g_fusion_live.load() ? "ON" : "SHADOW");
                    if (g_trace.enabled()) g_trace.event("FUSION_MODE", "%s via tecla", g_fusion_live.load() ? "on" : "shadow");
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
        Vec3 latch_ref_p{0, 0, 0};
        float latch_ref_yaw = 0.0f;
        long latch_epoch = -1;
        bool latch_ref_ok = false;
        {
            std::lock_guard<std::mutex> lk(g_state.mtx);
            std::memcpy(rel_pose, g_state.render_rel_pose, sizeof(rel_pose));
            status = g_state.pose_status;
            cur_gen = g_state.recenter_gen;
            pose_ns = g_state.latest_pose_ns;
            latch_ref_p = g_state.pos_ref;
            latch_ref_yaw = g_state.yaw_ref;
            latch_epoch = g_state.lite_epoch;
            latch_ref_ok = g_state.ref_locked_stable && !g_state.recenter_req;
            if (!carina_tracking::fresh(steady_now_ns(), pose_ns, carina_tracking::max_pose_age_ns)) {
                status = 1;
            }
            if (status == 0) {
                if (g_cfg.diag_anchor) {
                    quads.push_back(diagnostic_anchor_quad(g_cfg.eye_height));
                    lines.push_back(diagnostic_anchor_tick(g_cfg.eye_height));
                } else if (g_state.has_ext_scene) {
                    double age = std::chrono::duration<double>(f_start - g_state.ext_tp).count();
                    scene_age_ms = age * 1000.0;
                    bool gen_ok = (g_state.ext_gen == 0 || g_state.ext_gen == cur_gen);
                    if (age <= 0.60 && gen_ok) {
                        quads = g_state.ext_quads;
                        lines = g_state.ext_lines;
                    }
                }
            }
        }

        const bool has_content = (status == 0) && (!quads.empty() || !lines.empty());
        bool swapped_this_frame = false;

        // Pose tomada ahora (no la del hilo de 60 Hz, de 0 a 17 ms más vieja según el desfase entre ambos relojes) y
        // predicha hasta la salida de la luz. Solo con contenido, pose válida y el mismo mundo y referencia que el
        // hilo de pose; si no, se dibuja como antes.
        const float latch_ms = g_render_predict_ms.load();
        if (has_content && g_lite && latch_ms >= 0.0f && latch_ref_ok && !g_cfg.mock_mode) {
            float fresh[7], fresh_pred[7];
            int fresh_status = 1;
            const long ep = g_lite->sample(fresh, fresh_status, fresh_pred, latch_ms * 1e-3);
            if (fresh_status == 0 && ep == latch_epoch) {
                const float* src = latch_ms > 0.0f ? fresh_pred : fresh;
                const Vec3 d = mat3_mul_vec(quat_to_mat3(src[3], src[4], src[5], src[6]), g_cfg.lite_eye_m);
                const Mat3 r_cancel = rot_y(-latch_ref_yaw);
                const Vec3 dp = {src[0] + d.x - latch_ref_p.x, src[1] + d.y - latch_ref_p.y, src[2] + d.z - latch_ref_p.z};
                const Vec3 t_rel = mat3_mul_vec(r_cancel, dp);
                float q_rel[4] = {};
                mat3_to_quat(mat3_mul(r_cancel, quat_to_mat3(src[3], src[4], src[5], src[6])), q_rel);
                rel_pose[0] = t_rel.x; rel_pose[1] = t_rel.y; rel_pose[2] = t_rel.z;
                for (int k = 0; k < 4; ++k) rel_pose[3 + k] = q_rel[k];
                pose_ns = steady_now_ns();
            }
        }

        const bool frame_on = g_frame_on.load();
        if (!has_content && !frame_on && !g_cfg.always_swap && blank_swaps >= 3 && !size_changed) {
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
            } else if (!frame_on) {
                blank_swaps++;
            }

            if (frame_on) {
                // Pegado al último píxel de cada lado y fijo a la cabeza: no depende de la pose ni de que haya líneas.
                blank_swaps = 0;
                const float bx = 2.0f * kFramePx / W, by = 2.0f * kFramePx / H;
                const float bars[4][8] = {
                    {-1, -1, 1, -1, 1, -1 + by, -1, -1 + by},
                    {-1, 1 - by, 1, 1 - by, 1, 1, -1, 1},
                    {-1, -1 + by, -1 + bx, -1 + by, -1 + bx, 1 - by, -1, 1 - by},
                    {1 - bx, -1 + by, 1, -1 + by, 1, 1 - by, 1 - bx, 1 - by}};
                glUniform4f(u_color, 1.0f, 0.55f, 0.0f, 1.0f);   // naranja: no se confunde con las líneas
                for (const auto& bar : bars) {
                    glVertexAttribPointer(static_cast<GLuint>(a_pos), 2, GL_FLOAT, GL_FALSE, 0, bar);
                    glDrawArrays(GL_TRIANGLE_FAN, 0, 4);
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
            tr.pose_source = (g_fusion && g_fusion_live.load()) ? 3
                : ((g_cfg.render_pose == "cb") ? 2 : (g_cfg.render_pose == "poll" ? 0 : 1));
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
    // Vigilante de cierre: si tras pedir la parada el proceso no termina en 5 s (p. ej. xr_device_provider_stop
    // bloqueado por USB), se sale a la fuerza para no dejar la terminal congelada ni las gafas ocupadas.
    std::thread([]() {
        while (g_running.load()) std::this_thread::sleep_for(std::chrono::milliseconds(100));
        std::this_thread::sleep_for(std::chrono::seconds(5));
        ar_log("Cierre colgado >5 s (SDK bloqueado): salida forzada.");
        close_native_log();
        _exit(g_exit_code.load() != 0 ? g_exit_code.load() : 1);
    }).detach();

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
        } else if (std::strcmp(argv[i], "--spatial-fusion") == 0 && i + 1 < argc) {
            g_cfg.spatial_fusion = argv[++i];
        } else if (std::strcmp(argv[i], "--fusion-profile") == 0 && i + 1 < argc) {
            g_cfg.fusion_profile = argv[++i];
        } else if (std::strcmp(argv[i], "--diag-port") == 0 && i + 1 < argc) {
            g_cfg.diag_port = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--diag-sources") == 0 && i + 1 < argc) {
            g_cfg.diag_sources = argv[++i];
        } else if (std::strcmp(argv[i], "--diag-stereo-div") == 0 && i + 1 < argc) {
            g_cfg.diag_stereo_div = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--diag-rgb-div") == 0 && i + 1 < argc) {
            g_cfg.diag_rgb_div = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--diag-preroll-mb") == 0 && i + 1 < argc) {
            g_cfg.diag_preroll_mb = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--diag-burst-s") == 0 && i + 1 < argc) {
            g_cfg.diag_burst_s = std::atof(argv[++i]);
        } else if (std::strcmp(argv[i], "--diag-label") == 0 && i + 1 < argc) {
            g_cfg.diag_label = argv[++i];
        } else if (std::strcmp(argv[i], "--frame") == 0) {
            g_frame_on = true;
        } else if (std::strcmp(argv[i], "--hud") == 0) {
            g_cfg.show_hud = true;
        } else if (std::strcmp(argv[i], "--pose-source") == 0 && i + 1 < argc) {
            g_cfg.pose_source = argv[++i];
        } else if (std::strcmp(argv[i], "--lite-tuned") == 0) {
            g_cfg.lite_tuned = true;
        } else if (std::strcmp(argv[i], "--lite-batch5") == 0) {
            g_cfg.lite_batch = 5;
        } else if (std::strcmp(argv[i], "--lite-eye-mm") == 0) {
            float xyz[3];
            if (i + 3 >= argc) return 2;
            for (auto &mm : xyz) {
                char* end = nullptr;
                mm = std::strtof(argv[++i], &end);
                if (end == argv[i] || *end || !std::isfinite(mm) || std::abs(mm) > 150) return 2;
            }
            g_cfg.lite_eye_m = {xyz[0]*0.001f, xyz[1]*0.001f, xyz[2]*0.001f};
        } else if (std::strcmp(argv[i], "--lite-engine") == 0 && i + 1 < argc) {
            g_cfg.lite_engine = argv[++i];
        } else if (std::strcmp(argv[i], "--lite-config") == 0 && i + 1 < argc) {
            g_cfg.lite_config = argv[++i];
        } else if (std::strcmp(argv[i], "--lite-log") == 0 && i + 1 < argc) {
            g_cfg.lite_log = argv[++i];
        } else if (std::strcmp(argv[i], "--lite-arg") == 0 && i + 1 < argc) {
            g_cfg.lite_args.emplace_back(argv[++i]);
        } else if (std::strcmp(argv[i], "--render-predict-ms") == 0 && i + 1 < argc) {
            g_render_predict_ms = static_cast<float>(std::atof(argv[++i]));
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
        } else if (std::strcmp(argv[i], "--sdk-vsync-cb") == 0) {
            g_cfg.sdk_vsync_cb = true;
        } else if (std::strcmp(argv[i], "--recovery-still") == 0 && i + 1 < argc) {
            g_cfg.recovery_still = std::strcmp(argv[++i], "off") != 0;
        } else if (std::strcmp(argv[i], "--recovery") == 0 && i + 1 < argc) {
            g_cfg.recovery = argv[++i];
        } else if (std::strcmp(argv[i], "--render-pose") == 0 && i + 1 < argc) {
            g_cfg.render_pose = argv[++i];
            if (g_cfg.render_pose == "cb") g_cfg.sdk_pose_cb = true;
        }
    }

#ifdef ANDA_NO_VITURE_SDK
    if (!g_cfg.mock_mode) {
        fprintf(stderr, "ERROR: Binary built without VITURE SDK (-DANDA_NO_VITURE_SDK). Run with --mock or rebuild with SDK.\n");
        return 1;
    }
#endif

    std::error_code ec;
    std::filesystem::create_directories(g_cfg.cache_dir, ec);
    if (!g_cfg.trace_dir.empty()) {
        std::filesystem::create_directories(g_cfg.trace_dir, ec);
        if (!g_trace.start(g_cfg.trace_dir)) {
            fprintf(stderr, "ERROR: no se pudo abrir la traza en %s\n", g_cfg.trace_dir.c_str());
            return 1;
        }
        g_trace.event("NATIVE_START", "predict_ms=%.1f pose_hz=%d sdk_pose_cb=%d sdk_vsync_cb=%d recovery=%s recovery_still=%d render_pose=%s headless=%d diag_anchor=%d",
                      g_cfg.predict_ms, g_cfg.pose_hz, g_cfg.sdk_pose_cb, g_cfg.sdk_vsync_cb, g_cfg.recovery.c_str(), g_cfg.recovery_still ? 1 : 0,
                      g_cfg.render_pose.c_str(), g_cfg.headless, g_cfg.diag_anchor);
    }

    open_native_log(g_cfg.log_file_path);
    ar_log("AndaAR (UNO Q v0.3.6) starting (pose_hz=%d predict_ms=%.1f mock=%d)",
           g_cfg.pose_hz, g_cfg.predict_ms, g_cfg.mock_mode ? 1 : 0);
    if (g_cfg.spatial_fusion == "on" || g_cfg.spatial_fusion == "shadow") {
        if (g_cfg.fusion_profile != "conservador" && g_cfg.fusion_profile != "medio" && g_cfg.fusion_profile != "firme") {
            fprintf(stderr, "ERROR: --fusion-profile debe ser conservador, medio o firme\n");
            return 2;
        }
        g_fusion = std::make_unique<anda_sf::Fusion>(anda_sf::Params::profile(g_cfg.fusion_profile.c_str()));
        g_fusion_live = (g_cfg.spatial_fusion == "on");
        const anda_sf::Params& fp = g_fusion->params();
        ar_log("Spatial fusion: %s (perfil %s: sigma_pos=%.3fm sigma_rot=%.2fdeg blend=%.2fs max_dev=%.3fm/%.1fdeg)",
               g_cfg.spatial_fusion.c_str(), g_cfg.fusion_profile.c_str(), fp.sigma_pos, fp.sigma_rot_deg,
               fp.blend_tau_s, fp.max_dev_m, fp.max_dev_deg);
        if (g_trace.enabled()) g_trace.event("FUSION_MODE", "%s perfil=%s", g_cfg.spatial_fusion.c_str(), g_cfg.fusion_profile.c_str());
    } else if (g_cfg.spatial_fusion != "off") {
        fprintf(stderr, "ERROR: --spatial-fusion debe ser off, on o shadow\n");
        return 2;
    }

    // ---- Diagnostico remoto: el Mac se conecta a diag_port (telemetria) y diag_port+1 (imagenes)
    bool diag_rgb_only = false;   // la camara RGB solo la pide el diagnostico (no hay visor/ROS que consuma el TCP 50053)
    if (g_cfg.diag_port > 0) {
        anda_diag::Options o;
        o.port = g_cfg.diag_port;
        o.allowed = 0;
        {
            std::string src = g_cfg.diag_sources;
            size_t pos = 0;
            while (pos <= src.size()) {
                size_t e = src.find(',', pos);
                if (e == std::string::npos) e = src.size();
                const std::string n = src.substr(pos, e - pos);
                if (n == "pose") o.allowed |= anda_diag::S_POSE;
                else if (n == "imu") o.allowed |= anda_diag::S_IMU;
                else if (n == "stereo") o.allowed |= anda_diag::S_STEREO;
                else if (n == "rgb") o.allowed |= anda_diag::S_RGB;
                else if (n == "scene") o.allowed |= anda_diag::S_SCENE;
                else if (n == "perf") o.allowed |= anda_diag::S_PERF;
                else if (n == "events") o.allowed |= anda_diag::S_EVENTS;
                else if (n == "posecb") o.allowed |= anda_diag::S_POSECB;
                else if (!n.empty()) fprintf(stderr, "Warning: --diag-sources: fuente desconocida '%s'\n", n.c_str());
                pos = e + 1;
            }
        }
        o.initial = anda_diag::S_POSE | anda_diag::S_SCENE | anda_diag::S_PERF | anda_diag::S_EVENTS;   // el Mac pide el resto
        o.stereo_div = g_cfg.diag_stereo_div;
        o.rgb_div = g_cfg.diag_rgb_div;
        o.preroll_mb = g_cfg.diag_preroll_mb;
        o.burst_s = g_cfg.diag_burst_s;
        o.label = g_cfg.diag_label;
        g_diag.perf_extra = [] {
            char b[640];
            const uint64_t fn = g_fusion_n.load();
            std::snprintf(b, sizeof(b),
                          "\"pose_ok\":%llu,\"pose_stable\":%llu,\"pose_err\":%llu,\"imu_cb\":%llu,\"stereo_cb\":%llu,\"rgb_cb\":%llu,"
                          "\"posecb\":%llu,\"vsync\":%llu,\"render_frames\":%llu,\"dropped_frames\":%llu,\"udp_tx\":%llu,\"udp_rx\":%llu,"
                          "\"drift_events\":%llu,\"fusion_us\":%.1f,\"fusion_rot_blend\":%llu,\"fusion_trans_blend\":%llu",
                          static_cast<unsigned long long>(g_state.pose_poll_ok.load()), static_cast<unsigned long long>(g_state.pose_poll_stable.load()),
                          static_cast<unsigned long long>(g_state.pose_poll_err.load()), static_cast<unsigned long long>(g_state.imu_cb_count.load()),
                          static_cast<unsigned long long>(g_state.stereo_cb_count.load()), static_cast<unsigned long long>(g_state.rgb_cb_count.load()),
                          static_cast<unsigned long long>(g_posecb_count.load()), static_cast<unsigned long long>(g_vsync_count.load()),
                          static_cast<unsigned long long>(g_state.render_frames.load()), static_cast<unsigned long long>(g_state.dropped_frames.load()),
                          static_cast<unsigned long long>(g_state.udp_tx_count.load()), static_cast<unsigned long long>(g_state.udp_rx_count.load()),
                          static_cast<unsigned long long>(g_state.vio_drift_events.load()),
                          fn ? static_cast<double>(g_fusion_ns_sum.load()) / static_cast<double>(fn) / 1000.0 : 0.0,
                          static_cast<unsigned long long>(g_fusion_rot_blend.load()), static_cast<unsigned long long>(g_fusion_trans_blend.load()));
            return std::string(b);
        };
        g_diag.on_command = [](const std::string& cmd, double v) {
            if (cmd == "spatial_fusion" && g_fusion) {
                g_fusion_live = v > 0.5;
                ar_log("Spatial fusion %s (diagnostico remoto)", v > 0.5 ? "ON" : "SHADOW");
                if (g_trace.enabled()) g_trace.event("FUSION_MODE", "%s via diag", v > 0.5 ? "on" : "shadow");
            }
        };
        if ((o.allowed & anda_diag::S_RGB) && !g_cfg.use_rgb_cam) {
            g_cfg.use_rgb_cam = true;
            diag_rgb_only = true;
        }
        if ((o.allowed & anda_diag::S_POSECB) && !g_cfg.sdk_pose_cb) g_cfg.sdk_pose_cb = true;
        if (g_diag.start(o)) {
            g_diag_on = true;
            ar_log("Diagnostico remoto activo: telemetria TCP %d, imagenes TCP %d (fuentes permitidas: %s)", o.port, o.port + 1,
                   g_cfg.diag_sources.c_str());
        } else {
            fprintf(stderr, "Warning: el diagnostico remoto no pudo abrir sus puertos; ANDA sigue sin el\n");
        }
    }

    XRDeviceProviderHandle handle = nullptr;
    XRCameraProviderHandle cam_handle = nullptr;
    int selected_pid = 0;

#ifndef ANDA_NO_VITURE_SDK
    if (!g_cfg.mock_mode) {
        xr_device_provider_set_log_hook(sdk_log_hook);
        xr_device_provider_set_log_level(g_trace.enabled() || g_cfg.vio_diag ? 2 : 1);
        auto pids = find_carina_pids_linux();
        if (pids.empty()) {
            ar_log("ERROR: No VITURE Carina device found over USB (/sys/bus/usb/devices, VID 0x35ca).");
            ar_log("Check USB-C hub connection, udev rule (/etc/udev/rules.d/70-viture.rules), or pass --mock.");
            xr_device_provider_set_log_hook(nullptr);
            close_native_log();
            return 1;
        }
        selected_pid = pids[0];
        ar_log("Detected VITURE Carina device PID=0x%04X", selected_pid);
        if (g_cfg.pose_source == "lite") {
            static anda_lite::PoseSource lite;
            std::string lite_error;
            if (g_cfg.lite_engine.empty() || g_cfg.lite_config.empty() ||
                !lite.start(g_cfg.lite_engine, g_cfg.lite_config, g_cfg.lite_log, lite_error, g_cfg.lite_tuned, g_cfg.lite_batch,
                            g_cfg.lite_args)) {
                ar_log("ERROR: --pose-source lite necesita --lite-engine y --lite-config. %s", lite_error.c_str());
                xr_device_provider_set_log_hook(nullptr);
                close_native_log();
                return 2;
            }
            g_lite = &lite;
            g_cfg.recovery = "observe";  // los reinicios L1/L2 son del VIO de Carina, que aqui no corre
            ar_log("Pose: ANDA VIO Lite (%s, %s); Carina en 3DoF", g_cfg.lite_engine.c_str(), g_cfg.lite_config.c_str());
            std::string extra;
            for (const auto& x : g_cfg.lite_args) extra += " " + x;
            ar_log("Motor: argumentos extra:%s | render: %s", extra.empty() ? " ninguno" : extra.c_str(),
                   g_render_predict_ms.load() >= 0 ? "pose al dibujar" : "pose del hilo de 60 Hz");
            if (g_render_predict_ms.load() >= 0) ar_log("Prediccion del render: %.1f ms", g_render_predict_ms.load());
        }
        handle = create_and_start_carina_linux(selected_pid, true);
        if (!handle) {
            xr_device_provider_set_log_hook(nullptr);
            close_native_log();
            return 2;
        }

        if (g_cfg.use_rgb_cam) {
            int cvid = xr_camera_provider_get_camera_vid(selected_pid);
            int cpid = xr_camera_provider_get_camera_pid(selected_pid);
            if (cpid != 0) {
                cam_handle = xr_camera_provider_create(cvid, cpid);
                if (!cam_handle) {
                    fprintf(stderr, "Warning: xr_camera_provider_create failed (VID=0x%04X PID=0x%04X)\n", cvid, cpid);
                } else if (xr_camera_provider_start(cam_handle, rgb_cb, nullptr) != VITURE_GLASSES_SUCCESS) {
                    fprintf(stderr, "Warning: xr_camera_provider_start failed\n");
                    xr_camera_provider_destroy(cam_handle);
                    cam_handle = nullptr;
                } else {
                    printf("Front RGB camera started (VID=0x%04X PID=0x%04X)\n", cvid, cpid);
                }
            }
        }
    }
#endif

    std::thread worker(sdk_and_udp_worker, &handle, selected_pid);
    std::thread rgb_srv;
    if (cam_handle != nullptr && !diag_rgb_only) {
        rgb_srv = std::thread(rgb_tcp_server_worker);
    }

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
    g_rgb.cv.notify_all();
    if (worker.joinable()) worker.join();
    if (rgb_srv.joinable()) rgb_srv.join();
    if (g_diag_on) g_diag.event("NATIVE_EXIT", "cierre de ANDA");

#ifndef ANDA_NO_VITURE_SDK
    if (cam_handle) {
        xr_camera_provider_stop(cam_handle);
        xr_camera_provider_destroy(cam_handle);
    }
    if (handle) {
        xr_device_provider_stop(handle);
        xr_device_provider_shutdown(handle);
        xr_device_provider_destroy(handle);
    }
    if (g_lite) {
        g_lite->stop();
        ar_log("ANDA VIO Lite: %s", g_lite->status_line().c_str());
        if (g_lite->log_dropped() > 0) ar_log("ANDA VIO Lite: %ld lineas de registro descartadas (disco lento)", g_lite->log_dropped());
    }
#endif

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
#ifndef ANDA_NO_VITURE_SDK
    if (!g_cfg.mock_mode) xr_device_provider_set_log_hook(nullptr);
#endif
    g_trace.event("NATIVE_END", "posecb=%llu vsync=%llu", static_cast<unsigned long long>(g_posecb_count.load()),
                  static_cast<unsigned long long>(g_vsync_count.load()));
    g_trace.stop();
    close_native_log();
    return (rc != 0) ? rc : g_exit_code.load();
}
