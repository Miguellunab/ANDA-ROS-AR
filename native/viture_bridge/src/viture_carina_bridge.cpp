// Puente nativo en C++ para VITURE Luma Ultra (arquitectura Carina).
// Acceso exclusivo a interfaz Carina (pose 6DoF, IMU, camaras laterales).
// NUNCA abre la camara RGB UVC (0c45:636b) ni modifica la configuracion grafica.

#include "carina_math.hpp"

#include <arpa/inet.h>
#include <dirent.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "viture_device_carina.h"
#include "viture_glasses_provider.h"
#include "viture_protocol_public.h"
#include "viture_result.h"
#include "viture_version.h"

namespace fs = std::filesystem;

namespace {

std::atomic<bool> g_stop_requested{false};

void signal_handler(int /*sig*/) {
    g_stop_requested.store(true);
}

int64_t now_mono_ns() {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

int64_t now_wall_ns() {
    timespec ts{};
    clock_gettime(CLOCK_REALTIME, &ts);
    return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

bool read_hex_file(const std::string& path, int* out) {
    std::ifstream f(path);
    if (!f.is_open()) return false;
    std::string s;
    std::getline(f, s);
    if (s.empty()) return false;
    char* end = nullptr;
    long v = std::strtol(s.c_str(), &end, 16);
    if (end == s.c_str()) return false;
    *out = static_cast<int>(v);
    return true;
}

int autodetect_carina_pid() {
    DIR* dir = opendir("/sys/bus/usb/devices");
    if (!dir) return -1;
    std::vector<int> found;
    struct dirent* ent = nullptr;
    while ((ent = readdir(dir)) != nullptr) {
        if (ent->d_name[0] == '.' || std::strchr(ent->d_name, ':') != nullptr) continue;
        std::string base = std::string("/sys/bus/usb/devices/") + ent->d_name;
        int vid = 0, pid = 0;
        if (!read_hex_file(base + "/idVendor", &vid) || vid != 0x35CA) continue;
        if (!read_hex_file(base + "/idProduct", &pid)) continue;
        if (pid == 0x1104 || pid == 0x1101) {
            found.push_back(pid);
        }
    }
    closedir(dir);
    if (found.empty()) return -1;
    for (int pid : found) {
        if (pid == 0x1104) return pid;
    }
    return found.front();
}

struct RateTracker {
    std::deque<int64_t> stamps_ns;
    static constexpr int64_t kWindowNs = 1500000000LL;

    void push(int64_t mono_ns) {
        stamps_ns.push_back(mono_ns);
        while (stamps_ns.size() > 2 && (mono_ns - stamps_ns.front()) > kWindowNs) {
            stamps_ns.pop_front();
        }
    }

    double hz() const {
        if (stamps_ns.size() < 2) return 0.0;
        const int64_t dt = stamps_ns.back() - stamps_ns.front();
        if (dt <= 0) return 0.0;
        return static_cast<double>(stamps_ns.size() - 1) * 1e9 / static_cast<double>(dt);
    }
};

struct ImuRecord {
    uint64_t seq = 0;
    double sdk_ts_s = 0.0;
    int64_t recv_mono_ns = 0;
    int64_t recv_wall_ns = 0;
    float ax = 0.0f, ay = 0.0f, az = 0.0f;
    float gx = 0.0f, gy = 0.0f, gz = 0.0f;
};

struct StereoStats {
    uint64_t seq = 0;
    double sdk_ts_s = 0.0;
    int64_t recv_mono_ns = 0;
    int width = 0;
    int height = 0;
    bool has_l0 = false, has_r0 = false, has_l1 = false, has_r1 = false;
    double mean_l0 = 0.0, mean_r0 = 0.0, mean_l1 = 0.0, mean_r1 = 0.0;
    double mad_l0_r0 = 0.0, mad_l0_l1 = 0.0, mad_r0_r1 = 0.0;
    double hz = 0.0;
};

struct StereoCaptureFrame {
    uint64_t seq = 0;
    double sdk_ts_s = 0.0;
    int64_t recv_mono_ns = 0;
    int width = 0;
    int height = 0;
    std::vector<uint8_t> l0, r0, l1, r1;
};

struct SharedState {
    std::mutex mtx;

    // 25 Hz pose callback
    uint64_t pose_cb_count = 0;
    double pose_cb_sdk_ts_s = 0.0;
    int64_t pose_cb_recv_mono_ns = 0;
    float pose_cb_gl[7] = {};
    RateTracker pose_cb_rate;

    // VSync callback
    uint64_t vsync_count = 0;
    double vsync_sdk_ts_s = 0.0;
    RateTracker vsync_rate;

    // IMU callback
    uint64_t imu_count = 0;
    ImuRecord latest_imu{};
    RateTracker imu_rate;
    std::deque<ImuRecord> imu_queue;
    static constexpr size_t kMaxImuQueue = 4096;

    // Stereo callback
    StereoStats stereo{};
    RateTracker stereo_rate;
    std::string capture_dir;
    int capture_limit = 0;
    int capture_saved = 0;
    std::vector<StereoCaptureFrame> captured_frames;
};

SharedState g_state;

double sample_mean(const uint8_t* buf, int width, int height) {
    if (!buf || width <= 0 || height <= 0) return 0.0;
    const int stride = 8;
    double sum = 0.0;
    int n = 0;
    for (int y = 0; y < height; y += stride) {
        const uint8_t* row = buf + y * width;
        for (int x = 0; x < width; x += stride) {
            sum += row[x];
            ++n;
        }
    }
    return (n > 0) ? (sum / n) : 0.0;
}

double sample_mad(const uint8_t* a, const uint8_t* b, int width, int height) {
    if (!a || !b || width <= 0 || height <= 0) return -1.0;
    const int stride = 8;
    double sum = 0.0;
    int n = 0;
    for (int y = 0; y < height; y += stride) {
        const uint8_t* ra = a + y * width;
        const uint8_t* rb = b + y * width;
        for (int x = 0; x < width; x += stride) {
            sum += std::abs(static_cast<int>(ra[x]) - static_cast<int>(rb[x]));
            ++n;
        }
    }
    return (n > 0) ? (sum / n) : -1.0;
}

void on_pose_cb(float* pose, double timestamp) {
    const int64_t mono_ns = now_mono_ns();
    std::lock_guard<std::mutex> lk(g_state.mtx);
    g_state.pose_cb_count++;
    g_state.pose_cb_sdk_ts_s = timestamp;
    g_state.pose_cb_recv_mono_ns = mono_ns;
    if (pose) {
        std::memcpy(g_state.pose_cb_gl, pose, sizeof(g_state.pose_cb_gl));
    }
    g_state.pose_cb_rate.push(mono_ns);
}

void on_vsync_cb(double timestamp) {
    const int64_t mono_ns = now_mono_ns();
    std::lock_guard<std::mutex> lk(g_state.mtx);
    g_state.vsync_count++;
    g_state.vsync_sdk_ts_s = timestamp;
    g_state.vsync_rate.push(mono_ns);
}

std::atomic<int> g_last_state_id{-1};
std::atomic<int> g_last_state_val{-1};

void on_state_cb(int state_id, int value) {
    g_last_state_id.store(state_id);
    g_last_state_val.store(value);
}

void on_imu_cb(float* imu, double timestamp) {
    const int64_t mono_ns = now_mono_ns();
    const int64_t wall_ns = now_wall_ns();
    if (!imu) return;
    std::lock_guard<std::mutex> lk(g_state.mtx);
    g_state.imu_count++;
    ImuRecord rec{};
    rec.seq = g_state.imu_count;
    rec.sdk_ts_s = timestamp;
    rec.recv_mono_ns = mono_ns;
    rec.recv_wall_ns = wall_ns;
    rec.ax = imu[0];
    rec.ay = imu[1];
    rec.az = imu[2];
    rec.gx = imu[3];
    rec.gy = imu[4];
    rec.gz = imu[5];
    g_state.latest_imu = rec;
    g_state.imu_rate.push(mono_ns);
    if (g_state.imu_queue.size() >= SharedState::kMaxImuQueue) {
        g_state.imu_queue.pop_front();
    }
    g_state.imu_queue.push_back(rec);
}

void on_camera_cb(char* left0, char* right0, char* left1, char* right1,
                  double timestamp, int width, int height) {
    const int64_t mono_ns = now_mono_ns();
    const auto* l0 = reinterpret_cast<const uint8_t*>(left0);
    const auto* r0 = reinterpret_cast<const uint8_t*>(right0);
    const auto* l1 = reinterpret_cast<const uint8_t*>(left1);
    const auto* r1 = reinterpret_cast<const uint8_t*>(right1);

    std::lock_guard<std::mutex> lk(g_state.mtx);
    g_state.stereo.seq++;
    g_state.stereo.sdk_ts_s = timestamp;
    g_state.stereo.recv_mono_ns = mono_ns;
    g_state.stereo.width = width;
    g_state.stereo.height = height;
    g_state.stereo.has_l0 = (l0 != nullptr);
    g_state.stereo.has_r0 = (r0 != nullptr);
    g_state.stereo.has_l1 = (l1 != nullptr);
    g_state.stereo.has_r1 = (r1 != nullptr);
    g_state.stereo_rate.push(mono_ns);
    g_state.stereo.hz = g_state.stereo_rate.hz();

    if (width > 0 && height > 0 && (g_state.stereo.seq == 1 || (g_state.stereo.seq % 10 == 0))) {
        g_state.stereo.mean_l0 = sample_mean(l0, width, height);
        g_state.stereo.mean_r0 = sample_mean(r0, width, height);
        g_state.stereo.mean_l1 = sample_mean(l1, width, height);
        g_state.stereo.mean_r1 = sample_mean(r1, width, height);
        g_state.stereo.mad_l0_r0 = sample_mad(l0, r0, width, height);
        g_state.stereo.mad_l0_l1 = sample_mad(l0, l1, width, height);
        g_state.stereo.mad_r0_r1 = sample_mad(r0, r1, width, height);
    }

    if (!g_state.capture_dir.empty() && g_state.capture_saved < g_state.capture_limit &&
        width > 0 && height > 0) {
        const size_t nbytes = static_cast<size_t>(width) * static_cast<size_t>(height);
        StereoCaptureFrame f;
        f.seq = g_state.stereo.seq;
        f.sdk_ts_s = timestamp;
        f.recv_mono_ns = mono_ns;
        f.width = width;
        f.height = height;
        if (l0) f.l0.assign(l0, l0 + nbytes);
        if (r0) f.r0.assign(r0, r0 + nbytes);
        if (l1) f.l1.assign(l1, l1 + nbytes);
        if (r1) f.r1.assign(r1, r1 + nbytes);
        g_state.captured_frames.push_back(std::move(f));
        g_state.capture_saved++;
    }
}

bool write_pgm(const fs::path& path, const std::vector<uint8_t>& buf, int w, int h) {
    if (buf.empty() || w <= 0 || h <= 0) return false;
    std::ofstream out(path, std::ios::binary);
    if (!out.is_open()) return false;
    out << "P5\n" << w << " " << h << "\n255\n";
    out.write(reinterpret_cast<const char*>(buf.data()), static_cast<std::streamsize>(buf.size()));
    return out.good();
}

void flush_stereo_captures(const std::string& dir_str) {
    if (dir_str.empty()) return;
    std::vector<StereoCaptureFrame> frames;
    {
        std::lock_guard<std::mutex> lk(g_state.mtx);
        frames.swap(g_state.captured_frames);
    }
    if (frames.empty()) return;
    fs::path dir(dir_str);
    fs::create_directories(dir);
    std::ofstream meta(dir / "stereo_meta.csv");
    meta << "capture_idx,seq,sdk_ts_s,recv_mono_ns,width,height,has_l0,has_r0,has_l1,has_r1\n";
    for (size_t i = 0; i < frames.size(); ++i) {
        const auto& f = frames[i];
        char idx_buf[32];
        std::snprintf(idx_buf, sizeof(idx_buf), "%03zu", i % 1000);
        std::string pfx = std::string("frame_") + idx_buf;
        if (!f.l0.empty()) write_pgm(dir / (pfx + "_left0.pgm"), f.l0, f.width, f.height);
        if (!f.r0.empty()) write_pgm(dir / (pfx + "_right0.pgm"), f.r0, f.width, f.height);
        if (!f.l1.empty()) write_pgm(dir / (pfx + "_left1.pgm"), f.l1, f.width, f.height);
        if (!f.r1.empty()) write_pgm(dir / (pfx + "_right1.pgm"), f.r1, f.width, f.height);
        meta << i << "," << f.seq << "," << std::fixed << std::setprecision(9) << f.sdk_ts_s << ","
             << f.recv_mono_ns << "," << f.width << "," << f.height << ","
             << (!f.l0.empty() ? 1 : 0) << "," << (!f.r0.empty() ? 1 : 0) << ","
             << (!f.l1.empty() ? 1 : 0) << "," << (!f.r1.empty() ? 1 : 0) << "\n";
    }
}

std::string json_escape(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 4);
    for (char c : s) {
        if (c == '"') out += "\\\"";
        else if (c == '\\') out += "\\\\";
        else if (c == '\n') out += "\\n";
        else if (c == '\r') out += "\\r";
        else out += c;
    }
    return out;
}

class UdpSender {
public:
    ~UdpSender() { close_sock(); }

    bool open_sock(const std::string& host, int port) {
        if (host.empty() || port <= 0) return false;
        fd_ = socket(AF_INET, SOCK_DGRAM, 0);
        if (fd_ < 0) return false;
        std::memset(&addr_, 0, sizeof(addr_));
        addr_.sin_family = AF_INET;
        addr_.sin_port = htons(static_cast<uint16_t>(port));
        if (inet_pton(AF_INET, host.c_str(), &addr_.sin_addr) != 1) {
            close_sock();
            return false;
        }
        enabled_ = true;
        return true;
    }

    void send_line(const std::string& line) {
        if (!enabled_ || fd_ < 0) return;
        std::string payload = line;
        if (payload.empty() || payload.back() != '\n') payload.push_back('\n');
        sendto(fd_, payload.data(), payload.size(), MSG_DONTWAIT,
               reinterpret_cast<const sockaddr*>(&addr_), sizeof(addr_));
    }

    void close_sock() {
        if (fd_ >= 0) {
            close(fd_);
            fd_ = -1;
        }
        enabled_ = false;
    }

    bool enabled() const { return enabled_; }

private:
    int fd_ = -1;
    sockaddr_in addr_{};
    bool enabled_ = false;
};

struct Config {
    std::string mode = "live";  // probe | live | stream
    int pid = -1;
    int dof = 6;
    int rate_hz = 100;
    double predict_s = 0.0;
    double duration_s = 0.0;
    bool plain = false;
    bool recenter_on_start = false;
    bool stdout_stream = false;
    std::string udp_host;
    int udp_port = 0;
    std::string record_csv;
    std::string capture_stereo_dir;
    int capture_stereo_frames = 0;
    int sdk_log_level = 1;  // Error only by default
    bool no_stereo_cb = false;
    bool no_imu_cb = false;
    bool simulate_demo = false;
};

void print_usage(const char* argv0) {
    std::cout
        << "Uso: " << argv0 << " [opciones]\n"
        << "  --probe                       Inicializa Carina, verifica sensores y sale en JSON\n"
        << "  --mode live|stream            Modo monitor en vivo o streaming JSONL\n"
        << "  --pid <hex>                   PID USB (ej. 0x1104). Por defecto autodeteccion\n"
        << "  --dof 6|3                     Modo de seguimiento Carina (defecto: 6)\n"
        << "  --rate-hz <N>                 Frecuencia de polling pose (defecto: 100)\n"
        << "  --predict-s <seg>             Tiempo de prediccion SDK (defecto: 0.0)\n"
        << "  --duration <seg>              Duracion en segundos (0 = hasta Ctrl+C)\n"
        << "  --plain                       Salida sin codigos ANSI\n"
        << "  --recenter-on-start           Recentra origen Carina tras estabilizar\n"
        << "  --stdout-stream               Emite JSONL por stdout en modo stream\n"
        << "  --udp-host <ip> --udp-port <p> Envia JSONL por UDP al bridge ROS 2\n"
        << "  --record-csv <prefijo>        Graba <prefijo>_pose.csv, <prefijo>_imu.csv y resumen\n"
        << "  --capture-stereo-dir <dir>    Guarda capturas PGM de camaras laterales\n"
        << "  --capture-stereo-frames <N>   Numero de frames estereo a guardar (max 30)\n"
        << "  --sdk-log-level <0..3>        Nivel log interno SDK (defecto: 1 Error)\n"
        << "  --no-stereo-cb                Desactiva registro de callback estereo Carina\n"
        << "  --no-imu-cb                   Desactiva registro de callback IMU Carina\n"
        << "  --simulate-demo               Generador offline sintetico (SIN hardware USB)\n";
}

bool parse_args(int argc, char** argv, Config& cfg) {
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        auto need = [&](const char* opt) -> const char* {
            if (i + 1 >= argc) {
                std::cerr << "Falta argumento para " << opt << "\n";
                return nullptr;
            }
            return argv[++i];
        };
        if (arg == "-h" || arg == "--help") {
            print_usage(argv[0]);
            std::exit(0);
        } else if (arg == "--probe") {
            cfg.mode = "probe";
        } else if (arg == "--mode") {
            const char* v = need("--mode");
            if (!v) return false;
            cfg.mode = v;
        } else if (arg == "--pid") {
            const char* v = need("--pid");
            if (!v) return false;
            cfg.pid = static_cast<int>(std::strtol(v, nullptr, 0));
        } else if (arg == "--dof") {
            const char* v = need("--dof");
            if (!v) return false;
            cfg.dof = std::atoi(v);
        } else if (arg == "--rate-hz") {
            const char* v = need("--rate-hz");
            if (!v) return false;
            cfg.rate_hz = std::max(1, std::min(500, std::atoi(v)));
        } else if (arg == "--predict-s") {
            const char* v = need("--predict-s");
            if (!v) return false;
            cfg.predict_s = std::atof(v);
        } else if (arg == "--duration") {
            const char* v = need("--duration");
            if (!v) return false;
            cfg.duration_s = std::atof(v);
        } else if (arg == "--plain") {
            cfg.plain = true;
        } else if (arg == "--recenter-on-start") {
            cfg.recenter_on_start = true;
        } else if (arg == "--stdout-stream") {
            cfg.stdout_stream = true;
        } else if (arg == "--udp-host") {
            const char* v = need("--udp-host");
            if (!v) return false;
            cfg.udp_host = v;
        } else if (arg == "--udp-port") {
            const char* v = need("--udp-port");
            if (!v) return false;
            cfg.udp_port = std::atoi(v);
        } else if (arg == "--record-csv") {
            const char* v = need("--record-csv");
            if (!v) return false;
            cfg.record_csv = v;
        } else if (arg == "--capture-stereo-dir") {
            const char* v = need("--capture-stereo-dir");
            if (!v) return false;
            cfg.capture_stereo_dir = v;
        } else if (arg == "--capture-stereo-frames") {
            const char* v = need("--capture-stereo-frames");
            if (!v) return false;
            cfg.capture_stereo_frames = std::max(0, std::min(30, std::atoi(v)));
        } else if (arg == "--sdk-log-level") {
            const char* v = need("--sdk-log-level");
            if (!v) return false;
            cfg.sdk_log_level = std::max(0, std::min(3, std::atoi(v)));
        } else if (arg == "--no-stereo-cb") {
            cfg.no_stereo_cb = true;
        } else if (arg == "--no-imu-cb") {
            cfg.no_imu_cb = true;
        } else if (arg == "--simulate-demo") {
            cfg.simulate_demo = true;
        } else {
            std::cerr << "Opcion desconocida: " << arg << "\n";
            return false;
        }
    }
    if (cfg.mode == "stream" && cfg.udp_host.empty() && !cfg.stdout_stream) {
        cfg.stdout_stream = true;
    }
    return true;
}

}  // namespace

int run_simulated_demo(const Config& cfg) {
    UdpSender udp;
    if (!cfg.udp_host.empty() && cfg.udp_port > 0) {
        udp.open_sock(cfg.udp_host, cfg.udp_port);
    }
    std::ofstream pose_csv, imu_csv;
    std::string summary_path;
    if (!cfg.record_csv.empty()) {
        fs::path pfx(cfg.record_csv);
        if (pfx.has_parent_path()) fs::create_directories(pfx.parent_path());
        pose_csv.open(cfg.record_csv + "_pose.csv");
        imu_csv.open(cfg.record_csv + "_imu.csv");
        summary_path = cfg.record_csv + "_summary.json";
        pose_csv << "seq,sdk_pose_ts_s,recv_mono_ns,recv_wall_ns,status,rc,"
                 << "gl_x,gl_y,gl_z,gl_qw,gl_qx,gl_qy,gl_qz,"
                 << "ros_x,ros_y,ros_z,ros_qx,ros_qy,ros_qz,ros_qw,"
                 << "yaw_deg,pitch_deg,roll_deg,walking_heading_deg,walking_moving,poll_hz\n";
        imu_csv << "seq,sdk_imu_ts_s,recv_mono_ns,recv_wall_ns,ax,ay,az,gx,gy,gz,accel_norm\n";
    }
    if (cfg.mode == "stream") {
        std::string meta = "{\"type\":\"meta\",\"simulated\":true,\"sdk_version\":\"2.4.3\",\"market_name\":\"SIMULATED\",\"firmware_version\":\"SIMULATED\",\"dof\":6}";
        if (cfg.stdout_stream) std::cout << meta << "\n" << std::flush;
        udp.send_line(meta);
    }

    const int64_t t_start_ns = now_mono_ns();
    const double dur = (cfg.duration_s > 0.0) ? cfg.duration_s : 1.0;
    const int64_t t_end_ns = t_start_ns + static_cast<int64_t>(dur * 1e9);
    const auto period = std::chrono::microseconds(1000000 / cfg.rate_hz);
    uint64_t seq = 0;
    uint64_t imu_seq = 0;
    anda_viture::WalkingHeadingEstimator heading_est(0.12);

    while (!g_stop_requested.load()) {
        const auto loop_start = std::chrono::steady_clock::now();
        const int64_t mono_ns = now_mono_ns();
        const int64_t wall_ns = now_wall_ns();
        if (mono_ns >= t_end_ns) break;
        const double t_s = static_cast<double>(mono_ns - t_start_ns) * 1e-9;
        seq++;
        // Movimiento sintetico suave para pruebas offline de pipeline (SIN hardware).
        const float gx = 0.0f;
        const float gy = 0.0f;
        const float gz = -static_cast<float>(0.3 * t_s);
        const double yaw_rad = 0.1 * std::sin(t_s);
        const float qw = static_cast<float>(std::cos(yaw_rad * 0.5));
        const float qx = 0.0f;
        const float qy = static_cast<float>(std::sin(yaw_rad * 0.5));
        const float qz = 0.0f;

        const auto ros_pos = anda_viture::gl_vec_to_ros(gx, gy, gz);
        const auto ros_q = anda_viture::gl_quat_wxyz_to_ros_xyzw(qw, qx, qy, qz);
        const auto ypr = anda_viture::ros_quat_to_ypr_deg(ros_q);
        heading_est.update(ros_pos.x, ros_pos.y, t_s, true);

        const float ax = 0.0f, ay = 0.0f, az = 9.80665f;
        const float wx = 0.0f, wy = 0.0f, wz = static_cast<float>(0.1 * std::cos(t_s));
        imu_seq++;

        if (pose_csv.is_open()) {
            pose_csv << seq << "," << std::fixed << std::setprecision(9) << t_s << ","
                     << mono_ns << "," << wall_ns << ",0,0,"
                     << std::setprecision(6)
                     << gx << "," << gy << "," << gz << "," << qw << "," << qx << "," << qy << "," << qz << ","
                     << ros_pos.x << "," << ros_pos.y << "," << ros_pos.z << ","
                     << ros_q.x << "," << ros_q.y << "," << ros_q.z << "," << ros_q.w << ","
                     << std::setprecision(3)
                     << ypr.yaw << "," << ypr.pitch << "," << ypr.roll << ","
                     << (heading_est.has_heading() ? heading_est.heading_deg() : 0.0) << ","
                     << (heading_est.is_moving() ? 1 : 0) << "," << static_cast<double>(cfg.rate_hz) << "\n";
            imu_csv << imu_seq << "," << std::fixed << std::setprecision(9) << t_s << ","
                    << mono_ns << "," << wall_ns << ","
                    << std::setprecision(6) << ax << "," << ay << "," << az << ","
                    << wx << "," << wy << "," << wz << ",9.806650\n";
        }
        if (cfg.mode == "stream") {
            std::ostringstream ij, pj;
            ij << std::fixed << std::setprecision(9)
               << "{\"type\":\"imu\",\"simulated\":true,\"seq\":" << imu_seq
               << ",\"sdk_ts_s\":" << t_s << ",\"recv_mono_ns\":" << mono_ns
               << ",\"recv_wall_ns\":" << wall_ns << std::setprecision(6)
               << ",\"accel\":[" << ax << "," << ay << "," << az << "]"
               << ",\"gyro\":[" << wx << "," << wy << "," << wz << "]"
               << ",\"hz\":" << static_cast<double>(cfg.rate_hz) << "}";
            pj << std::fixed << std::setprecision(9)
               << "{\"type\":\"pose\",\"simulated\":true,\"seq\":" << seq
               << ",\"sdk_ts_s\":" << t_s << ",\"recv_mono_ns\":" << mono_ns
               << ",\"recv_wall_ns\":" << wall_ns << ",\"rc\":0,\"status\":0,\"dof\":6"
               << std::setprecision(6)
               << ",\"pos_gl\":[" << gx << "," << gy << "," << gz << "]"
               << ",\"quat_gl_wxyz\":[" << qw << "," << qx << "," << qy << "," << qz << "]"
               << ",\"pos_ros\":[" << ros_pos.x << "," << ros_pos.y << "," << ros_pos.z << "]"
               << ",\"quat_ros_xyzw\":[" << ros_q.x << "," << ros_q.y << "," << ros_q.z << "," << ros_q.w << "]"
               << std::setprecision(3)
               << ",\"ypr_deg\":[" << ypr.yaw << "," << ypr.pitch << "," << ypr.roll << "]"
               << ",\"poll_hz\":" << static_cast<double>(cfg.rate_hz) << ",\"pose_cb_hz\":25.0}";
            if (cfg.stdout_stream) {
                std::cout << ij.str() << "\n" << pj.str() << "\n" << std::flush;
            }
            udp.send_line(ij.str());
            udp.send_line(pj.str());
        }
        std::this_thread::sleep_until(loop_start + period);
    }
    if (!summary_path.empty()) {
        std::ofstream sum(summary_path);
        sum << "{\"simulated\":true,\"pose_poll_count\":" << seq << ",\"imu_csv_written\":" << imu_seq << "}\n";
    }
    return 0;
}

int main(int argc, char** argv) {
    Config cfg;
    if (!parse_args(argc, argv, cfg)) {
        return 2;
    }

    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    if (cfg.simulate_demo) {
        return run_simulated_demo(cfg);
    }

    if (cfg.pid < 0) {
        cfg.pid = autodetect_carina_pid();
    }
    if (cfg.pid < 0) {
        if (cfg.mode == "probe") {
            std::cout << "{\"initialized\":false,\"error\":\"No se detecto dispositivo Carina (35ca:1104/1101)\"}\n";
        } else {
            std::cerr << "[viture_carina_bridge] ERROR: No se detecto 35ca:1104 ni 35ca:1101 en USB.\n";
        }
        return 1;
    }

    if (!cfg.capture_stereo_dir.empty()) {
        std::lock_guard<std::mutex> lk(g_state.mtx);
        g_state.capture_dir = cfg.capture_stereo_dir;
        g_state.capture_limit = (cfg.capture_stereo_frames > 0) ? cfg.capture_stereo_frames : 3;
    }

    xr_device_provider_set_log_level(cfg.sdk_log_level);

    const char* sdk_ver = GetVersionString();
    std::string sdk_version = sdk_ver ? sdk_ver : VITURE_VERSION_STRING;

    char market_buf[128] = {};
    int market_len = static_cast<int>(sizeof(market_buf));
    if (xr_device_provider_get_market_name(cfg.pid, market_buf, &market_len) != VITURE_GLASSES_SUCCESS) {
        std::snprintf(market_buf, sizeof(market_buf), "unknown");
    }

    XRDeviceProviderHandle handle = xr_device_provider_create(cfg.pid);
    if (!handle) {
        std::cerr << "[viture_carina_bridge] ERROR: xr_device_provider_create fallo.\n";
        return 1;
    }

    const int dev_type = xr_device_provider_get_device_type(handle);
    if (dev_type != XR_DEVICE_TYPE_VITURE_CARINA) {
        std::cerr << "[viture_carina_bridge] ERROR: Tipo de dispositivo " << dev_type
                  << " no es Carina (" << XR_DEVICE_TYPE_VITURE_CARINA << ").\n";
        xr_device_provider_destroy(handle);
        return 1;
    }

    int rc = xr_device_provider_set_dof_type_carina(handle, (cfg.dof == 6) ? 1 : 0);
    if (rc != VITURE_GLASSES_SUCCESS) {
        std::cerr << "[viture_carina_bridge] ERROR: set_dof_type_carina fallo (" << rc << ").\n";
        xr_device_provider_destroy(handle);
        return 1;
    }

    fs::path cache_dir = fs::temp_directory_path() / "viture_carina_cache";
    fs::create_directories(cache_dir);
    rc = xr_device_provider_initialize(handle, nullptr, cache_dir.c_str());
    if (rc != VITURE_GLASSES_SUCCESS) {
        if (cfg.mode == "probe") {
            std::cout << "{\"initialized\":false,\"rc\":" << rc << ",\"sdk_version\":\""
                      << json_escape(sdk_version) << "\"}\n";
        } else {
            std::cerr << "[viture_carina_bridge] ERROR: initialize fallo (" << rc << ").\n";
        }
        xr_device_provider_destroy(handle);
        return 1;
    }

    char fw_buf[256] = {};
    int fw_len = static_cast<int>(sizeof(fw_buf));
    int fw_rc = xr_device_provider_get_glasses_version(handle, fw_buf, &fw_len);
    std::string fw_version = (fw_rc == VITURE_GLASSES_SUCCESS && fw_buf[0] != '\0') ? fw_buf : "unavailable";

    xr_device_provider_register_state_callback(handle, on_state_cb);

    rc = xr_device_provider_register_callbacks_carina(
        handle,
        on_pose_cb,
        on_vsync_cb,
        cfg.no_imu_cb ? nullptr : on_imu_cb,
        cfg.no_stereo_cb ? nullptr : on_camera_cb);
    if (rc != VITURE_GLASSES_SUCCESS) {
        std::cerr << "[viture_carina_bridge] ERROR: register_callbacks_carina fallo (" << rc << ").\n";
        xr_device_provider_shutdown(handle);
        xr_device_provider_destroy(handle);
        return 1;
    }

    rc = xr_device_provider_start(handle);
    if (rc != VITURE_GLASSES_SUCCESS) {
        std::cerr << "[viture_carina_bridge] ERROR: xr_device_provider_start fallo (" << rc << ").\n";
        xr_device_provider_shutdown(handle);
        xr_device_provider_destroy(handle);
        return 1;
    }

    // Modo --probe: recolecta 1.5 s para validar 6DoF, IMU y camaras laterales.
    if (cfg.mode == "probe") {
        int stable_count = 0;
        int unstable_count = 0;
        int err_count = 0;
        float last_pose[7] = {};
        int last_status = -1;
        bool pose_received = false;

        const int64_t t_end = now_mono_ns() + 1500000000LL;
        while (!g_stop_requested.load() && now_mono_ns() < t_end) {
            float p[7] = {};
            int st = -1;
            int prc = xr_device_provider_get_gl_pose_carina(handle, p, cfg.predict_s, &st);
            if (prc == VITURE_GLASSES_SUCCESS) {
                pose_received = true;
                std::memcpy(last_pose, p, sizeof(last_pose));
                last_status = st;
                if (st == 0) stable_count++;
                else unstable_count++;
            } else {
                err_count++;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }

        SharedState snap_copy;
        ImuRecord imu{};
        double imu_hz = 0.0, pose_cb_hz = 0.0, vsync_hz = 0.0;
        StereoStats st_stats{};
        uint64_t imu_cnt = 0, pose_cb_cnt = 0, vsync_cnt = 0;
        {
            std::lock_guard<std::mutex> lk(g_state.mtx);
            imu = g_state.latest_imu;
            imu_cnt = g_state.imu_count;
            imu_hz = g_state.imu_rate.hz();
            pose_cb_cnt = g_state.pose_cb_count;
            pose_cb_hz = g_state.pose_cb_rate.hz();
            vsync_cnt = g_state.vsync_count;
            vsync_hz = g_state.vsync_rate.hz();
            st_stats = g_state.stereo;
        }
        const double accel_norm = std::sqrt(imu.ax * imu.ax + imu.ay * imu.ay + imu.az * imu.az);

        std::cout << std::fixed << std::setprecision(4)
                  << "{"
                  << "\"initialized\":true,"
                  << "\"pid\":\"0x" << std::hex << cfg.pid << std::dec << "\","
                  << "\"device_type\":" << dev_type << ","
                  << "\"dof\":" << cfg.dof << ","
                  << "\"sdk_version\":\"" << json_escape(sdk_version) << "\","
                  << "\"market_name\":\"" << json_escape(market_buf) << "\","
                  << "\"firmware_version\":\"" << json_escape(fw_version) << "\","
                  << "\"pose_received\":" << (pose_received ? "true" : "false") << ","
                  << "\"pose_last_status\":" << last_status << ","
                  << "\"pose_stable_samples\":" << stable_count << ","
                  << "\"pose_unstable_samples\":" << unstable_count << ","
                  << "\"pose_errors\":" << err_count << ","
                  << "\"pose_gl\":[" << last_pose[0] << "," << last_pose[1] << "," << last_pose[2] << ","
                  << last_pose[3] << "," << last_pose[4] << "," << last_pose[5] << "," << last_pose[6] << "],"
                  << "\"pose_cb_count\":" << pose_cb_cnt << ","
                  << "\"pose_cb_hz\":" << pose_cb_hz << ","
                  << "\"vsync_count\":" << vsync_cnt << ","
                  << "\"vsync_hz\":" << vsync_hz << ","
                  << "\"imu_count\":" << imu_cnt << ","
                  << "\"imu_hz\":" << imu_hz << ","
                  << "\"imu_latest\":[" << imu.ax << "," << imu.ay << "," << imu.az << ","
                  << imu.gx << "," << imu.gy << "," << imu.gz << "],"
                  << "\"imu_accel_norm\":" << accel_norm << ","
                  << "\"stereo_count\":" << st_stats.seq << ","
                  << "\"stereo_hz\":" << st_stats.hz << ","
                  << "\"stereo_width\":" << st_stats.width << ","
                  << "\"stereo_height\":" << st_stats.height << ","
                  << "\"stereo_buffers\":{\"left0\":" << (st_stats.has_l0 ? "true" : "false")
                  << ",\"right0\":" << (st_stats.has_r0 ? "true" : "false")
                  << ",\"left1\":" << (st_stats.has_l1 ? "true" : "false")
                  << ",\"right1\":" << (st_stats.has_r1 ? "true" : "false") << "},"
                  << "\"stereo_mad\":{\"l0_r0\":" << st_stats.mad_l0_r0
                  << ",\"l0_l1\":" << st_stats.mad_l0_l1
                  << ",\"r0_r1\":" << st_stats.mad_r0_r1 << "}"
                  << "}\n";

        xr_device_provider_stop(handle);
        xr_device_provider_shutdown(handle);
        xr_device_provider_destroy(handle);
        flush_stereo_captures(cfg.capture_stereo_dir);
        return pose_received ? 0 : 1;
    }

    UdpSender udp;
    if (!cfg.udp_host.empty() && cfg.udp_port > 0) {
        if (!udp.open_sock(cfg.udp_host, cfg.udp_port)) {
            std::cerr << "[viture_carina_bridge] ADVERTENCIA: no se pudo abrir UDP "
                      << cfg.udp_host << ":" << cfg.udp_port << "\n";
        }
    }

    std::ofstream pose_csv, imu_csv;
    std::string summary_path;
    if (!cfg.record_csv.empty()) {
        fs::path pfx(cfg.record_csv);
        if (pfx.has_parent_path()) fs::create_directories(pfx.parent_path());
        pose_csv.open(cfg.record_csv + "_pose.csv");
        imu_csv.open(cfg.record_csv + "_imu.csv");
        summary_path = cfg.record_csv + "_summary.json";
        pose_csv << "seq,sdk_pose_ts_s,recv_mono_ns,recv_wall_ns,status,rc,"
                 << "gl_x,gl_y,gl_z,gl_qw,gl_qx,gl_qy,gl_qz,"
                 << "ros_x,ros_y,ros_z,ros_qx,ros_qy,ros_qz,ros_qw,"
                 << "yaw_deg,pitch_deg,roll_deg,walking_heading_deg,walking_moving,poll_hz\n";
        imu_csv << "seq,sdk_imu_ts_s,recv_mono_ns,recv_wall_ns,ax,ay,az,gx,gy,gz,accel_norm\n";
    }

    if (cfg.mode == "stream") {
        std::ostringstream meta;
        meta << "{\"type\":\"meta\",\"sdk_version\":\"" << json_escape(sdk_version)
             << "\",\"market_name\":\"" << json_escape(market_buf)
             << "\",\"firmware_version\":\"" << json_escape(fw_version)
             << "\",\"pid\":\"0x" << std::hex << cfg.pid << std::dec
             << "\",\"dof\":" << cfg.dof << "}";
        if (cfg.stdout_stream) std::cout << meta.str() << "\n" << std::flush;
        udp.send_line(meta.str());
    }

    if (cfg.recenter_on_start) {
        std::this_thread::sleep_for(std::chrono::milliseconds(400));
        float p0[7] = {};
        int st0 = -1;
        if (xr_device_provider_get_gl_pose_carina(handle, p0, 0.0, &st0) == VITURE_GLASSES_SUCCESS) {
            xr_device_provider_reset_origin_carina(handle, p0);
        }
    }

    const int64_t t_start_ns = now_mono_ns();
    const int64_t t_end_ns = (cfg.duration_s > 0.0)
        ? (t_start_ns + static_cast<int64_t>(cfg.duration_s * 1e9))
        : 0;
    const auto period = std::chrono::microseconds(1000000 / cfg.rate_hz);

    RateTracker poll_rate;
    anda_viture::WalkingHeadingEstimator heading_est(0.12);

    uint64_t poll_seq = 0;
    uint64_t stable_poses = 0;
    uint64_t unstable_poses = 0;
    uint64_t error_poses = 0;
    uint64_t imu_written = 0;
    int64_t last_print_ns = 0;
    int64_t last_stereo_emit_ns = 0;

    while (!g_stop_requested.load()) {
        const auto loop_start = std::chrono::steady_clock::now();
        const int64_t mono_ns = now_mono_ns();
        const int64_t wall_ns = now_wall_ns();
        if (t_end_ns > 0 && mono_ns >= t_end_ns) break;

        float gl_pose[7] = {};
        int status = -1;
        int prc = xr_device_provider_get_gl_pose_carina(handle, gl_pose, cfg.predict_s, &status);
        poll_seq++;
        poll_rate.push(mono_ns);

        if (prc == VITURE_GLASSES_SUCCESS) {
            if (status == 0) stable_poses++;
            else unstable_poses++;
        } else {
            error_poses++;
        }

        const auto ros_pos = anda_viture::gl_vec_to_ros(gl_pose[0], gl_pose[1], gl_pose[2]);
        const auto ros_q = anda_viture::gl_quat_wxyz_to_ros_xyzw(
            gl_pose[3], gl_pose[4], gl_pose[5], gl_pose[6]);
        const auto ypr = anda_viture::ros_quat_to_ypr_deg(ros_q);
        const bool valid_6dof = (prc == VITURE_GLASSES_SUCCESS && status == 0 && cfg.dof == 6);
        heading_est.update(ros_pos.x, ros_pos.y, static_cast<double>(mono_ns - t_start_ns) * 1e-9, valid_6dof);

        // Snapshot callbacks and drain queued IMU records
        std::vector<ImuRecord> imu_batch;
        ImuRecord latest_imu{};
        double pose_cb_sdk_ts = 0.0;
        double pose_cb_hz = 0.0, imu_hz = 0.0, vsync_hz = 0.0;
        StereoStats st_stats{};
        {
            std::lock_guard<std::mutex> lk(g_state.mtx);
            pose_cb_sdk_ts = g_state.pose_cb_sdk_ts_s;
            pose_cb_hz = g_state.pose_cb_rate.hz();
            imu_hz = g_state.imu_rate.hz();
            vsync_hz = g_state.vsync_rate.hz();
            latest_imu = g_state.latest_imu;
            st_stats = g_state.stereo;
            while (!g_state.imu_queue.empty()) {
                imu_batch.push_back(g_state.imu_queue.front());
                g_state.imu_queue.pop_front();
            }
        }

        const double poll_hz = poll_rate.hz();

        if (pose_csv.is_open()) {
            pose_csv << poll_seq << "," << std::fixed << std::setprecision(9) << pose_cb_sdk_ts << ","
                     << mono_ns << "," << wall_ns << "," << status << "," << prc << ","
                     << std::setprecision(6)
                     << gl_pose[0] << "," << gl_pose[1] << "," << gl_pose[2] << ","
                     << gl_pose[3] << "," << gl_pose[4] << "," << gl_pose[5] << "," << gl_pose[6] << ","
                     << ros_pos.x << "," << ros_pos.y << "," << ros_pos.z << ","
                     << ros_q.x << "," << ros_q.y << "," << ros_q.z << "," << ros_q.w << ","
                     << std::setprecision(3)
                     << ypr.yaw << "," << ypr.pitch << "," << ypr.roll << ","
                     << (heading_est.has_heading() ? heading_est.heading_deg() : 0.0) << ","
                     << (heading_est.is_moving() ? 1 : 0) << ","
                     << std::setprecision(2) << poll_hz << "\n";

            for (const auto& im : imu_batch) {
                const double anorm = std::sqrt(im.ax * im.ax + im.ay * im.ay + im.az * im.az);
                imu_csv << im.seq << "," << std::fixed << std::setprecision(9) << im.sdk_ts_s << ","
                        << im.recv_mono_ns << "," << im.recv_wall_ns << ","
                        << std::setprecision(6)
                        << im.ax << "," << im.ay << "," << im.az << ","
                        << im.gx << "," << im.gy << "," << im.gz << ","
                        << anorm << "\n";
                imu_written++;
            }
        }

        if (cfg.mode == "stream") {
            for (const auto& im : imu_batch) {
                std::ostringstream sj;
                sj << std::fixed << std::setprecision(9)
                   << "{\"type\":\"imu\",\"seq\":" << im.seq
                   << ",\"sdk_ts_s\":" << im.sdk_ts_s
                   << ",\"recv_mono_ns\":" << im.recv_mono_ns
                   << ",\"recv_wall_ns\":" << im.recv_wall_ns
                   << std::setprecision(6)
                   << ",\"accel\":[" << im.ax << "," << im.ay << "," << im.az << "]"
                   << ",\"gyro\":[" << im.gx << "," << im.gy << "," << im.gz << "]"
                   << ",\"hz\":" << std::setprecision(2) << imu_hz << "}";
                if (cfg.stdout_stream) std::cout << sj.str() << "\n";
                udp.send_line(sj.str());
            }

            std::ostringstream pj;
            pj << std::fixed << std::setprecision(9)
               << "{\"type\":\"pose\",\"seq\":" << poll_seq
               << ",\"sdk_ts_s\":" << pose_cb_sdk_ts
               << ",\"recv_mono_ns\":" << mono_ns
               << ",\"recv_wall_ns\":" << wall_ns
               << ",\"rc\":" << prc
               << ",\"status\":" << status
               << ",\"dof\":" << cfg.dof
               << std::setprecision(6)
               << ",\"pos_gl\":[" << gl_pose[0] << "," << gl_pose[1] << "," << gl_pose[2] << "]"
               << ",\"quat_gl_wxyz\":[" << gl_pose[3] << "," << gl_pose[4] << "," << gl_pose[5] << "," << gl_pose[6] << "]"
               << ",\"pos_ros\":[" << ros_pos.x << "," << ros_pos.y << "," << ros_pos.z << "]"
               << ",\"quat_ros_xyzw\":[" << ros_q.x << "," << ros_q.y << "," << ros_q.z << "," << ros_q.w << "]"
               << std::setprecision(3)
               << ",\"ypr_deg\":[" << ypr.yaw << "," << ypr.pitch << "," << ypr.roll << "]"
               << ",\"poll_hz\":" << std::setprecision(2) << poll_hz
               << ",\"pose_cb_hz\":" << pose_cb_hz << "}";
            if (cfg.stdout_stream) std::cout << pj.str() << "\n";
            udp.send_line(pj.str());

            if ((mono_ns - last_stereo_emit_ns) >= 500000000LL) {
                last_stereo_emit_ns = mono_ns;
                std::ostringstream stj;
                stj << std::fixed << std::setprecision(9)
                    << "{\"type\":\"status\",\"recv_mono_ns\":" << mono_ns
                    << ",\"connected\":true,\"sdk_version\":\"" << json_escape(sdk_version)
                    << "\",\"firmware_version\":\"" << json_escape(fw_version)
                    << "\",\"stereo_seq\":" << st_stats.seq
                    << ",\"stereo_w\":" << st_stats.width
                    << ",\"stereo_h\":" << st_stats.height
                    << ",\"stereo_hz\":" << std::setprecision(2) << st_stats.hz
                    << ",\"imu_hz\":" << imu_hz
                    << ",\"vsync_hz\":" << vsync_hz
                    << ",\"poll_hz\":" << poll_hz << "}";
                if (cfg.stdout_stream) std::cout << stj.str() << "\n" << std::flush;
                udp.send_line(stj.str());
            }
        } else if (cfg.mode == "live") {
            const int64_t print_interval_ns = cfg.plain ? 250000000LL : 100000000LL;
            if ((mono_ns - last_print_ns) >= print_interval_ns) {
                last_print_ns = mono_ns;
                const double elapsed_s = static_cast<double>(mono_ns - t_start_ns) * 1e-9;
                const double anorm = std::sqrt(
                    latest_imu.ax * latest_imu.ax + latest_imu.ay * latest_imu.ay + latest_imu.az * latest_imu.az);

                if (!cfg.plain) {
                    std::cout << "\033[2J\033[H";
                }
                std::cout << std::fixed << std::setprecision(3)
                          << "=== ANDA VITURE Luma Ultra (Carina " << cfg.dof << "DoF) | t=" << elapsed_s << "s ===\n"
                          << "Conexion : CONECTADO (" << market_buf << ", PID 0x" << std::hex << cfg.pid << std::dec
                          << ") | SDK " << sdk_version << " | FW " << fw_version << "\n"
                          << "Validez  : status=" << status << (status == 0 ? " (ESTABLE)" : " (INESTABLE)")
                          << " | rc=" << prc << " | errores=" << error_poses << "\n"
                          << "Pose GL  : X=" << std::setw(7) << gl_pose[0] << " Y=" << std::setw(7) << gl_pose[1]
                          << " Z=" << std::setw(7) << gl_pose[2]
                          << " m | q(wxyz)=[" << gl_pose[3] << ", " << gl_pose[4] << ", " << gl_pose[5] << ", " << gl_pose[6] << "]\n"
                          << "Pose ROS : X=" << std::setw(7) << ros_pos.x << " Y=" << std::setw(7) << ros_pos.y
                          << " Z=" << std::setw(7) << ros_pos.z
                          << " m | q(xyzw)=[" << ros_q.x << ", " << ros_q.y << ", " << ros_q.z << ", " << ros_q.w << "]\n"
                          << std::setprecision(2)
                          << "Cabeza   : Yaw=" << std::setw(7) << ypr.yaw << " deg | Pitch=" << std::setw(7) << ypr.pitch
                          << " deg | Roll=" << std::setw(7) << ypr.roll << " deg\n"
                          << "Marcha   : " << (heading_est.has_heading()
                              ? (std::to_string(heading_est.heading_deg()).substr(0, 6) + " deg (" +
                                 (heading_est.is_moving() ? "EN MARCHA" : "ESTACIONARIO") + ")")
                              : "ESTACIONARIO (sin desplazamiento >= 0.12 m)") << "\n"
                          << std::setprecision(4)
                          << "IMU Accel: [" << latest_imu.ax << ", " << latest_imu.ay << ", " << latest_imu.az
                          << "] | |a|=" << anorm << "\n"
                          << "IMU Gyro : [" << latest_imu.gx << ", " << latest_imu.gy << ", " << latest_imu.gz << "]\n"
                          << std::setprecision(1)
                          << "Frecuencias: poll=" << poll_hz << " Hz | pose_cb=" << pose_cb_hz
                          << " Hz | imu=" << imu_hz << " Hz | stereo=" << st_stats.hz
                          << " Hz | vsync=" << vsync_hz << " Hz\n"
                          << "Timestamps : pose_sdk=" << std::setprecision(6) << pose_cb_sdk_ts
                          << " s | imu_sdk=" << latest_imu.sdk_ts_s
                          << " s | rx_mono=" << mono_ns << " ns\n"
                          << "Estereo    : " << st_stats.width << "x" << st_stats.height
                          << " | buffers[l0=" << st_stats.has_l0 << " r0=" << st_stats.has_r0
                          << " l1=" << st_stats.has_l1 << " r1=" << st_stats.has_r1 << "]"
                          << " | frames=" << st_stats.seq << "\n"
                          << "(Ctrl+C para detener"
                          << (!cfg.record_csv.empty() ? (", grabando en " + cfg.record_csv + "_*.csv") : "")
                          << ")\n" << std::flush;
            }
        }

        std::this_thread::sleep_until(loop_start + period);
    }

    xr_device_provider_stop(handle);
    xr_device_provider_shutdown(handle);
    xr_device_provider_destroy(handle);

    flush_stereo_captures(cfg.capture_stereo_dir);

    if (!summary_path.empty()) {
        std::lock_guard<std::mutex> lk(g_state.mtx);
        std::ofstream sum(summary_path);
        const double elapsed_s = static_cast<double>(now_mono_ns() - t_start_ns) * 1e-9;
        sum << std::fixed << std::setprecision(4)
            << "{\n"
            << "  \"duration_s\": " << elapsed_s << ",\n"
            << "  \"sdk_version\": \"" << json_escape(sdk_version) << "\",\n"
            << "  \"market_name\": \"" << json_escape(market_buf) << "\",\n"
            << "  \"firmware_version\": \"" << json_escape(fw_version) << "\",\n"
            << "  \"dof\": " << cfg.dof << ",\n"
            << "  \"pose_poll_count\": " << poll_seq << ",\n"
            << "  \"pose_stable_count\": " << stable_poses << ",\n"
            << "  \"pose_unstable_count\": " << unstable_poses << ",\n"
            << "  \"pose_error_count\": " << error_poses << ",\n"
            << "  \"imu_callback_count\": " << g_state.imu_count << ",\n"
            << "  \"imu_csv_written\": " << imu_written << ",\n"
            << "  \"stereo_callback_count\": " << g_state.stereo.seq << ",\n"
            << "  \"stereo_width\": " << g_state.stereo.width << ",\n"
            << "  \"stereo_height\": " << g_state.stereo.height << ",\n"
            << "  \"stereo_captures_saved\": " << g_state.capture_saved << "\n"
            << "}\n";
    }

    return 0;
}
