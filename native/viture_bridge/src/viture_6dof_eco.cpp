// Herramienta minima ANDA ECO para lectura exclusiva de pose 6DoF (o 3DoF) en Carina.
// NO abre la camara RGB UVC, NO registra callbacks de IMU/VSync/camaras laterales,
// y aplica controles ECO opcionales de bajo consumo sobre las gafas.

#include "carina_math.hpp"

#include <dirent.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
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

std::string read_text_file(const fs::path& path) {
    std::ifstream f(path);
    if (!f.is_open()) return "";
    std::string s;
    std::getline(f, s);
    return s;
}

bool read_hex_file(const fs::path& path, int* out) {
    std::string s = read_text_file(path);
    if (s.empty()) return false;
    char* end = nullptr;
    long v = std::strtol(s.c_str(), &end, 16);
    if (end == s.c_str()) return false;
    *out = static_cast<int>(v);
    return true;
}

struct UsbDeviceInfo {
    bool found = false;
    int pid = -1;
    std::string sysfs_id;
    std::string pci_controller = "unknown";
    std::string speed_mbps = "unknown";
    std::string bus_dev = "unknown";
};

std::string extract_pci_controller(const fs::path& sysfs_dev) {
    std::error_code ec;
    fs::path resolved = fs::canonical(sysfs_dev, ec);
    if (ec) return "unknown";
    std::string last_pci = "unknown";
    for (const auto& part : resolved) {
        std::string s = part.string();
        if (s.size() == 12 && s[4] == ':' && s[7] == ':' && s[10] == '.') {
            last_pci = s;
        }
    }
    return last_pci;
}

UsbDeviceInfo find_carina_usb(int requested_pid) {
    UsbDeviceInfo best;
    DIR* dir = opendir("/sys/bus/usb/devices");
    if (!dir) return best;

    struct dirent* ent = nullptr;
    while ((ent = readdir(dir)) != nullptr) {
        if (ent->d_name[0] == '.' || std::strchr(ent->d_name, ':') != nullptr) continue;
        fs::path base = fs::path("/sys/bus/usb/devices") / ent->d_name;
        int vid = 0, pid = 0;
        if (!read_hex_file(base / "idVendor", &vid) || vid != 0x35CA) continue;
        if (!read_hex_file(base / "idProduct", &pid)) continue;
        bool match = (requested_pid > 0) ? (pid == requested_pid) : (pid == 0x1104 || pid == 0x1101);
        if (!match) continue;

        UsbDeviceInfo info;
        info.found = true;
        info.pid = pid;
        info.sysfs_id = ent->d_name;
        info.pci_controller = extract_pci_controller(base);
        std::string spd = read_text_file(base / "speed");
        if (!spd.empty()) info.speed_mbps = spd + " Mbps";
        std::string bus = read_text_file(base / "busnum");
        std::string dev = read_text_file(base / "devnum");
        if (!bus.empty() && !dev.empty()) {
            info.bus_dev = "bus " + bus + " dev " + dev;
        }

        if (!best.found || pid == 0x1104) {
            best = info;
            if (pid == 0x1104) break;
        }
    }
    closedir(dir);
    return best;
}

bool usb_device_still_present(const std::string& sysfs_id) {
    if (sysfs_id.empty()) return false;
    std::error_code ec;
    return fs::exists(fs::path("/sys/bus/usb/devices") / sysfs_id / "idProduct", ec);
}

struct EcoConfig {
    int dof = 6;
    int rate_hz = 30;
    double duration_s = 15.0;
    int max_errors = 5;
    int pid = -1;
    double predict_s = 0.0;
    bool eco_enabled = true;
    int brightness = 0;
    bool eco_duty_cycle = false;
    bool set_60hz = false;
    bool recenter_on_start = false;
    std::string record_csv;
    int sdk_log_level = 1;
    bool simulate_demo = false;
};

void print_usage(const char* argv0) {
    std::cout
        << "Uso: " << argv0 << " [opciones]\n"
        << "Herramienta minima ANDA ECO: lee exclusivamente pose 6DoF/3DoF sin camaras ni callbacks extra.\n\n"
        << "  --dof 6|3                   Modo Carina (defecto: 6)\n"
        << "  --rate-hz <5..100>          Frecuencia de polling (defecto: 30 Hz)\n"
        << "  --duration <seg>            Duracion supervisada en segundos (defecto: 15, 0 = hasta Ctrl+C)\n"
        << "  --max-errors <N>            Detiene tras N errores consecutivos del SDK (defecto: 5)\n"
        << "  --pid <hex>                 PID USB (defecto: autodeteccion 0x1104/0x1101)\n"
        << "  --eco / --no-eco            Activa/desactiva ajustes ECO brillo=0, vol=0, film=0 (defecto: --eco)\n"
        << "  --brightness <0..8>         Nivel de brillo en modo ECO (defecto: 0)\n"
        << "  --eco-duty-cycle            Aplica duty cycle bajo (30%) via SDK\n"
        << "  --set-60hz                  Fuerza modo pantalla 1920x1080@60Hz via SDK (opt-in)\n"
        << "  --recenter-on-start         Recentra origen Carina tras estabilizar\n"
        << "  --record-csv <ruta.csv>     Graba CSV compatible con scripts/viture-analyze-csv.py\n"
        << "  --sdk-log-level <0..3>      Nivel log SDK (defecto: 1 Error)\n"
        << "  --simulate-demo             Generador offline sintetico (SIN hardware USB)\n";
}

bool parse_args(int argc, char** argv, EcoConfig& cfg) {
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
        } else if (arg == "--dof") {
            const char* v = need("--dof");
            if (!v) return false;
            cfg.dof = std::atoi(v);
        } else if (arg == "--rate-hz") {
            const char* v = need("--rate-hz");
            if (!v) return false;
            cfg.rate_hz = std::max(5, std::min(100, std::atoi(v)));
        } else if (arg == "--duration") {
            const char* v = need("--duration");
            if (!v) return false;
            cfg.duration_s = std::atof(v);
        } else if (arg == "--max-errors") {
            const char* v = need("--max-errors");
            if (!v) return false;
            cfg.max_errors = std::max(1, std::atoi(v));
        } else if (arg == "--pid") {
            const char* v = need("--pid");
            if (!v) return false;
            cfg.pid = static_cast<int>(std::strtol(v, nullptr, 0));
        } else if (arg == "--eco") {
            cfg.eco_enabled = true;
        } else if (arg == "--no-eco") {
            cfg.eco_enabled = false;
        } else if (arg == "--brightness") {
            const char* v = need("--brightness");
            if (!v) return false;
            cfg.brightness = std::max(0, std::min(8, std::atoi(v)));
        } else if (arg == "--eco-duty-cycle") {
            cfg.eco_duty_cycle = true;
        } else if (arg == "--set-60hz") {
            cfg.set_60hz = true;
        } else if (arg == "--recenter-on-start") {
            cfg.recenter_on_start = true;
        } else if (arg == "--record-csv") {
            const char* v = need("--record-csv");
            if (!v) return false;
            cfg.record_csv = v;
        } else if (arg == "--sdk-log-level") {
            const char* v = need("--sdk-log-level");
            if (!v) return false;
            cfg.sdk_log_level = std::max(0, std::min(3, std::atoi(v)));
        } else if (arg == "--simulate-demo") {
            cfg.simulate_demo = true;
        } else {
            std::cerr << "Opcion desconocida: " << arg << "\n";
            return false;
        }
    }
    return true;
}

void apply_eco_controls(XRDeviceProviderHandle handle, const EcoConfig& cfg) {
    const int cur_bright = xr_device_provider_get_brightness_level(handle);
    const int cur_vol = xr_device_provider_get_volume_level(handle);
    const int cur_mode = xr_device_provider_get_display_mode(handle);
    const int cur_duty = xr_device_provider_get_duty_cycle(handle);
    float cur_film = -1.0f;
    const int film_get_rc = xr_device_provider_get_film_mode(handle, &cur_film);

    std::cout << "[ECO] Estado previo: brightness=" << cur_bright
              << " volume=" << cur_vol
              << " display_mode=0x" << std::hex << std::max(0, cur_mode) << std::dec
              << " duty=" << cur_duty
              << " film=" << (film_get_rc == VITURE_GLASSES_SUCCESS ? std::to_string(cur_film) : "err")
              << "\n";

    if (!cfg.eco_enabled) {
        std::cout << "[ECO] Modo ECO desactivado (--no-eco); sin cambios en controles.\n";
        return;
    }

    const int b_rc = xr_device_provider_set_brightness_level(handle, cfg.brightness);
    const int v_rc = xr_device_provider_set_volume_level(handle, 0);
    const int f_rc = xr_device_provider_set_film_mode(handle, 0.0f);
    std::cout << "[ECO] Aplicado SDK: brightness=" << cfg.brightness << " (rc=" << b_rc << ")"
              << " | volume=0 (rc=" << v_rc << ")"
              << " | film=0.0 (rc=" << f_rc << ")\n";

    if (cfg.eco_duty_cycle) {
        const int d_rc = xr_device_provider_set_duty_cycle(handle, VITURE_DUTY_CYCLE_L);
        std::cout << "[ECO] Duty cycle=" << VITURE_DUTY_CYCLE_L << "% (rc=" << d_rc << ")\n";
    }
    if (cfg.set_60hz) {
        const int m_rc = xr_device_provider_set_display_mode(handle, VITURE_DISPLAY_MODE_1920_1080_60HZ);
        std::cout << "[ECO] Display mode=1920x1080@60Hz (rc=" << m_rc << ")\n";
    } else {
        std::cout << "[ECO] Display mode conservado (usa --set-60hz si quieres forzar 1080p@60Hz).\n";
    }
}

struct SessionStats {
    uint64_t total_polls = 0;
    uint64_t stable_samples = 0;
    uint64_t unstable_samples = 0;
    uint64_t error_samples = 0;
    double min_x = std::numeric_limits<double>::infinity();
    double max_x = -std::numeric_limits<double>::infinity();
    double min_y = std::numeric_limits<double>::infinity();
    double max_y = -std::numeric_limits<double>::infinity();
    double min_z = std::numeric_limits<double>::infinity();
    double max_z = -std::numeric_limits<double>::infinity();
    double min_yaw = std::numeric_limits<double>::infinity();
    double max_yaw = -std::numeric_limits<double>::infinity();

    void record_sample(const anda_viture::Vec3& p, const anda_viture::EulerDeg& ypr) {
        min_x = std::min(min_x, p.x); max_x = std::max(max_x, p.x);
        min_y = std::min(min_y, p.y); max_y = std::max(max_y, p.y);
        min_z = std::min(min_z, p.z); max_z = std::max(max_z, p.z);
        min_yaw = std::min(min_yaw, ypr.yaw); max_yaw = std::max(max_yaw, ypr.yaw);
    }
};

void open_csv_if_requested(const std::string& path_str, std::ofstream& csv) {
    if (path_str.empty()) return;
    fs::path p(path_str);
    if (p.has_parent_path()) fs::create_directories(p.parent_path());
    csv.open(p);
    csv << "seq,sdk_pose_ts_s,recv_mono_ns,recv_wall_ns,status,rc,"
        << "gl_x,gl_y,gl_z,gl_qw,gl_qx,gl_qy,gl_qz,"
        << "ros_x,ros_y,ros_z,ros_qx,ros_qy,ros_qz,ros_qw,"
        << "yaw_deg,pitch_deg,roll_deg,walking_heading_deg,walking_moving,poll_hz\n";
}

void write_csv_row(std::ofstream& csv, uint64_t seq, int64_t mono_ns, int64_t wall_ns,
                   int status, int rc, const float gl_pose[7],
                   const anda_viture::Vec3& ros_pos, const anda_viture::QuatXYZW& ros_q,
                   const anda_viture::EulerDeg& ypr, double poll_hz) {
    if (!csv.is_open()) return;
    csv << seq << ",0.000000000," << mono_ns << "," << wall_ns << "," << status << "," << rc << ","
        << std::fixed << std::setprecision(6)
        << gl_pose[0] << "," << gl_pose[1] << "," << gl_pose[2] << ","
        << gl_pose[3] << "," << gl_pose[4] << "," << gl_pose[5] << "," << gl_pose[6] << ","
        << ros_pos.x << "," << ros_pos.y << "," << ros_pos.z << ","
        << ros_q.x << "," << ros_q.y << "," << ros_q.z << "," << ros_q.w << ","
        << std::setprecision(3) << ypr.yaw << "," << ypr.pitch << "," << ypr.roll << ",0.000,0,"
        << std::setprecision(2) << poll_hz << "\n";
}

int run_simulated(const EcoConfig& cfg) {
    std::ofstream csv;
    open_csv_if_requested(cfg.record_csv, csv);

    std::cout << "[SIMULATED] Modo prueba offline ANDA ECO (SIN hardware USB) | dof="
              << cfg.dof << " | rate=" << cfg.rate_hz << " Hz | dur=" << cfg.duration_s << " s\n";

    const int64_t t_start = now_mono_ns();
    const double dur = (cfg.duration_s > 0.0) ? cfg.duration_s : 2.0;
    const int64_t t_end = t_start + static_cast<int64_t>(dur * 1e9);
    const auto period = std::chrono::microseconds(1000000 / cfg.rate_hz);

    SessionStats stats;
    int64_t last_print = 0;

    while (!g_stop_requested.load()) {
        const auto tick = std::chrono::steady_clock::now();
        const int64_t mono_ns = now_mono_ns();
        const int64_t wall_ns = now_wall_ns();
        if (mono_ns >= t_end) break;

        const double t_s = static_cast<double>(mono_ns - t_start) * 1e-9;
        stats.total_polls++;
        stats.stable_samples++;

        const float gl_pose[7] = {
            0.0f, 0.0f, -static_cast<float>(0.05 * std::sin(t_s)),
            static_cast<float>(std::cos(0.05 * std::sin(t_s))), 0.0f,
            static_cast<float>(std::sin(0.05 * std::sin(t_s))), 0.0f,
        };
        const auto ros_pos = anda_viture::gl_vec_to_ros(gl_pose[0], gl_pose[1], gl_pose[2]);
        const auto ros_q = anda_viture::gl_quat_wxyz_to_ros_xyzw(
            gl_pose[3], gl_pose[4], gl_pose[5], gl_pose[6]);
        const auto ypr = anda_viture::ros_quat_to_ypr_deg(ros_q);
        stats.record_sample(ros_pos, ypr);
        const double eff_hz = (t_s > 1e-3) ? (static_cast<double>(stats.total_polls) / t_s) : 0.0;

        write_csv_row(csv, stats.total_polls, mono_ns, wall_ns, 0, 0, gl_pose, ros_pos, ros_q, ypr, eff_hz);

        if ((mono_ns - last_print) >= 200000000LL) {
            last_print = mono_ns;
            std::cout << std::fixed << std::setprecision(3)
                      << "[t=" << std::setw(5) << t_s << "s] SIMULATED ESTABLE | pos=("
                      << ros_pos.x << ", " << ros_pos.y << ", " << ros_pos.z << ") m | ypr=("
                      << std::setprecision(2) << ypr.yaw << ", " << ypr.pitch << ", " << ypr.roll
                      << ") deg | " << std::setprecision(1) << eff_hz << " Hz\n";
        }
        std::this_thread::sleep_until(tick + period);
    }
    std::cout << "[RESUMEN SIMULATED] polls=" << stats.total_polls
              << " estables=" << stats.stable_samples << " stop_reason=duration_complete\n";
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    EcoConfig cfg;
    if (!parse_args(argc, argv, cfg)) {
        return 2;
    }

    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    if (cfg.simulate_demo) {
        return run_simulated(cfg);
    }

    const UsbDeviceInfo usb = find_carina_usb(cfg.pid);
    if (!usb.found) {
        std::cerr << "[ECO] ERROR: No se detecto dispositivo Carina (35ca:1104/1101) en sysfs.\n";
        return 1;
    }

    std::cout << "=== ANDA ECO 6DoF-Only ===\n"
              << "[USB]  PID=0x" << std::hex << usb.pid << std::dec
              << " | sysfs=" << usb.sysfs_id
              << " | controlador=" << usb.pci_controller
              << " | " << usb.bus_dev
              << " | vel=" << usb.speed_mbps << "\n";

    xr_device_provider_set_log_level(cfg.sdk_log_level);
    const char* sdk_ver = GetVersionString();
    std::string sdk_version = sdk_ver ? sdk_ver : VITURE_VERSION_STRING;

    XRDeviceProviderHandle handle = xr_device_provider_create(usb.pid);
    if (!handle) {
        std::cerr << "[ECO] ERROR: xr_device_provider_create fallo.\n";
        return 1;
    }

    const int dev_type = xr_device_provider_get_device_type(handle);
    if (dev_type != XR_DEVICE_TYPE_VITURE_CARINA) {
        std::cerr << "[ECO] ERROR: dispositivo tipo " << dev_type << " no es Carina.\n";
        xr_device_provider_destroy(handle);
        return 1;
    }

    int rc = xr_device_provider_set_dof_type_carina(handle, (cfg.dof == 6) ? 1 : 0);
    if (rc != VITURE_GLASSES_SUCCESS) {
        std::cerr << "[ECO] ERROR: set_dof_type_carina fallo (" << rc << ").\n";
        xr_device_provider_destroy(handle);
        return 1;
    }

    rc = xr_device_provider_initialize(handle, nullptr, nullptr);
    if (rc != VITURE_GLASSES_SUCCESS) {
        std::cerr << "[ECO] ERROR: xr_device_provider_initialize fallo (" << rc << ").\n";
        xr_device_provider_destroy(handle);
        return 1;
    }

    char fw_buf[256] = {};
    int fw_len = static_cast<int>(sizeof(fw_buf));
    const int fw_rc = xr_device_provider_get_glasses_version(handle, fw_buf, &fw_len);
    const std::string fw = (fw_rc == VITURE_GLASSES_SUCCESS && fw_buf[0] != '\0') ? fw_buf : "unavailable";
    std::cout << "[SDK]  version=" << sdk_version << " | firmware=" << fw
              << " | dof=" << cfg.dof << " | callbacks=NONE (sin camaras ni IMU)\n";

    rc = xr_device_provider_register_callbacks_carina(handle, nullptr, nullptr, nullptr, nullptr);
    if (rc != VITURE_GLASSES_SUCCESS) {
        std::cerr << "[ECO] ERROR: register_callbacks_carina fallo (" << rc << ").\n";
        xr_device_provider_shutdown(handle);
        xr_device_provider_destroy(handle);
        return 1;
    }

    rc = xr_device_provider_start(handle);
    if (rc != VITURE_GLASSES_SUCCESS) {
        std::cerr << "[ECO] ERROR: xr_device_provider_start fallo (" << rc << ").\n";
        xr_device_provider_shutdown(handle);
        xr_device_provider_destroy(handle);
        return 1;
    }

    apply_eco_controls(handle, cfg);

    if (cfg.recenter_on_start) {
        std::this_thread::sleep_for(std::chrono::milliseconds(400));
        float p0[7] = {};
        int st0 = -1;
        if (xr_device_provider_get_gl_pose_carina(handle, p0, 0.0, &st0) == VITURE_GLASSES_SUCCESS) {
            xr_device_provider_reset_origin_carina(handle, p0);
        }
    }

    std::ofstream csv;
    open_csv_if_requested(cfg.record_csv, csv);

    const int64_t t_start = now_mono_ns();
    const int64_t t_end = (cfg.duration_s > 0.0)
        ? (t_start + static_cast<int64_t>(cfg.duration_s * 1e9))
        : 0;
    const auto period = std::chrono::microseconds(1000000 / cfg.rate_hz);

    SessionStats stats;
    int consecutive_errors = 0;
    int64_t last_print = 0;
    int64_t last_usb_check = 0;
    std::string stop_reason = "user_interrupt";

    while (!g_stop_requested.load()) {
        const auto tick = std::chrono::steady_clock::now();
        const int64_t mono_ns = now_mono_ns();
        const int64_t wall_ns = now_wall_ns();
        if (t_end > 0 && mono_ns >= t_end) {
            stop_reason = "duration_complete";
            break;
        }
        if ((mono_ns - last_usb_check) >= 250000000LL) {
            last_usb_check = mono_ns;
            if (!usb_device_still_present(usb.sysfs_id)) {
                stop_reason = "usb_disconnected";
                std::cerr << "\n[WATCHDOG] Dispositivo " << usb.sysfs_id << " desaparecio de sysfs. Deteniendo.\n";
                break;
            }
        }

        float gl_pose[7] = {};
        int status = -1;
        const int prc = xr_device_provider_get_gl_pose_carina(handle, gl_pose, cfg.predict_s, &status);
        stats.total_polls++;

        const double t_s = static_cast<double>(mono_ns - t_start) * 1e-9;
        const double eff_hz = (t_s > 1e-3) ? (static_cast<double>(stats.total_polls) / t_s) : 0.0;

        if (prc == VITURE_GLASSES_SUCCESS) {
            consecutive_errors = 0;
            if (status == 0) stats.stable_samples++;
            else stats.unstable_samples++;
        } else {
            consecutive_errors++;
            stats.error_samples++;
            if (consecutive_errors >= cfg.max_errors) {
                stop_reason = "consecutive_sdk_errors";
                std::cerr << "\n[WATCHDOG] " << consecutive_errors
                          << " errores consecutivos de get_gl_pose_carina (ultimo rc=" << prc << "). Deteniendo.\n";
                break;
            }
        }

        const auto ros_pos = anda_viture::gl_vec_to_ros(gl_pose[0], gl_pose[1], gl_pose[2]);
        const auto ros_q = anda_viture::gl_quat_wxyz_to_ros_xyzw(
            gl_pose[3], gl_pose[4], gl_pose[5], gl_pose[6]);
        const auto ypr = anda_viture::ros_quat_to_ypr_deg(ros_q);
        if (prc == VITURE_GLASSES_SUCCESS && status == 0) {
            stats.record_sample(ros_pos, ypr);
        }

        write_csv_row(csv, stats.total_polls, mono_ns, wall_ns, status, prc, gl_pose, ros_pos, ros_q, ypr, eff_hz);

        if ((mono_ns - last_print) >= 200000000LL) {
            last_print = mono_ns;
            std::cout << std::fixed << std::setprecision(3)
                      << "[t=" << std::setw(5) << t_s << "s] "
                      << (prc != VITURE_GLASSES_SUCCESS ? "ERR   " : (status == 0 ? "ESTAB " : "INEST "))
                      << "| pos=(" << std::setw(6) << ros_pos.x << "," << std::setw(6) << ros_pos.y
                      << "," << std::setw(6) << ros_pos.z << ") m"
                      << " | ypr=(" << std::setprecision(1) << std::setw(6) << ypr.yaw << ","
                      << std::setw(5) << ypr.pitch << "," << std::setw(5) << ypr.roll << ") deg"
                      << " | q=(" << std::setprecision(3) << ros_q.x << "," << ros_q.y << ","
                      << ros_q.z << "," << ros_q.w << ")"
                      << " | " << std::setprecision(1) << eff_hz << " Hz | err=" << consecutive_errors << "\n"
                      << std::flush;
        }
        std::this_thread::sleep_until(tick + period);
    }

    xr_device_provider_stop(handle);
    xr_device_provider_shutdown(handle);
    xr_device_provider_destroy(handle);

    const double total_s = static_cast<double>(now_mono_ns() - t_start) * 1e-9;
    const double eff_hz = (total_s > 1e-3) ? (static_cast<double>(stats.total_polls) / total_s) : 0.0;
    std::cout << "\n=== Resumen ANDA ECO ===\n"
              << "stop_reason=" << stop_reason << " | controller=" << usb.pci_controller
              << " | usb=" << usb.sysfs_id << " (" << usb.speed_mbps << ") | dof=" << cfg.dof << "\n"
              << std::fixed << std::setprecision(2)
              << "duracion=" << total_s << " s | polls=" << stats.total_polls
              << " (" << eff_hz << " Hz) | estables=" << stats.stable_samples
              << " | inestables=" << stats.unstable_samples << " | errores=" << stats.error_samples << "\n";
    if (stats.stable_samples > 0) {
        std::cout << std::setprecision(4)
                  << "span_pos_m=(" << (stats.max_x - stats.min_x) << ", "
                  << (stats.max_y - stats.min_y) << ", " << (stats.max_z - stats.min_z) << ")"
                  << " | span_yaw_deg=" << std::setprecision(2) << (stats.max_yaw - stats.min_yaw) << "\n";
    }
    std::cout << "Nota: El SDK Carina no expone temperatura; verifica manualmente la patilla y ejecuta ./scripts/viture-usb-map.\n";
    return (stop_reason == "usb_disconnected" || stop_reason == "consecutive_sdk_errors") ? 1 : 0;
}
