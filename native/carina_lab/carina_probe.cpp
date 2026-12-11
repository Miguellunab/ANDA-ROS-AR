// carina_probe: Carina aislado del resto de ANDA (laboratorio UNO Q, etapa E0 y pruebas de recuperacion E5).
//
// Solo usa el SDK de VITURE: sin render, sin UDP, sin Python, sin guardias ni recuperacion automatica.
// Registra a disco (lab_trace.hpp):
//   imu.bin     cada callback IMU (~1000 Hz) con marca monotona y del SDK
//   stereo.bin  cada callback estereo (~25 Hz): brillo y textura de cada camara
//   posecb.bin  pose del VIO a ritmo de camara (callback opcional; macOS lo registra, el port Linux no)
//   vsync.bin   VSync de las gafas
//   poll.bin    get_gl_pose a --poll-hz (500 Hz por defecto): pose IMU propagada, estado, duracion de la llamada
//   lab_events.jsonl  llamadas al SDK con duracion, reinicios, guardian de bloqueo, hilos del SDK
//
// Modos de prueba de recuperacion (con las gafas quietas):
//   --cycle-reset S   llama a reset_pose_carina cada S segundos (Nivel 1 de ANDA)
//   --cycle-l2 S      destruye y recrea el proveedor cada S segundos (Nivel 2 de ANDA) y comprueba si la IMU vuelve
//   --l2-delay-ms N   pausa entre destruir y recrear (hipotesis: la IMU no vuelve si se recrea demasiado pronto)
// Un guardian registra cualquier llamada al SDK que tarde mas de 1 s y, pasado --hang-timeout, termina el proceso
// con codigo 3 para que un bloqueo deje datos en vez de requerir matar el proceso.
//
// --load-threads N --load-duty D anade carga sintetica de CPU (etapa E3); --load-only la ejecuta sin SDK.

#include <sched.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <cmath>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "lab_trace.hpp"

#ifndef ANDA_NO_VITURE_SDK
#include "viture_device_carina.h"
#include "viture_glasses_provider.h"
#include "viture_protocol_public.h"
#include "viture_result.h"
#include "viture_version.h"
#endif

namespace {

struct Cfg {
    std::string out_dir;
    std::string cache_dir;
    double duration_s = 0.0;
    double poll_hz = 500.0;
    double predict_ms = 0.0;
    bool pose_cb = true;
    bool vsync_cb = true;
    int load_threads = 0;
    double load_duty = 0.0;
    bool load_only = false;
    double cycle_reset_s = 0.0;
    double cycle_l2_s = 0.0;
    int l2_delay_ms = 0;
    double hang_timeout_s = 8.0;
    float manual_exp_ms = -1.0f;
    int manual_gain = -1;
    int forced_pid = 0;
    int brightness = 1;
    int log_level = 2;
};

Cfg g_cfg;
lab::Trace g_trace;
std::atomic<bool> g_run{true};
std::atomic<uint64_t> g_imu_n{0}, g_stereo_n{0}, g_posecb_n{0}, g_vsync_n{0};
std::atomic<uint64_t> g_poll_n{0}, g_poll_ok{0}, g_poll_stable{0};
FILE* g_log = nullptr;
std::mutex g_log_m;
const uint64_t g_t0 = lab::mono_ns();

// Guardian de llamadas al SDK
std::atomic<const char*> g_call_name{nullptr};
std::atomic<uint64_t> g_call_start{0};

void logf(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
void logf(const char* fmt, ...) {
    char buf[1024];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    double t = (lab::mono_ns() - g_t0) * 1e-9;
    std::lock_guard<std::mutex> lk(g_log_m);
    std::fprintf(stdout, "[+%7.3fs] %s\n", t, buf);
    std::fflush(stdout);
    if (g_log) {
        std::fprintf(g_log, "[+%7.3fs] %s\n", t, buf);
        std::fflush(g_log);
    }
}

struct CallGuard {
    const char* name;
    uint64_t t0;
    explicit CallGuard(const char* n) : name(n), t0(lab::mono_ns()) {
        g_call_start = t0;
        g_call_name = n;
        g_trace.event("SDK_CALL_BEGIN", "%s", n);
    }
    double done(int rc) {
        double ms = (lab::mono_ns() - t0) * 1e-6;
        g_call_name = nullptr;
        g_trace.event("SDK_CALL_END", "%s rc=%d ms=%.1f imu=%llu stereo=%llu", name, rc, ms,
                      (unsigned long long)g_imu_n.load(), (unsigned long long)g_stereo_n.load());
        logf("SDK %s rc=%d %.1f ms (imu=%llu stereo=%llu)", name, rc, ms,
             (unsigned long long)g_imu_n.load(), (unsigned long long)g_stereo_n.load());
        return ms;
    }
};

void on_signal(int) {
    if (!g_run.load()) _exit(130);
    g_run = false;
}

#ifndef ANDA_NO_VITURE_SDK
void sdk_log_hook(int level, const char* tag, const char* msg) {
    double t = (lab::mono_ns() - g_t0) * 1e-9;
    std::lock_guard<std::mutex> lk(g_log_m);
    if (g_log) {
        std::fprintf(g_log, "[+%7.3fs] [SDK L%d %s] %s\n", t, level, tag ? tag : "sdk", msg ? msg : "");
        std::fflush(g_log);
    }
}

void cb_state(int id, int value) { g_trace.event("STATE_CB", "id=%d val=%d", id, value); }

void cb_imu(float* imu, double ts) {
    g_imu_n++;
    if (!imu) return;
    lab::ImuRec r{lab::mono_ns(), ts, {imu[0], imu[1], imu[2], imu[3], imu[4], imu[5]}};
    g_trace.imu.push(&r);
}

void cb_stereo(char* l0, char* r0, char*, char*, double ts, int w, int h) {
    g_stereo_n++;
    lab::StereoRec r{};
    r.mono_ns = lab::mono_ns();
    r.sdk_ts = ts;
    r.w = w;
    r.h = h;
    lab::image_stats(reinterpret_cast<const uint8_t*>(l0), w, h, r.mean_l, r.grad_l);
    lab::image_stats(reinterpret_cast<const uint8_t*>(r0), w, h, r.mean_r, r.grad_r);
    g_trace.stereo.push(&r);
}

void cb_pose(float* pose, double ts) {
    g_posecb_n++;
    if (!pose) return;
    lab::PoseCbRec r{};
    r.mono_ns = lab::mono_ns();
    r.sdk_ts = ts;
    std::memcpy(r.m, pose, sizeof(r.m));
    g_trace.posecb.push(&r);
}

void cb_vsync(double ts) {
    g_vsync_n++;
    lab::VsyncRec r{lab::mono_ns(), ts};
    g_trace.vsync.push(&r);
}

bool read_hex(const std::filesystem::path& p, int& v) {
    std::ifstream f(p);
    std::string s;
    if (!(f >> s)) return false;
    v = static_cast<int>(std::strtol(s.c_str(), nullptr, 16));
    return true;
}

int find_pid() {
    if (g_cfg.forced_pid) return g_cfg.forced_pid;
    std::error_code ec;
    for (const auto& e : std::filesystem::directory_iterator("/sys/bus/usb/devices", ec)) {
        int vid = 0, pid = 0;
        if (!read_hex(e.path() / "idVendor", vid) || vid != 0x35CA) continue;
        if (!read_hex(e.path() / "idProduct", pid)) continue;
        if (xr_device_provider_is_product_id_valid(pid) == 1) return pid;
    }
    return 0;
}

XRDeviceProviderHandle create_provider(int pid, int idx) {
    XRDeviceProviderHandle h = nullptr;
    {
        CallGuard g("create");
        h = xr_device_provider_create(pid);
        g.done(h ? 0 : -1);
    }
    if (!h) return nullptr;
    xr_device_provider_set_dof_type_carina(h, 1);
    int rc;
    {
        CallGuard g("initialize");
        rc = xr_device_provider_initialize(h, nullptr, g_cfg.cache_dir.c_str());
        g.done(rc);
    }
    if (rc != VITURE_GLASSES_SUCCESS) {
        xr_device_provider_destroy(h);
        return nullptr;
    }
    xr_device_provider_register_state_callback(h, cb_state);
    xr_device_provider_register_callbacks_carina(h, g_cfg.pose_cb ? cb_pose : nullptr,
                                                 g_cfg.vsync_cb ? cb_vsync : nullptr, cb_imu, cb_stereo);
    {
        CallGuard g("start");
        rc = xr_device_provider_start(h);
        g.done(rc);
    }
    if (rc != VITURE_GLASSES_SUCCESS) {
        xr_device_provider_shutdown(h);
        xr_device_provider_destroy(h);
        return nullptr;
    }
    xr_device_provider_set_brightness_level(h, g_cfg.brightness);
    xr_device_provider_set_duty_cycle(h, VITURE_DUTY_CYCLE_L);
    xr_device_provider_set_film_mode(h, 0.0f);
    if (g_cfg.manual_exp_ms > 0.0f) {
        rc = xr_device_provider_set_manual_exposure_carina(h, g_cfg.manual_exp_ms, std::max(0, g_cfg.manual_gain));
        g_trace.event("EXPOSURE", "manual ms=%.2f gain=%d rc=%d", g_cfg.manual_exp_ms, g_cfg.manual_gain, rc);
    } else {
        rc = xr_device_provider_set_auto_exposure_carina(h);
        g_trace.event("EXPOSURE", "auto rc=%d", rc);
    }
    // 2.4.1 escribe 2 enteros y 2.4.3 hasta 4 (VITURE_THREAD_ID_COUNT): buffer holgado, sin desbordes.
    int tids[8] = {-1, -1, -1, -1, -1, -1, -1, -1};
    int trc = xr_device_provider_get_thread_id(h, tids);
    g_trace.event("SDK_THREADS", "provider=%d rc=%d tids=%d,%d,%d,%d", idx, trc, tids[0], tids[1], tids[2], tids[3]);
    g_trace.event("SDK_IDENTITY", "version=%s header=%d.%d.%d libs=%s", GetVersionString(), VITURE_VERSION_MAJOR,
                  VITURE_VERSION_MINOR, VITURE_VERSION_PATCH, lab::loaded_sdk_libs().c_str());
    logf("provider #%d started pid=0x%04X sdk=%s tids=%d,%d,%d,%d", idx, pid, GetVersionString(), tids[0], tids[1],
         tids[2], tids[3]);
    return h;
}

void destroy_provider(XRDeviceProviderHandle h) {
    if (!h) return;
    {
        CallGuard g("stop");
        g.done(xr_device_provider_stop(h));
    }
    {
        CallGuard g("shutdown");
        g.done(xr_device_provider_shutdown(h));
    }
    {
        CallGuard g("destroy");
        xr_device_provider_destroy(h);
        g.done(0);
    }
}
#endif

void usage() {
    std::printf(
        "carina_probe --out DIR [--duration S] [--poll-hz 500] [--predict-ms 0] [--no-pose-cb] [--no-vsync-cb]\n"
        "             [--cycle-reset S] [--cycle-l2 S] [--l2-delay-ms N] [--hang-timeout S]\n"
        "             [--manual-exposure MS:GAIN] [--load-threads N --load-duty D] [--load-only]\n"
        "             [--cache-dir DIR] [--pid HEX] [--brightness N] [--sdk-log-level N]\n");
}

}  // namespace

int main(int argc, char** argv) {
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto nxt = [&]() -> const char* { return (i + 1 < argc) ? argv[++i] : ""; };
        if (a == "--out") g_cfg.out_dir = nxt();
        else if (a == "--duration") g_cfg.duration_s = std::atof(nxt());
        else if (a == "--poll-hz") g_cfg.poll_hz = std::atof(nxt());
        else if (a == "--predict-ms") g_cfg.predict_ms = std::atof(nxt());
        else if (a == "--no-pose-cb") g_cfg.pose_cb = false;
        else if (a == "--no-vsync-cb") g_cfg.vsync_cb = false;
        else if (a == "--load-threads") g_cfg.load_threads = std::atoi(nxt());
        else if (a == "--load-duty") g_cfg.load_duty = std::atof(nxt());
        else if (a == "--load-only") g_cfg.load_only = true;
        else if (a == "--cycle-reset") g_cfg.cycle_reset_s = std::atof(nxt());
        else if (a == "--cycle-l2") g_cfg.cycle_l2_s = std::atof(nxt());
        else if (a == "--l2-delay-ms") g_cfg.l2_delay_ms = std::atoi(nxt());
        else if (a == "--hang-timeout") g_cfg.hang_timeout_s = std::atof(nxt());
        else if (a == "--cache-dir") g_cfg.cache_dir = nxt();
        else if (a == "--pid") g_cfg.forced_pid = static_cast<int>(std::strtol(nxt(), nullptr, 16));
        else if (a == "--brightness") g_cfg.brightness = std::atoi(nxt());
        else if (a == "--sdk-log-level") g_cfg.log_level = std::atoi(nxt());
        else if (a == "--manual-exposure") {
            std::string v = nxt();
            auto c = v.find(':');
            g_cfg.manual_exp_ms = std::atof(v.substr(0, c).c_str());
            g_cfg.manual_gain = (c == std::string::npos) ? 4 : std::atoi(v.substr(c + 1).c_str());
        } else if (a == "-h" || a == "--help") {
            usage();
            return 0;
        } else {
            std::fprintf(stderr, "opcion desconocida: %s\n", a.c_str());
            usage();
            return 2;
        }
    }
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);

    lab::CpuLoad load;
    if (g_cfg.load_only) {
        load.start(g_cfg.load_threads, g_cfg.load_duty);
        std::printf("carga sintetica: %d hilos al %.0f %%\n", g_cfg.load_threads, g_cfg.load_duty * 100);
        std::fflush(stdout);
        auto t0 = std::chrono::steady_clock::now();
        while (g_run && (g_cfg.duration_s <= 0 ||
                         std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < g_cfg.duration_s))
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        load.stop();
        return 0;
    }

    if (g_cfg.out_dir.empty()) {
        usage();
        return 2;
    }
    std::filesystem::create_directories(g_cfg.out_dir + "/trace");
    if (g_cfg.cache_dir.empty()) g_cfg.cache_dir = g_cfg.out_dir + "/viture_cache";
    std::filesystem::create_directories(g_cfg.cache_dir);
    g_log = std::fopen((g_cfg.out_dir + "/probe.log").c_str(), "w");
    if (!g_trace.start(g_cfg.out_dir + "/trace")) {
        std::fprintf(stderr, "no se pudo abrir la traza en %s/trace\n", g_cfg.out_dir.c_str());
        return 1;
    }
    g_trace.event("PROBE_START",
                  "poll_hz=%.0f predict_ms=%.1f pose_cb=%d vsync_cb=%d cycle_reset=%.1f cycle_l2=%.1f l2_delay_ms=%d "
                  "load=%dx%.2f manual_exp=%.2f:%d",
                  g_cfg.poll_hz, g_cfg.predict_ms, g_cfg.pose_cb, g_cfg.vsync_cb, g_cfg.cycle_reset_s, g_cfg.cycle_l2_s,
                  g_cfg.l2_delay_ms, g_cfg.load_threads, g_cfg.load_duty, g_cfg.manual_exp_ms, g_cfg.manual_gain);

    // Guardian de bloqueos del SDK
    std::thread watchdog([]() {
        bool warned = false;
        while (g_run) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            const char* n = g_call_name.load();
            if (!n) {
                warned = false;
                continue;
            }
            double s = (lab::mono_ns() - g_call_start.load()) * 1e-9;
            if (s > 1.0 && !warned) {
                warned = true;
                g_trace.event("SDK_CALL_SLOW", "%s lleva %.1f s (imu=%llu stereo=%llu)", n, s,
                              (unsigned long long)g_imu_n.load(), (unsigned long long)g_stereo_n.load());
                logf("AVISO: %s lleva %.1f s", n, s);
            }
            if (s > g_cfg.hang_timeout_s) {
                g_trace.event("SDK_HANG", "%s bloqueado %.1f s -> salida 3", n, s);
                logf("BLOQUEO: %s bloqueado %.1f s; se termina el proceso (codigo 3)", n, s);
                g_trace.stop();
                _exit(3);
            }
        }
    });

    load.start(g_cfg.load_threads, g_cfg.load_duty);

    int exit_code = 0;
#ifndef ANDA_NO_VITURE_SDK
    xr_device_provider_set_log_hook(sdk_log_hook);
    xr_device_provider_set_log_level(g_cfg.log_level);
    int pid = find_pid();
    if (!pid) {
        logf("ERROR: no hay gafas VITURE Carina por USB");
        g_run = false;
        exit_code = 1;
    }
    int prov_idx = 1;
    XRDeviceProviderHandle h = pid ? create_provider(pid, prov_idx) : nullptr;
    if (pid && !h) exit_code = 1;

    const auto period = std::chrono::nanoseconds(static_cast<int64_t>(1e9 / std::max(1.0, g_cfg.poll_hz)));
    auto t_start = std::chrono::steady_clock::now();
    auto next = t_start;
    auto last_stat = t_start;
    auto last_reset = t_start;
    auto last_l2 = t_start;
    uint64_t stat_imu = 0, stat_stereo = 0, stat_cb = 0, stat_poll = 0, stat_stable = 0;
    bool first_stable_seen = false;
    // seguimiento de reanudacion de la IMU tras recrear el proveedor
    bool imu_watch = false;
    uint64_t imu_watch_n = 0;
    auto imu_watch_t = t_start;

    while (g_run && h) {
        auto now = std::chrono::steady_clock::now();
        double t = std::chrono::duration<double>(now - t_start).count();
        if (g_cfg.duration_s > 0 && t >= g_cfg.duration_s) break;

        lab::PollRec pr{};
        pr.t_req_ns = lab::mono_ns();
        int status = 1;
        pr.rc = xr_device_provider_get_gl_pose_carina(h, pr.pose, 0.0, &status);
        pr.status = status;
        pr.predict_s = static_cast<float>(g_cfg.predict_ms * 1e-3);
        pr.pred_rc = -99;
        pr.pred_status = 1;
        if (g_cfg.predict_ms > 0.0 && pr.rc == VITURE_GLASSES_SUCCESS && status == 0) {
            int ps = 1;
            pr.pred_rc = xr_device_provider_get_gl_pose_carina(h, pr.pred, g_cfg.predict_ms * 1e-3, &ps);
            pr.pred_status = ps;
        }
        pr.t_done_ns = lab::mono_ns();
        g_trace.poll.push(&pr);
        g_poll_n++;
        if (pr.rc == VITURE_GLASSES_SUCCESS) g_poll_ok++;
        if (pr.rc == VITURE_GLASSES_SUCCESS && status == 0) {
            g_poll_stable++;
            if (!first_stable_seen) {
                first_stable_seen = true;
                g_trace.event("FIRST_STABLE", "t=%.3f", t);
                logf("primera pose estable a %.2f s", t);
                last_reset = now;
                last_l2 = now;
            }
        }

        if (imu_watch) {
            double ws = std::chrono::duration<double>(now - imu_watch_t).count();
            if (g_imu_n.load() > imu_watch_n + 50) {
                g_trace.event("IMU_RESUMED", "provider=%d tras %.2f s", prov_idx, ws);
                logf("IMU reanudada en el proveedor #%d tras %.2f s", prov_idx, ws);
                imu_watch = false;
            } else if (ws > 3.0) {
                g_trace.event("IMU_DEAD_AFTER_RECREATE", "provider=%d imu=%llu stereo=%llu", prov_idx,
                              (unsigned long long)g_imu_n.load(), (unsigned long long)g_stereo_n.load());
                logf("IMU SIN DATOS 3 s despues de recrear el proveedor #%d (estereo=%llu)", prov_idx,
                     (unsigned long long)g_stereo_n.load());
                imu_watch = false;
            }
        }

        if (first_stable_seen && g_cfg.cycle_reset_s > 0 &&
            std::chrono::duration<double>(now - last_reset).count() >= g_cfg.cycle_reset_s) {
            CallGuard g("reset_pose");
            int rc = xr_device_provider_reset_pose_carina(h);
            g.done(rc);
            last_reset = std::chrono::steady_clock::now();
            next = last_reset;
        }
        if (first_stable_seen && g_cfg.cycle_l2_s > 0 &&
            std::chrono::duration<double>(now - last_l2).count() >= g_cfg.cycle_l2_s) {
            g_trace.event("L2_BEGIN", "provider=%d", prov_idx);
            destroy_provider(h);
            h = nullptr;
            if (g_cfg.l2_delay_ms > 0) std::this_thread::sleep_for(std::chrono::milliseconds(g_cfg.l2_delay_ms));
            int p2 = find_pid();
            if (!p2) {
                logf("gafas desconectadas durante L2");
                exit_code = 1;
                break;
            }
            h = create_provider(p2, ++prov_idx);
            g_trace.event("L2_END", "provider=%d ok=%d", prov_idx, h ? 1 : 0);
            imu_watch = true;
            imu_watch_n = g_imu_n.load();
            imu_watch_t = std::chrono::steady_clock::now();
            last_l2 = imu_watch_t;
            last_reset = imu_watch_t;
            next = imu_watch_t;
            if (!h) {
                exit_code = 1;
                break;
            }
        }

        if (now - last_stat >= std::chrono::seconds(1)) {
            double dt = std::chrono::duration<double>(now - last_stat).count();
            uint64_t ci = g_imu_n, cs = g_stereo_n, cc = g_posecb_n, cp = g_poll_n, cst = g_poll_stable;
            std::printf("STAT t=%.1f imu_hz=%.0f stereo_hz=%.1f posecb_hz=%.1f poll_hz=%.0f stable=%.0f%%\n", t,
                        (ci - stat_imu) / dt, (cs - stat_stereo) / dt, (cc - stat_cb) / dt, (cp - stat_poll) / dt,
                        (cp > stat_poll) ? 100.0 * (cst - stat_stable) / (cp - stat_poll) : 0.0);
            std::fflush(stdout);
            stat_imu = ci; stat_stereo = cs; stat_cb = cc; stat_poll = cp; stat_stable = cst;
            last_stat = now;
        }

        next += period;
        auto n2 = std::chrono::steady_clock::now();
        if (next < n2 - period * 4) next = n2;  // no acumular retraso tras una llamada lenta
        std::this_thread::sleep_until(next);
    }
    g_run = false;
    if (h) destroy_provider(h);
    xr_device_provider_set_log_hook(nullptr);
#else
    logf("compilado sin SDK (--no-sdk): solo prueba de trazas");
    auto t_start = std::chrono::steady_clock::now();
    while (g_run) {
        double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
        if (g_cfg.duration_s > 0 && t >= g_cfg.duration_s) break;
        lab::ImuRec r{lab::mono_ns(), t, {0, 9.8f, 0, 0, 0, 0}};
        g_trace.imu.push(&r);
        lab::PollRec pr{};
        pr.t_req_ns = pr.t_done_ns = lab::mono_ns();
        pr.pose[3] = 1.0f;
        g_trace.poll.push(&pr);
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    g_run = false;
#endif
    load.stop();
    g_trace.event("PROBE_END", "imu=%llu stereo=%llu posecb=%llu vsync=%llu poll=%llu stable=%llu",
                  (unsigned long long)g_imu_n.load(), (unsigned long long)g_stereo_n.load(),
                  (unsigned long long)g_posecb_n.load(), (unsigned long long)g_vsync_n.load(),
                  (unsigned long long)g_poll_n.load(), (unsigned long long)g_poll_stable.load());
    if (watchdog.joinable()) watchdog.join();
    g_trace.stop();
    logf("fin: imu=%llu stereo=%llu posecb=%llu vsync=%llu poll=%llu estables=%llu",
         (unsigned long long)g_imu_n.load(), (unsigned long long)g_stereo_n.load(),
         (unsigned long long)g_posecb_n.load(), (unsigned long long)g_vsync_n.load(),
         (unsigned long long)g_poll_n.load(), (unsigned long long)g_poll_stable.load());
    if (g_log) std::fclose(g_log);
    return exit_code;
}
