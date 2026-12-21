#include "carina_ipc.hpp"
#include "../../carina_lab/lab_trace.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#ifdef __linux__
#include <sys/prctl.h>
#endif

#include <cerrno>
#include <condition_variable>
#include <csignal>
#include <filesystem>
#include <fstream>

#include "viture_camera_provider.h"
#include "viture_device_carina.h"
#include "viture_glasses_provider.h"
#include "viture_protocol_public.h"
#include "viture_result.h"
#include "viture_version.h"

namespace {
using lab::mono_ns;

struct Config {
    int forced_pid, pose_hz, brightness, volume, rgb_tcp_port, rgb_fps;
    double predict_ms;
    bool pose_cb, vsync_cb, use_rgb;
    std::string display_mode, cache_dir, log_file, trace_dir, save_rgb_path;
};

Config g_cfg{};
lab::Trace g_trace;
std::atomic<bool> g_running{true};
volatile std::sig_atomic_t g_stop = 0;
FILE* g_log = nullptr;
std::mutex g_log_mutex;

void signal_stop(int) { g_stop = 1; }

void log_line(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
void log_line(const char* fmt, ...) {
    char msg[1500];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);
    const auto now = static_cast<unsigned long long>(mono_ns());
    std::lock_guard<std::mutex> lock(g_log_mutex);
    fprintf(g_log ? g_log : stderr, "[Carina pid=%d mono_ns=%llu] %s\n", getpid(), now, msg);
    if (g_log) fflush(g_log);
}

void sdk_log_hook(int level, const char* tag, const char* message) {
    log_line("[SDK L%d %s] %s", level, tag ? tag : "sdk", message ? message : "");
}

// These calls run on the sole SDK owner thread. A missing end line identifies the hung call.
template<class Fn>
int sdk_call(const char* name, Fn call) {
    const auto start = mono_ns();
    log_line("SDK begin %s", name);
    const int rc = call();
    log_line("SDK end %s rc=%d ms=%.1f", name, rc, (mono_ns() - start) * 1e-6);
    return rc;
}

struct Stereo {
    int w = 0, h = 0;
    double mean_l = 0, mean_r = 0;
};

struct Sensors {
    std::mutex mutex;
    bool accepting = false;
    uint64_t imu_ns = 0, stereo_ns = 0, vio_ns = 0;
    uint64_t imu_count = 0, stereo_count = 0;
    double stereo_ts = 0, vio_ts = 0, imu_ts = 0;
    float prev_acc[3]{};
    Stereo stereo;
    carina::Imu imu;
} g_sensors;

void restart_sensor_evidence(bool new_provider) {
    std::lock_guard<std::mutex> lock(g_sensors.mutex);
    g_sensors.imu_ns = g_sensors.stereo_ns = g_sensors.vio_ns = 0;
    g_sensors.imu = {};
    if (new_provider) g_sensors.imu_ts = g_sensors.vio_ts = g_sensors.stereo_ts = 0;
}

struct RgbFrameBuffer {
    std::mutex mtx;
    std::condition_variable cv;
    std::vector<uint8_t> jpeg;
    uint32_t width = 0, height = 0, seq = 0;
    uint64_t sdk_ts_ns = 0, capture_mono_ns = 0, frame_gen = 0;
} g_rgb;
std::atomic<uint64_t> g_rgb_count{0}, g_rgb_sent{0};

void state_cb(int id, int value) {
    if (g_trace.enabled()) g_trace.event("SDK_STATE", "id=%d value=%d", id, value);
}

void imu_cb(float* values, double ts) {
    if (!values || !std::isfinite(ts)) return;
    for (int i = 0; i < 6; ++i) {
        if (!std::isfinite(values[i])) return;
    }
    const auto now = mono_ns();
    if (g_trace.enabled()) {
        lab::ImuRec tr{now, ts, {values[0], values[1], values[2], values[3], values[4], values[5]}};
        g_trace.imu.push(&tr);
    }
    std::lock_guard<std::mutex> lock(g_sensors.mutex);
    ++g_sensors.imu_count;
    if (!g_sensors.accepting || ts <= g_sensors.imu_ts) return;
    auto& imu = g_sensors.imu;
    const auto prev = g_sensors.imu_ns;
    const double dt = prev && now > prev ? (now - prev) * 1e-9 : 0;
    double delta_sq = 0;
    for (int i = 0; i < 3; ++i) {
        imu.acc_sum[i] += values[i];
        imu.gyr_sq_sum += double(values[i + 3]) * values[i + 3];
        const double delta = values[i] - g_sensors.prev_acc[i];
        delta_sq += delta * delta;
        g_sensors.prev_acc[i] = values[i];
    }
    if (dt >= 0.0002 && dt <= 0.05) imu.jerk_max = std::max(imu.jerk_max, std::sqrt(delta_sq) / dt);
    g_sensors.imu_ns = now;
    g_sensors.imu_ts = imu.sdk_ts = ts;
    std::memcpy(imu.values, values, sizeof(imu.values));
    ++imu.count;
}

void stereo_cb(char* l, char* r, char*, char*, double ts, int w, int h) {
    if (!l || !r || !std::isfinite(ts) || w <= 0 || h <= 0) return;
    const auto now = mono_ns();
    uint64_t count;
    {
        std::lock_guard<std::mutex> lock(g_sensors.mutex);
        count = ++g_sensors.stereo_count;
        if (g_sensors.accepting && ts > g_sensors.stereo_ts) {
            g_sensors.stereo_ns = now;
            g_sensors.stereo_ts = ts;
        }
    }
    if (g_trace.enabled() || count % 30 == 1) {
        lab::StereoRec tr{now, ts, w, h, 0, 0, 0, 0};
        lab::image_stats(reinterpret_cast<const uint8_t*>(l), w, h, tr.mean_l, tr.grad_l);
        lab::image_stats(reinterpret_cast<const uint8_t*>(r), w, h, tr.mean_r, tr.grad_r);
        if (g_trace.enabled()) g_trace.stereo.push(&tr);
        std::lock_guard<std::mutex> lock(g_sensors.mutex);
        g_sensors.stereo = {w, h, tr.mean_l, tr.mean_r};
    }
}

void pose_cb(float* pose, double ts) {
    if (!pose || !std::isfinite(ts)) return;
    const auto now = mono_ns();
    if (g_trace.enabled()) {
        lab::PoseCbRec tr{};
        tr.mono_ns = now;
        tr.sdk_ts = ts;
        // On the tested Linux SDK this callback supplies a 4x4 column-major matrix.
        std::memcpy(tr.m, pose, sizeof(tr.m));
        g_trace.posecb.push(&tr);
    }
    std::lock_guard<std::mutex> lock(g_sensors.mutex);
    if (g_sensors.accepting && ts > g_sensors.vio_ts) {
        g_sensors.vio_ts = ts;
        g_sensors.vio_ns = now;
    }
}

void vsync_cb(double ts) {
    if (g_trace.enabled()) {
        lab::VsyncRec tr{mono_ns(), ts};
        g_trace.vsync.push(&tr);
    }
}

void rgb_cb(const XRCameraFrame* frame, void*) {
    if (!frame || frame->format != XR_CAMERA_FORMAT_MJPEG || !frame->data ||
        frame->size == 0 || frame->size > 16 * 1024 * 1024) return;
    const auto now = mono_ns();
    {
        std::lock_guard<std::mutex> lock(g_rgb.mtx);
        g_rgb.jpeg.assign(frame->data, frame->data + frame->size);
        g_rgb.width = frame->width;
        g_rgb.height = frame->height;
        g_rgb.seq = frame->sequence;
        g_rgb.sdk_ts_ns = frame->timestamp;
        g_rgb.capture_mono_ns = now;
        ++g_rgb.frame_gen;
    }
    ++g_rgb_count;
    g_rgb.cv.notify_all();
}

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
        if (xr_device_provider_is_product_id_valid(pid) == 1) {
            if (std::find(pids.begin(), pids.end(), pid) == pids.end()) {
                pids.push_back(pid);
            }
        }
    }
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
                    const timeval timeout{0, 250000};
                    setsockopt(c, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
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
                g_rgb_sent++;
            }
        } else if (client < 0) {
            last_sent_gen = gen;
        } else {
            std::this_thread::sleep_until(last_send_tp + min_interval);
        }
    }

    if (client >= 0) close(client);
    close(srv);
}

class Provider {
public:
    bool start(bool display) {
        log_line("SDK begin discovery");
        auto pids = find_carina_pids_linux();
        if (pids.empty()) {
            log_line("No Carina device found over USB");
            return false;
        }
        const auto pid = pids.front();
        log_line("SDK begin create pid=0x%04X", pid);
        glasses_ = xr_device_provider_create(pid);
        log_line("SDK end create ok=%d", glasses_ != nullptr);
        if (!glasses_) return false;
        const int type = sdk_call("device_type", [&] { return xr_device_provider_get_device_type(glasses_); });
        if (type != XR_DEVICE_TYPE_VITURE_CARINA) {
            log_line("Device 0x%04X is not Carina (type=%d)", pid, type);
            return false;
        }
        const int dof = sdk_call("set_dof(6)", [&] { return xr_device_provider_set_dof_type_carina(glasses_, 1); });
        if (dof != VITURE_GLASSES_SUCCESS) return false;
        const int init = sdk_call("initialize", [&] {
            return xr_device_provider_initialize(glasses_, nullptr, g_cfg.cache_dir.c_str());
        });
        if (init != VITURE_GLASSES_SUCCESS) return false;
        initialized_ = true;

        sdk_call("register_state", [&] { return xr_device_provider_register_state_callback(glasses_, state_cb); });
        const int registered = sdk_call("register_carina", [&] {
            return xr_device_provider_register_callbacks_carina(glasses_, g_cfg.pose_cb ? pose_cb : nullptr,
                                                                g_cfg.vsync_cb ? vsync_cb : nullptr, imu_cb, stereo_cb);
        });
        if (registered != VITURE_GLASSES_SUCCESS) return false;
        restart_sensor_evidence(true);
        set_accepting(true);
        const int started = sdk_call("start", [&] { return xr_device_provider_start(glasses_); });
        if (started != VITURE_GLASSES_SUCCESS) return false;
        started_ = true;
        sdk_call("auto_exposure", [&] { return xr_device_provider_set_auto_exposure_carina(glasses_); });
        if (display) configure_display();
        if (g_cfg.use_rgb) open_rgb(pid);
        const char* version = GetVersionString();
        if (!version) version = "unknown";
        g_trace.event("SDK_IDENTITY", "version=%s header=%d.%d.%d libs=%s", version, VITURE_VERSION_MAJOR,
                      VITURE_VERSION_MINOR, VITURE_VERSION_PATCH, lab::loaded_sdk_libs().c_str());
        log_line("Carina provider started usb_pid=0x%04X sdk=%s", pid, version);
        return true;
    }

    bool reset() {
        set_accepting(false);
        const int rc = sdk_call("reset_pose", [&] { return xr_device_provider_reset_pose_carina(glasses_); });
        restart_sensor_evidence(false);
        set_accepting(true);
        return rc == VITURE_GLASSES_SUCCESS;
    }

    bool close() {
        set_accepting(false);
        if (camera_) {
            sdk_call("rgb_stop", [&] { xr_camera_provider_stop(camera_); return 0; });
            sdk_call("rgb_destroy", [&] { xr_camera_provider_destroy(camera_); return 0; });
            camera_ = nullptr;
            std::lock_guard<std::mutex> lock(g_rgb.mtx);
            g_rgb.jpeg.clear();
        }
        if (!glasses_) return true;
        bool ok = true;
        if (started_) ok = sdk_call("stop", [&] { return xr_device_provider_stop(glasses_); }) == VITURE_GLASSES_SUCCESS;
        if (initialized_) {
            ok = sdk_call("shutdown", [&] { return xr_device_provider_shutdown(glasses_); }) ==
                 VITURE_GLASSES_SUCCESS && ok;
        }
        sdk_call("destroy", [&] { xr_device_provider_destroy(glasses_); return 0; });
        glasses_ = nullptr;
        initialized_ = started_ = false;
        return ok;
    }

    carina::Snapshot poll(uint64_t epoch, bool predict) const {
        carina::Snapshot s;
        s.epoch = epoch;
        s.req_ns = mono_ns();
        {
            // Bound the age of the result by the sample available before querying the SDK.
            std::lock_guard<std::mutex> lock(g_sensors.mutex);
            s.pose_ns = g_sensors.imu_ns;
        }
        s.rc = xr_device_provider_get_gl_pose_carina(glasses_, s.pose, 0.0, &s.status);
        if (predict && s.rc == VITURE_GLASSES_SUCCESS && s.status == 0) {
            s.pred_rc = xr_device_provider_get_gl_pose_carina(glasses_, s.pred, g_cfg.predict_ms * 0.001, &s.pred_status);
        }
        {
            std::lock_guard<std::mutex> lock(g_sensors.mutex);
            s.imu_ns = g_sensors.imu_ns;
            s.stereo_ns = g_sensors.stereo_ns;
            s.vio_ns = g_sensors.vio_ns;
            s.imu_count = g_sensors.imu_count;
            s.stereo_count = g_sensors.stereo_count;
            s.stereo_w = g_sensors.stereo.w;
            s.stereo_h = g_sensors.stereo.h;
            s.stereo_mean_l = g_sensors.stereo.mean_l;
            s.stereo_mean_r = g_sensors.stereo.mean_r;
            s.imu = g_sensors.imu;
            g_sensors.imu.count = 0;
            for (auto& sum : g_sensors.imu.acc_sum) sum = 0;
            g_sensors.imu.gyr_sq_sum = g_sensors.imu.jerk_max = 0;
        }
        s.rgb_count = g_rgb_count;
        s.rgb_sent = g_rgb_sent;
        s.done_ns = mono_ns();
        return s;
    }

private:
    void set_accepting(bool accepting) {
        std::lock_guard<std::mutex> lock(g_sensors.mutex);
        g_sensors.accepting = accepting;
    }

    void configure_display() {
        sdk_call("brightness", [&] { return xr_device_provider_set_brightness_level(glasses_, g_cfg.brightness); });
        sdk_call("duty_cycle", [&] { return xr_device_provider_set_duty_cycle(glasses_, VITURE_DUTY_CYCLE_L); });
        sdk_call("film_mode", [&] { return xr_device_provider_set_film_mode(glasses_, 0.0f); });
        if (g_cfg.volume >= 0) sdk_call("volume", [&] { return xr_device_provider_set_volume_level(glasses_, g_cfg.volume); });
        if (g_cfg.display_mode == "keep") return;
        const int target = g_cfg.display_mode == "1200p" ? VITURE_DISPLAY_MODE_1920_1200_60HZ :
                                                           VITURE_DISPLAY_MODE_1920_1080_60HZ;
        int current = sdk_call("get_display_mode", [&] { return xr_device_provider_get_display_mode(glasses_); });
        if (current != target && sdk_call("set_display_mode", [&] {
                return xr_device_provider_set_display_mode(glasses_, target);
            }) == VITURE_GLASSES_SUCCESS) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1800));
        }
    }

    void open_rgb(int pid) {
        log_line("SDK begin rgb discovery");
        const int vid = xr_camera_provider_get_camera_vid(pid);
        const int cpid = xr_camera_provider_get_camera_pid(pid);
        if (!cpid) return;
        camera_ = xr_camera_provider_create(vid, cpid);
        if (camera_ && sdk_call("rgb_start", [&] { return xr_camera_provider_start(camera_, rgb_cb, nullptr); }) !=
                           VITURE_GLASSES_SUCCESS) {
            xr_camera_provider_destroy(camera_);
            camera_ = nullptr;
        }
    }

    XRDeviceProviderHandle glasses_ = nullptr;
    XRCameraProviderHandle camera_ = nullptr;
    bool initialized_ = false, started_ = false;
};

}  // namespace

int main(int argc, char** argv) {
    // Only the supervisor launches this executable and owns this private IPC endpoint.
    if (argc != 19 || fcntl(carina::owner_fd, F_GETFD) == -1) return 2;
    const auto parent = static_cast<pid_t>(std::atoi(argv[1]));
#ifdef __linux__
    if (prctl(PR_SET_PDEATHSIG, SIGKILL) == -1) return 2;
#endif
    if (parent <= 1 || getppid() != parent) return 2;
    uint64_t epoch = std::strtoull(argv[2], nullptr, 10);
    const bool configure_display = std::atoi(argv[3]);
    g_cfg = {std::atoi(argv[4]), std::atoi(argv[5]), std::atoi(argv[6]), std::atoi(argv[7]),
             std::atoi(argv[8]), std::atoi(argv[9]), std::atof(argv[10]),
             bool(std::atoi(argv[11])), bool(std::atoi(argv[12])), bool(std::atoi(argv[13])),
             argv[14], argv[15], argv[16], argv[17], argv[18]};
    std::signal(SIGTERM, signal_stop);
    std::signal(SIGINT, signal_stop);
    std::signal(SIGPIPE, SIG_IGN);
    if (!g_cfg.log_file.empty()) g_log = std::fopen(g_cfg.log_file.c_str(), "a");
    std::error_code ec;
    std::filesystem::create_directories(g_cfg.cache_dir, ec);
    if (!g_cfg.trace_dir.empty()) {
        auto dir = std::filesystem::path(g_cfg.trace_dir) / ("owner-" + std::to_string(epoch));
        std::filesystem::create_directories(dir, ec);
        if (ec || !g_trace.start(dir.string())) {
            log_line("Cannot create Carina owner trace in %s", dir.c_str());
            return 2;
        }
    }
    xr_device_provider_set_log_hook(sdk_log_hook);
    xr_device_provider_set_log_level(g_trace.enabled() ? 2 : 1);

    Provider provider;
    bool ok = !g_stop && provider.start(configure_display);
    bool predict = false;
    std::thread rgb;
    if (ok && g_cfg.use_rgb) rgb = std::thread(rgb_tcp_server_worker);
    const auto period = std::chrono::microseconds(1000000 / g_cfg.pose_hz);
    auto next = std::chrono::steady_clock::now();
    carina::Imu pending;
    while (ok && !g_stop && getppid() == parent) {
        carina::Command cmd;
        for (int n = 0; n < 32 && recv(carina::owner_fd, &cmd, sizeof(cmd), MSG_TRUNC) == sizeof(cmd); ++n) {
            if (cmd.action == carina::Action::poll && cmd.epoch == epoch) {
                predict = cmd.predict;
            } else if (cmd.epoch > epoch) {
                epoch = cmd.epoch;
                predict = cmd.predict;
                pending = {};
                g_trace.event("OWNER_OPERATION", "epoch=%llu action=%u",
                              static_cast<unsigned long long>(epoch), static_cast<unsigned>(cmd.action));
                if (cmd.action == carina::Action::reset) ok = provider.reset();
                if (cmd.action == carina::Action::recreate) {
                    ok = provider.close() && !g_stop && provider.start(false);
                }
                if (!ok || g_stop) break;
                next = std::chrono::steady_clock::now();
            }
        }
        if (!ok || g_stop) break;
        auto snapshot = provider.poll(epoch, predict && g_cfg.predict_ms > 0);
        carina::accumulate(pending, snapshot.imu);
        snapshot.imu = pending;
        if (send(carina::owner_fd, &snapshot, sizeof(snapshot), 0) == sizeof(snapshot)) {
            pending = {};
        } else if (errno != EAGAIN && errno != EWOULDBLOCK && errno != ENOBUFS && errno != EINTR) {
            break;
        }
        next = std::max(next + period, std::chrono::steady_clock::now());
        std::this_thread::sleep_until(next);
    }
    g_running = false;
    g_rgb.cv.notify_all();
    const bool closed = provider.close();
    if (rgb.joinable()) rgb.join();
    xr_device_provider_set_log_hook(nullptr);
    g_trace.stop();
    if (g_log) fclose(g_log);
    return ok && closed ? 0 : 1;
}
