// Trazas binarias del laboratorio Carina (UNO Q).
//
// Cada flujo se escribe en un fichero propio <dir>/<nombre>.bin con una cabecera de 16 bytes
//   "ANDALAB1" | uint32 record_size | uint32 version
// seguida de registros de tamano fijo (little-endian, empaquetados).  Los callbacks del SDK solo copian el
// registro a un buffer en memoria (mutex por flujo, sin E/S); un hilo vuelca los buffers a disco cada 200 ms.
// Coste medido en el Mac: < 0,2 us por registro.  Lector: tools/carina_lab/lab_trace.py.
//
// Todos los tiempos *_ns son CLOCK_MONOTONIC (std::chrono::steady_clock en Linux), el mismo reloj que usan el
// runtime Python (time.monotonic_ns) y el guion del protocolo para las marcas de fase.
#pragma once

#include <algorithm>
#include <atomic>
#include <cstdlib>
#include <chrono>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace lab {

static inline uint64_t mono_ns() {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
}

#pragma pack(push, 1)
struct ImuRec {          // imu.bin, 1 por callback IMU
    uint64_t mono_ns;
    double sdk_ts;
    float v[6];          // ax ay az gx gy gz (tal cual el SDK)
};
struct StereoRec {       // stereo.bin, 1 por callback estereo
    uint64_t mono_ns;
    double sdk_ts;
    int32_t w, h;
    float mean_l, mean_r;   // brillo medio (rejilla 1/8)
    float grad_l, grad_r;   // gradiente medio |dx|+|dy| (textura/desenfoque), rejilla 1/8
};
struct PoseCbRec {       // posecb.bin v2, pose del VIO a ritmo de camara (callback opcional del SDK)
    uint64_t mono_ns;
    double sdk_ts;
    float m[16];         // el SDK entrega una matriz 4x4 por columnas (no los 7 floats que documenta el header)
};
struct VsyncRec {        // vsync.bin
    uint64_t mono_ns;
    double sdk_ts;
};
struct PollRec {         // poll.bin, 1 por consulta get_gl_pose (y su prediccion opcional)
    uint64_t t_req_ns;
    uint64_t t_done_ns;
    int32_t rc, status;
    float pose[7];
    float predict_s;
    int32_t pred_rc, pred_status;
    float pred[7];
    uint64_t gen;        // generacion/recentrado del binario (0 en carina_probe)
};
struct RenderRec {       // render.bin, 1 por cuadro del bucle GLES
    uint64_t f_start_ns;
    uint64_t swap_done_ns;
    uint64_t pose_ns;    // instante de muestreo de la pose usada
    uint64_t gen;
    float pose[7];       // pose relativa usada para dibujar
    int32_t n_quads, n_lines;
    int32_t swapped;
    int32_t pose_source; // 0 poll, 1 prediccion, 2 callback del VIO, 3 fusion espacial
};
struct FusionRec {       // fusion.bin, 1 por pose con la fusion espacial activa (on o shadow)
    uint64_t mono_ns;    // instante de la consulta
    double t_pose;       // instante de la pose (ultima IMU, reloj del SDK)
    float raw[7];        // pose de Carina [px,py,pz,qw,qx,qy,qz]
    float fused[7];      // pose fusionada en el mismo instante
    float vel[3];        // velocidad fusionada (mundo)
    float omega[3];      // velocidad angular (cuerpo, sin sesgo)
    float dev_m, dev_deg;      // |fusion - Carina| tras la correccion
    float innov_m, innov_deg;  // innovacion antes de la correccion
    int32_t valid, flags, live, status;
    float ba[3], bg[3];  // sesgos estimados del acelerometro y del giroscopo (marco IMU)
};
#pragma pack(pop)

class Stream {
public:
    Stream() = default;
    bool open(const std::string& path, uint32_t rec_size, uint32_t ver = 1) {
        fp_ = std::fopen(path.c_str(), "wb");
        if (!fp_) return false;
        rec_size_ = rec_size;
        char hdr[16] = {'A', 'N', 'D', 'A', 'L', 'A', 'B', '1'};
        std::memcpy(hdr + 8, &rec_size, 4);
        std::memcpy(hdr + 12, &ver, 4);
        std::fwrite(hdr, 1, 16, fp_);
        buf_.reserve(1 << 16);
        return true;
    }
    void push(const void* rec) {
        if (!fp_) return;
        std::lock_guard<std::mutex> lk(m_);
        const auto* p = static_cast<const uint8_t*>(rec);
        buf_.insert(buf_.end(), p, p + rec_size_);
        ++count_;
    }
    void flush() {
        if (!fp_) return;
        std::vector<uint8_t> out;
        {
            std::lock_guard<std::mutex> lk(m_);
            out.swap(buf_);
            buf_.reserve(out.capacity());
        }
        if (!out.empty()) {
            std::fwrite(out.data(), 1, out.size(), fp_);
            std::fflush(fp_);
        }
    }
    void close() {
        flush();
        if (fp_) std::fclose(fp_);
        fp_ = nullptr;
    }
    bool active() const { return fp_ != nullptr; }
    uint64_t count() const { return count_; }

private:
    FILE* fp_ = nullptr;
    uint32_t rec_size_ = 0;
    std::mutex m_;
    std::vector<uint8_t> buf_;
    std::atomic<uint64_t> count_{0};
};

// Conjunto de flujos + eventos de texto (JSONL) + hilo de volcado.
class Trace {
public:
    Stream imu, stereo, posecb, vsync, poll, render, fusion;

    bool start(const std::string& dir) {
        dir_ = dir;
        bool ok = imu.open(dir + "/imu.bin", sizeof(ImuRec)) &&
                  stereo.open(dir + "/stereo.bin", sizeof(StereoRec)) &&
                  posecb.open(dir + "/posecb.bin", sizeof(PoseCbRec), 2) &&
                  vsync.open(dir + "/vsync.bin", sizeof(VsyncRec)) &&
                  poll.open(dir + "/poll.bin", sizeof(PollRec)) &&
                  render.open(dir + "/render.bin", sizeof(RenderRec)) &&
                  fusion.open(dir + "/fusion.bin", sizeof(FusionRec));
        ev_fp_ = std::fopen((dir + "/lab_events.jsonl").c_str(), "w");
        if (!ok || !ev_fp_) return false;
        running_ = true;
        th_ = std::thread([this]() {
            while (running_) {
                std::this_thread::sleep_for(std::chrono::milliseconds(200));
                flush_all();
            }
        });
        enabled_ = true;
        return true;
    }
    bool enabled() const { return enabled_; }

    // Evento con marca monotona: {"mono_ns":..,"kind":"..","detail":".."}
    void event(const char* kind, const char* fmt = nullptr, ...) __attribute__((format(printf, 3, 4))) {
        if (!enabled_) return;
        char detail[512] = {0};
        if (fmt) {
            va_list ap;
            va_start(ap, fmt);
            std::vsnprintf(detail, sizeof(detail), fmt, ap);
            va_end(ap);
        }
        for (char* c = detail; *c; ++c) {
            if (*c == '"' || *c == '\\') *c = '\'';
            if (*c == '\n') *c = ' ';
        }
        std::lock_guard<std::mutex> lk(ev_m_);
        std::fprintf(ev_fp_, "{\"mono_ns\":%llu,\"kind\":\"%s\",\"detail\":\"%s\"}\n",
                     static_cast<unsigned long long>(mono_ns()), kind, detail);
        std::fflush(ev_fp_);
    }

    void stop() {
        if (!enabled_) return;
        running_ = false;
        if (th_.joinable()) th_.join();
        imu.close(); stereo.close(); posecb.close(); vsync.close(); poll.close(); render.close(); fusion.close();
        if (ev_fp_) std::fclose(ev_fp_);
        ev_fp_ = nullptr;
        enabled_ = false;
    }

private:
    void flush_all() {
        imu.flush(); stereo.flush(); posecb.flush(); vsync.flush(); poll.flush(); render.flush(); fusion.flush();
    }
    std::string dir_;
    std::atomic<bool> running_{false};
    bool enabled_ = false;
    std::thread th_;
    std::mutex ev_m_;
    FILE* ev_fp_ = nullptr;
};

// Rutas de las bibliotecas del SDK realmente cargadas (desde /proc/self/maps). Identifica sin ambiguedad
// que libglasses, libcarina_vio y libusb usa el proceso, aunque haya varias versiones instaladas.
static inline std::string loaded_sdk_libs() {
    std::string out;
    FILE* f = std::fopen("/proc/self/maps", "r");
    if (!f) return out;
    char line[1024];
    std::vector<std::string> seen;
    while (std::fgets(line, sizeof(line), f)) {
        const char* p = std::strchr(line, '/');
        if (!p) continue;
        std::string path(p);
        while (!path.empty() && (path.back() == '\n' || path.back() == ' ')) path.pop_back();
        if (path.find("libglasses") == std::string::npos && path.find("libcarina_vio") == std::string::npos &&
            path.find("libusb") == std::string::npos)
            continue;
        if (std::find(seen.begin(), seen.end(), path) != seen.end()) continue;
        seen.push_back(path);
        if (!out.empty()) out += ";";
        out += path;
    }
    std::fclose(f);
    return out;
}

// Estadisticos baratos de una imagen gris u8 (rejilla de paso 8): brillo medio y gradiente medio.
static inline void image_stats(const uint8_t* p, int w, int h, float& mean, float& grad) {
    mean = 0.0f;
    grad = 0.0f;
    if (!p || w < 16 || h < 16) return;
    uint64_t s = 0, g = 0, n = 0;
    for (int y = 8; y < h - 8; y += 8) {
        const uint8_t* row = p + static_cast<size_t>(y) * w;
        const uint8_t* rown = row + w;
        for (int x = 8; x < w - 8; x += 8) {
            int v = row[x];
            s += static_cast<uint64_t>(v);
            g += static_cast<uint64_t>(std::abs(v - row[x + 1]) + std::abs(v - rown[x]));
            ++n;
        }
    }
    if (n) {
        mean = static_cast<float>(s) / n;
        grad = static_cast<float>(g) / n;
    }
}

// Carga sintetica de CPU: n hilos con ciclo de trabajo duty (0..1) en periodos de 10 ms.
class CpuLoad {
public:
    void start(int n, double duty) {
        if (n <= 0 || duty <= 0.0) return;
        running_ = true;
        for (int i = 0; i < n; ++i) {
            ths_.emplace_back([this, duty]() {
                volatile double x = 1.0;
                const auto period = std::chrono::microseconds(10000);
                const auto busy = std::chrono::microseconds(static_cast<int>(10000 * std::min(1.0, duty)));
                while (running_) {
                    auto t0 = std::chrono::steady_clock::now();
                    while (std::chrono::steady_clock::now() - t0 < busy) x = x * 1.0000001 + 0.000001;
                    auto rest = period - (std::chrono::steady_clock::now() - t0);
                    if (rest.count() > 0) std::this_thread::sleep_for(rest);
                }
            });
        }
    }
    void stop() {
        running_ = false;
        for (auto& t : ths_) if (t.joinable()) t.join();
        ths_.clear();
    }

private:
    std::atomic<bool> running_{false};
    std::vector<std::thread> ths_;
};

}  // namespace lab
