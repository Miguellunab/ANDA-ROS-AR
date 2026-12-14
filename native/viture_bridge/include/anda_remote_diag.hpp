// Emisor de diagnostico remoto para ANDA en la UNO Q (solo cabecera, sin dependencias).
//
// Objetivo: sacar de la placa, con la minima carga posible, lo necesario para entender por que Carina pierde el
// seguimiento: imagenes RGB (MJPEG tal cual las entrega el SDK), planos estereo GRAY8 crudos, poses originales y
// fusionadas, IMU, escena de referencias, telemetria de rendimiento y eventos.  Toda la decodificacion,
// composicion y almacenamiento ocurre en el Mac (tools/remote_diag).
//
// Reglas de diseno (el coste en la placa manda):
//   * Sin cliente conectado, cada punto de enganche cuesta una lectura atomica y nada mas.
//   * Los callbacks del SDK solo copian bytes (memcpy) a un buffer reciclado; sin codificar, sin comprimir, sin
//     convertir.  Un hilo propio (SCHED_IDLE en Linux) hace los send() no bloqueantes.
//   * Dos canales TCP: telemetria+control (puerto P) e imagenes (P+1).  Una imagen grande nunca retrasa la pose.
//   * Contrapresion sin bloqueo: si la cola de imagenes pasa de su tope se descarta el cuadro NUEVO y se cuenta.
//     La telemetria tiene su propio tope; si se llena tambien se cuenta.  Nada espera a la red.
//   * Cada fuente se activa/desactiva y se diezma (1 de cada N) desde el Mac en caliente.
//   * Pre-roll: los cuadros que el diezmado se salta se guardan en un anillo acotado (preroll_mb); al perder el
//     seguimiento se vuelcan y se envia a ritmo completo durante burst_s.  Asi se ve el antes y el durante a
//     ritmo nativo sin pagar ese ancho de banda todo el tiempo.
//
// Protocolo v1 (little-endian).  Cada mensaje: cabecera de 20 B + payload.
//   u32 magic 0x31474441 ("ADG1") | u8 type | u8 flags | u16 reserved | u32 payload_len | u64 mono_ns
// mono_ns es CLOCK_MONOTONIC de la placa (el mismo reloj que las trazas del laboratorio Carina).
// Documentacion completa: docs/ANDA_UNOQ_REMOTE_DIAG.md y tools/remote_diag/wire.py (el otro extremo).
#pragma once

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>
#if defined(__linux__)
#include <dirent.h>
#include <sched.h>
#endif

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace anda_diag {

constexpr uint32_t kMagic = 0x31474441u;  // "ADG1"
constexpr int kProto = 1;

enum MsgType : uint8_t {
    T_HELLO = 1,    // JSON, placa -> Mac, al conectar
    T_RGB = 2,      // subcabecera RgbSub + JPEG original del SDK
    T_STEREO = 3,   // subcabecera StereoSub + planos GRAY8 contiguos (L0, R0 segun mascara)
    T_IMU = 4,      // N x ImuRec
    T_POSE = 5,     // PoseRec
    T_SCENE = 6,    // JSON: referencias visuales (quads/lineas) y parametros de render
    T_PERF = 7,     // JSON 1 Hz: CPU, temperatura, memoria, red, hilos, contadores
    T_EVENT = 8,    // JSON: {"kind":..,"detail":..}
    T_POSECB = 9,   // PoseCbRec (callback de pose del VIO, matriz 4x4)
    T_CTRL = 20,    // JSON, Mac -> placa
    T_PING = 21,    // u64 t_mac, Mac -> placa
    T_PONG = 22,    // u64 t_mac, u64 t_placa_rx, u64 t_placa_tx
};

enum Src : uint32_t {
    S_POSE = 1u << 0,
    S_IMU = 1u << 1,
    S_STEREO = 1u << 2,
    S_RGB = 1u << 3,
    S_SCENE = 1u << 4,
    S_PERF = 1u << 5,
    S_EVENTS = 1u << 6,
    S_POSECB = 1u << 7,
    S_ALL = 0xFFu,
};

enum Flag : uint8_t { F_PREROLL = 1, F_BURST = 2 };

#pragma pack(push, 1)
struct RgbSub {
    uint32_t w, h, seq;
    uint64_t sdk_ts_ns;
    uint64_t cb_index;   // contador de callbacks RGB (los huecos = descartes del diezmado o de la cola)
};
struct StereoSub {
    uint32_t w, h;
    double sdk_ts;
    uint32_t mask;       // bit0 = L0, bit1 = R0 (los planos presentes van en ese orden)
    uint32_t pad;
    uint64_t cb_index;   // contador de callbacks estereo
};
struct ImuRec {
    uint64_t mono_ns;
    double sdk_ts;
    float v[6];          // ax ay az gx gy gz tal cual el SDK
};
struct PoseCbRec {
    double sdk_ts;
    float m[16];         // matriz 4x4 por columnas
};
struct PoseRec {         // 256 B; el orden y los tipos los refleja wire.py (POSE_FMT)
    uint64_t t_req_ns, t_done_ns;
    uint64_t gen;
    int32_t rc, status, pred_rc, pred_status;
    float raw[7];          // get_gl_pose, horizonte 0: [px,py,pz,qw,qx,qy,qz] mundo del SDK
    float pred[7];         // get_gl_pose con predict_ms (si se pidio)
    float fused[7];        // fusion espacial al instante de la pose (0 si no hay)
    float rel[7];          // pose relativa que recibe el nucleo
    float render_rel[7];   // pose relativa que dibuja el render
    int32_t fus_mode, fus_valid, fus_flags;
    float dev_mm, dev_deg, innov_mm, innov_deg;
    float speed_mps;
    int32_t lines_visible, drift_suspect, recovery_flags;
    uint64_t imu_count, stereo_count, rgb_count, posecb_count;
};
#pragma pack(pop)
static_assert(sizeof(PoseRec) == 256, "PoseRec debe medir 256 B (wire.py POSE_FMT)");
static_assert(sizeof(ImuRec) == 40, "ImuRec debe medir 40 B");
static_assert(sizeof(RgbSub) == 28 && sizeof(StereoSub) == 32, "subcabeceras");

static inline uint64_t mono_ns() {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
}

struct Options {
    int port = 50060;                 // telemetria y control; las imagenes usan port + 1
    uint32_t allowed = S_ALL & ~S_POSECB;   // fuentes que el Mac puede activar (rgb y estereo arrancan sus camaras)
    uint32_t initial = S_POSE | S_SCENE | S_PERF | S_EVENTS;  // activas al conectar, hasta que el Mac pida otra cosa
    int stereo_div = 3;               // 1 de cada N cuadros estereo
    int rgb_div = 1;
    uint32_t stereo_mask = 3;         // 1 = solo izquierda, 2 = solo derecha, 3 = ambas
    int imu_batch = 25;               // muestras por mensaje IMU
    size_t img_cap = 8u << 20;        // tope de la cola de imagenes (bytes)
    size_t tel_cap = 4u << 20;        // tope de la cola de telemetria
    int preroll_mb = 16;              // anillo de cuadros saltados por el diezmado (0 = sin pre-roll)
    double burst_s = 4.0;             // ritmo completo tras perder el seguimiento
    double scene_hz = 10.0;           // tope de la escena de referencias
    std::string label;                // identificacion libre (rama, commit...) para el HELLO
    std::string extra_hello_json;     // fragmento JSON ya formado: "\"k\":v,..." (sin llaves)
};

namespace detail {

struct Frame { std::vector<uint8_t> d; };
using FramePtr = std::shared_ptr<Frame>;

struct Rec {
    std::vector<uint8_t> head;   // cabecera + subcabecera + payload pequeno
    FramePtr body;               // bytes de imagen (opcional)
    size_t cost() const { return head.size() + (body ? body->d.size() : 0); }
};

class Pool {   // buffers reciclados: sin malloc de 600 kB por cuadro
public:
    FramePtr get(size_t n) {
        std::vector<uint8_t> v;
        {
            std::lock_guard<std::mutex> lk(m_);
            for (size_t i = 0; i < free_.size(); ++i) {
                if (free_[i].capacity() >= n && free_[i].capacity() <= n * 2 + 4096) {
                    v = std::move(free_[i]);
                    free_.erase(free_.begin() + static_cast<long>(i));
                    break;
                }
            }
        }
        v.resize(n);
        Pool* self = this;
        return FramePtr(new Frame{std::move(v)}, [self](Frame* f) {
            self->put(std::move(f->d));
            delete f;
        });
    }
private:
    void put(std::vector<uint8_t>&& v) {
        std::lock_guard<std::mutex> lk(m_);
        if (free_.size() < 24) free_.push_back(std::move(v));
    }
    std::mutex m_;
    std::vector<std::vector<uint8_t>> free_;
};

static inline void put_header(std::vector<uint8_t>& h, uint8_t type, uint8_t flags, uint32_t len, uint64_t ns) {
    h.resize(20);
    std::memcpy(&h[0], &kMagic, 4);
    h[4] = type;
    h[5] = flags;
    h[6] = h[7] = 0;
    std::memcpy(&h[8], &len, 4);
    std::memcpy(&h[12], &ns, 8);
}

static inline void json_escape(std::string& out, const char* s) {
    for (; *s; ++s) {
        unsigned char c = static_cast<unsigned char>(*s);
        if (c == '"' || c == '\\') { out += '\''; }
        else if (c < 0x20) { out += ' '; }
        else out += static_cast<char>(c);
    }
}

// Un canal TCP de un solo cliente, no bloqueante, con cola acotada.
class Channel {
public:
    explicit Channel(size_t cap) : cap_(cap) {}
    void set_cap(size_t c) { cap_ = c; }
    void note_drop() { ++drops_; }
    ~Channel() { close_all(); }

    bool listen_on(int port) {
        lfd_ = socket(AF_INET, SOCK_STREAM, 0);
        if (lfd_ < 0) return false;
        int one = 1;
        setsockopt(lfd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
        sockaddr_in a{};
        a.sin_family = AF_INET;
        a.sin_addr.s_addr = htonl(INADDR_ANY);
        a.sin_port = htons(static_cast<uint16_t>(port));
        if (bind(lfd_, reinterpret_cast<sockaddr*>(&a), sizeof(a)) != 0 || listen(lfd_, 1) != 0) {
            ::close(lfd_);
            lfd_ = -1;
            return false;
        }
        fcntl(lfd_, F_SETFL, fcntl(lfd_, F_GETFL, 0) | O_NONBLOCK);
        return true;
    }
    int lfd() const { return lfd_; }
    int cfd() const { return cfd_; }
    bool connected() const { return connected_.load(std::memory_order_relaxed); }

    // devuelve true si acepto un cliente nuevo (sustituye al anterior)
    bool accept_new() {
        if (lfd_ < 0) return false;
        sockaddr_in pa{};
        socklen_t pl = sizeof(pa);
        int fd = accept(lfd_, reinterpret_cast<sockaddr*>(&pa), &pl);
        if (fd < 0) return false;
        drop_client();
        fcntl(fd, F_SETFL, fcntl(fd, F_GETFL, 0) | O_NONBLOCK);
        int one = 1;
        setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        int sb = 1 << 20;
        setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &sb, sizeof(sb));
#ifdef SO_NOSIGPIPE
        setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif
        char ip[64] = {0};
        inet_ntop(AF_INET, &pa.sin_addr, ip, sizeof(ip));
        peer_ = ip;
        cfd_ = fd;
        connected_.store(true);
        return true;
    }
    void drop_client() {
        if (cfd_ >= 0) ::close(cfd_);
        cfd_ = -1;
        connected_.store(false);
        std::lock_guard<std::mutex> lk(m_);
        q_.clear();
        bytes_ = 0;
        cur_.reset();
        off_ = 0;
        rx_.clear();
    }
    void close_all() {
        drop_client();
        if (lfd_ >= 0) ::close(lfd_);
        lfd_ = -1;
    }
    const std::string& peer() const { return peer_; }

    // Encola.  force: ignora el tope (HELLO, pre-roll acotado por su propio anillo).
    bool enqueue(Rec&& r, bool force = false) {
        if (!connected()) return false;
        const size_t c = r.cost();
        std::lock_guard<std::mutex> lk(m_);
        if (!force && bytes_ + c > cap_) {
            ++drops_;
            return false;
        }
        bytes_ += c;
        q_.push_back(std::move(r));
        return true;
    }
    bool has_output() {
        std::lock_guard<std::mutex> lk(m_);
        return cur_ || !q_.empty();
    }
    // Vuelca lo posible sin bloquear.  false = error/desconexion.
    bool pump() {
        if (cfd_ < 0) return true;
        for (;;) {
            if (!cur_) {
                std::lock_guard<std::mutex> lk(m_);
                if (q_.empty()) return true;
                cur_ = std::make_unique<Rec>(std::move(q_.front()));
                q_.pop_front();
                off_ = 0;
            }
            const size_t hs = cur_->head.size();
            const size_t bs = cur_->body ? cur_->body->d.size() : 0;
            const size_t total = hs + bs;
            while (off_ < total) {
                const uint8_t* p;
                size_t n;
                if (off_ < hs) { p = cur_->head.data() + off_; n = hs - off_; }
                else { p = cur_->body->d.data() + (off_ - hs); n = total - off_; }
                ssize_t w = ::send(cfd_, p, n, MSG_DONTWAIT | MSG_NOSIGNAL_FLAG());
                if (w > 0) { off_ += static_cast<size_t>(w); bytes_sent_ += static_cast<uint64_t>(w); continue; }
                if (w < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return true;
                if (w < 0 && errno == EINTR) continue;
                return false;
            }
            {
                std::lock_guard<std::mutex> lk(m_);
                bytes_ -= std::min(bytes_, total);
            }
            cur_.reset();
        }
    }
    // Lee lo recibido y devuelve mensajes completos (type, payload).
    bool read_msgs(std::vector<std::pair<uint8_t, std::vector<uint8_t>>>& out, uint64_t& rx_ns) {
        if (cfd_ < 0) return true;
        uint8_t buf[4096];
        for (;;) {
            ssize_t n = ::recv(cfd_, buf, sizeof(buf), MSG_DONTWAIT);
            if (n > 0) { rx_.insert(rx_.end(), buf, buf + n); rx_ns = mono_ns(); continue; }
            if (n == 0) return false;
            if (errno == EAGAIN || errno == EWOULDBLOCK) break;
            if (errno == EINTR) continue;
            return false;
        }
        size_t pos = 0;
        while (rx_.size() - pos >= 20) {
            uint32_t magic, len;
            std::memcpy(&magic, &rx_[pos], 4);
            std::memcpy(&len, &rx_[pos + 8], 4);
            if (magic != kMagic || len > (1u << 20)) return false;
            if (rx_.size() - pos < 20 + len) break;
            out.emplace_back(rx_[pos + 4], std::vector<uint8_t>(rx_.begin() + static_cast<long>(pos) + 20,
                                                                  rx_.begin() + static_cast<long>(pos) + 20 + len));
            pos += 20 + len;
        }
        rx_.erase(rx_.begin(), rx_.begin() + static_cast<long>(pos));
        return true;
    }
    uint64_t drops() const { return drops_.load(); }
    uint64_t bytes_sent() const { return bytes_sent_.load(); }
    size_t queued_bytes() {
        std::lock_guard<std::mutex> lk(m_);
        return bytes_;
    }

private:
    static constexpr int MSG_NOSIGNAL_FLAG() {
#ifdef MSG_NOSIGNAL
        return MSG_NOSIGNAL;
#else
        return 0;
#endif
    }
    size_t cap_;
    int lfd_ = -1, cfd_ = -1;
    std::atomic<bool> connected_{false};
    std::string peer_;
    std::mutex m_;
    std::deque<Rec> q_;
    size_t bytes_ = 0;
    std::unique_ptr<Rec> cur_;
    size_t off_ = 0;
    std::vector<uint8_t> rx_;
    std::atomic<uint64_t> drops_{0};
    std::atomic<uint64_t> bytes_sent_{0};
};

}  // namespace detail

class Streamer {
public:
    // Fragmento JSON adicional para PERF (contadores del binario): "\"k\":v,..." sin llaves.
    std::function<std::string()> perf_extra;
    // Ordenes del Mac que afectan a la app: "spatial_fusion" (valor 0/1) y "mark" (se registra como evento).
    std::function<void(const std::string& cmd, double value)> on_command;

    Streamer() : tel_(4u << 20), bulk_(8u << 20) {}
    ~Streamer() { stop(); }

    bool start(const Options& o) {
        opt_ = o;
        tel_.set_cap(o.tel_cap);
        bulk_.set_cap(o.img_cap);
        return start_impl();
    }
    void stop() {
        if (!running_.exchange(false)) return;
        wake();
        if (th_.joinable()) th_.join();
        tel_.close_all();
        bulk_.close_all();
        if (wake_fd_[0] >= 0) { ::close(wake_fd_[0]); ::close(wake_fd_[1]); wake_fd_[0] = wake_fd_[1] = -1; }
    }
    bool running() const { return running_.load(); }

    // ---- consultas baratas para los puntos de enganche (una lectura atomica)
    bool want(Src s) const {
        return tel_.connected() && (enabled_.load(std::memory_order_relaxed) & s) != 0;
    }
    void push_pose(const PoseRec& p, uint64_t sample_ns) {
        if (!want(S_POSE)) return;
        detail::Rec r;
        detail::put_header(r.head, T_POSE, 0, sizeof(PoseRec), sample_ns);
        r.head.insert(r.head.end(), reinterpret_cast<const uint8_t*>(&p), reinterpret_cast<const uint8_t*>(&p) + sizeof(p));
        send_tel(std::move(r));
    }
    // Estado del seguimiento en cada consulta de pose: emite eventos de transicion y dispara la rafaga.
    void note_tracking(bool ok, uint64_t ns, const char* why) {
        bool prev = tracking_ok_.exchange(ok);
        if (first_track_) { first_track_ = false; last_change_ns_ = ns; return; }
        if (prev == ok) return;
        const double dur = static_cast<double>(ns - last_change_ns_) * 1e-9;
        last_change_ns_ = ns;
        if (!ok) {
            event_at(ns, "TRACK_LOST", "tras %.2f s de seguimiento (%s)", dur, why ? why : "");
            trigger_burst(ns);
        } else {
            event_at(ns, "TRACK_OK", "recuperado tras %.2f s sin seguimiento", dur);
        }
    }
    void push_imu(uint64_t ns, double sdk_ts, const float* v6) {
        if (!want(S_IMU)) return;
        ImuRec r{ns, sdk_ts, {v6[0], v6[1], v6[2], v6[3], v6[4], v6[5]}};
        std::lock_guard<std::mutex> lk(imu_m_);
        imu_buf_.push_back(r);
        if (imu_buf_.size() >= static_cast<size_t>(std::max(1, opt_.imu_batch))) flush_imu_locked();
    }
    void push_posecb(uint64_t ns, double sdk_ts, const float* m16) {
        if (!want(S_POSECB)) return;
        PoseCbRec p{sdk_ts, {}};
        std::memcpy(p.m, m16, sizeof(p.m));
        detail::Rec r;
        detail::put_header(r.head, T_POSECB, 0, sizeof(p), ns);
        r.head.insert(r.head.end(), reinterpret_cast<const uint8_t*>(&p), reinterpret_cast<const uint8_t*>(&p) + sizeof(p));
        send_tel(std::move(r));
    }
    // l0/r0 solo son validos durante el callback: aqui se copian (unico coste) y no se vuelven a tocar en la placa.
    void push_stereo(uint64_t ns, double sdk_ts, int w, int h, const char* l0, const char* r0) {
        const uint64_t idx = ++stereo_cb_;
        if (!bulk_.connected() || !tel_.connected()) return;
        const bool en = (enabled_.load(std::memory_order_relaxed) & S_STEREO) != 0;
        const bool burst = ns < burst_until_ns_.load(std::memory_order_relaxed);
        const int div = burst ? 1 : std::max(1, stereo_div_.load());
        const bool send_now = en && (idx % static_cast<uint64_t>(div) == 0);
        if (!send_now && (!en || opt_.preroll_mb <= 0)) return;
        if (w <= 0 || h <= 0 || !l0 || !r0) return;
        const uint32_t mask = stereo_mask_.load() & 3u;
        const size_t plane = static_cast<size_t>(w) * static_cast<size_t>(h);
        const size_t nplanes = (mask & 1u ? 1 : 0) + (mask & 2u ? 1 : 0);
        if (nplanes == 0) return;
        if (send_now && bulk_.queued_bytes() + plane * nplanes > opt_.img_cap) { bulk_.note_drop(); return; }
        detail::Rec r;
        const uint8_t fl = static_cast<uint8_t>((burst ? F_BURST : 0) | (send_now ? 0 : F_PREROLL));
        detail::put_header(r.head, T_STEREO, fl, static_cast<uint32_t>(sizeof(StereoSub) + plane * nplanes), ns);
        StereoSub s{static_cast<uint32_t>(w), static_cast<uint32_t>(h), sdk_ts, mask, 0, idx};
        r.head.insert(r.head.end(), reinterpret_cast<const uint8_t*>(&s), reinterpret_cast<const uint8_t*>(&s) + sizeof(s));
        r.body = pool_.get(plane * nplanes);
        uint8_t* dst = r.body->d.data();
        if (mask & 1u) { std::memcpy(dst, l0, plane); dst += plane; }
        if (mask & 2u) { std::memcpy(dst, r0, plane); }
        route_image(std::move(r), send_now);
    }
    void push_rgb(uint64_t ns, uint32_t w, uint32_t h, uint32_t seq, uint64_t sdk_ts_ns, const uint8_t* data, size_t size) {
        const uint64_t idx = ++rgb_cb_;
        if (!bulk_.connected() || !tel_.connected() || !data || size == 0) return;
        const bool en = (enabled_.load(std::memory_order_relaxed) & S_RGB) != 0;
        const bool burst = ns < burst_until_ns_.load(std::memory_order_relaxed);
        const int div = burst ? 1 : std::max(1, rgb_div_.load());
        const bool send_now = en && (idx % static_cast<uint64_t>(div) == 0);
        if (!send_now && (!en || opt_.preroll_mb <= 0)) return;
        if (send_now && bulk_.queued_bytes() + size > opt_.img_cap) { bulk_.note_drop(); return; }
        detail::Rec r;
        const uint8_t fl = static_cast<uint8_t>((burst ? F_BURST : 0) | (send_now ? 0 : F_PREROLL));
        detail::put_header(r.head, T_RGB, fl, static_cast<uint32_t>(sizeof(RgbSub) + size), ns);
        RgbSub s{w, h, seq, sdk_ts_ns, idx};
        r.head.insert(r.head.end(), reinterpret_cast<const uint8_t*>(&s), reinterpret_cast<const uint8_t*>(&s) + sizeof(s));
        r.body = pool_.get(size);
        std::memcpy(r.body->d.data(), data, size);
        route_image(std::move(r), send_now);
    }
    // JSON ya formado (escena).  Limita la frecuencia con scene_hz.
    void push_scene(uint64_t ns, const std::string& json, bool force = false) {
        if (!want(S_SCENE)) return;
        if (!force && static_cast<double>(ns - last_scene_ns_) * 1e-9 < 1.0 / std::max(0.5, opt_.scene_hz)) return;
        last_scene_ns_ = ns;
        {
            std::lock_guard<std::mutex> lk(scene_m_);
            last_scene_ = json;
        }
        send_json(T_SCENE, ns, json);
    }
    void event(const char* kind, const char* fmt, ...) __attribute__((format(printf, 3, 4))) {
        if (!want(S_EVENTS)) return;
        char d[600];
        va_list ap;
        va_start(ap, fmt);
        std::vsnprintf(d, sizeof(d), fmt, ap);
        va_end(ap);
        emit_event(mono_ns(), kind, d);
    }
    void event_at(uint64_t ns, const char* kind, const char* fmt, ...) __attribute__((format(printf, 4, 5))) {
        if (!want(S_EVENTS)) return;
        char d[600];
        va_list ap;
        va_start(ap, fmt);
        std::vsnprintf(d, sizeof(d), fmt, ap);
        va_end(ap);
        emit_event(ns, kind, d);
    }
    void trigger_burst(uint64_t ns) {
        if (opt_.burst_s <= 0) return;
        burst_until_ns_.store(ns + static_cast<uint64_t>(opt_.burst_s * 1e9));
        // vuelca el anillo (cuadros que el diezmado se salto) a la cola de imagenes
        std::deque<detail::Rec> out;
        {
            std::lock_guard<std::mutex> lk(ring_m_);
            out.swap(ring_);
            ring_bytes_ = 0;
        }
        const size_t n = out.size();
        for (auto& r : out) bulk_.enqueue(std::move(r), true);
        if (n) event_at(ns, "PREROLL", "%zu cuadros previos enviados a ritmo nativo", n);
        wake();
    }
    uint32_t enabled() const { return enabled_.load(); }

private:
    bool start_impl() {
        enabled_.store(opt_.initial & opt_.allowed);
        stereo_div_.store(std::max(1, opt_.stereo_div));
        rgb_div_.store(std::max(1, opt_.rgb_div));
        stereo_mask_.store(opt_.stereo_mask ? opt_.stereo_mask : 3u);
        if (pipe(wake_fd_) != 0) return false;
        fcntl(wake_fd_[0], F_SETFL, fcntl(wake_fd_[0], F_GETFL, 0) | O_NONBLOCK);
        fcntl(wake_fd_[1], F_SETFL, fcntl(wake_fd_[1], F_GETFL, 0) | O_NONBLOCK);
        if (!tel_.listen_on(opt_.port) || !bulk_.listen_on(opt_.port + 1)) {
            std::fprintf(stderr, "anda_diag: no se pudo abrir los puertos %d/%d (errno=%d)\n", opt_.port, opt_.port + 1, errno);
            return false;
        }
        running_.store(true);
        th_ = std::thread([this] { loop(); });
        return true;
    }

    void wake() {
        if (wake_fd_[1] >= 0) { char c = 1; ssize_t r = ::write(wake_fd_[1], &c, 1); (void)r; }
    }
    void send_tel(detail::Rec&& r) {
        bool was_idle = !tel_.has_output();
        if (!tel_.enqueue(std::move(r))) return;
        if (was_idle) wake();
    }
    void send_json(uint8_t type, uint64_t ns, const std::string& j) {
        detail::Rec r;
        detail::put_header(r.head, type, 0, static_cast<uint32_t>(j.size()), ns);
        r.head.insert(r.head.end(), j.begin(), j.end());
        send_tel(std::move(r));
    }
    void emit_event(uint64_t ns, const char* kind, const char* detail_txt) {
        std::string j = "{\"kind\":\"";
        detail::json_escape(j, kind);
        j += "\",\"detail\":\"";
        detail::json_escape(j, detail_txt);
        j += "\"}";
        send_json(T_EVENT, ns, j);
    }
    void flush_imu_locked() {
        if (imu_buf_.empty()) return;
        detail::Rec r;
        const size_t bytes = imu_buf_.size() * sizeof(ImuRec);
        detail::put_header(r.head, T_IMU, 0, static_cast<uint32_t>(bytes), imu_buf_.back().mono_ns);
        r.head.insert(r.head.end(), reinterpret_cast<const uint8_t*>(imu_buf_.data()),
                      reinterpret_cast<const uint8_t*>(imu_buf_.data()) + bytes);
        imu_buf_.clear();
        send_tel(std::move(r));
    }
    void route_image(detail::Rec&& r, bool send_now) {
        if (send_now) {
            bool was_idle = !bulk_.has_output();
            if (bulk_.enqueue(std::move(r)) && was_idle) wake();
            return;
        }
        // pre-roll: anillo acotado por bytes (cuadros que el diezmado se salta)
        const size_t budget = static_cast<size_t>(opt_.preroll_mb) << 20;
        std::lock_guard<std::mutex> lk(ring_m_);
        ring_bytes_ += r.cost();
        ring_.push_back(std::move(r));
        while (ring_bytes_ > budget && !ring_.empty()) {
            ring_bytes_ -= std::min(ring_bytes_, ring_.front().cost());
            ring_.pop_front();
        }
    }

    void on_connect() {
        std::string j = "{\"proto\":" + std::to_string(kProto) + ",\"label\":\"";
        detail::json_escape(j, opt_.label.c_str());
        j += "\",\"mono_ns\":" + std::to_string(mono_ns());
        j += ",\"allowed\":" + std::to_string(opt_.allowed) + ",\"enabled\":" + std::to_string(enabled_.load());
        j += ",\"stereo_div\":" + std::to_string(stereo_div_.load()) + ",\"rgb_div\":" + std::to_string(rgb_div_.load());
        j += ",\"stereo_mask\":" + std::to_string(stereo_mask_.load());
        j += ",\"preroll_mb\":" + std::to_string(opt_.preroll_mb) + ",\"burst_s\":" + std::to_string(opt_.burst_s);
        j += ",\"img_cap\":" + std::to_string(opt_.img_cap) + ",\"imu_batch\":" + std::to_string(opt_.imu_batch);
        char host[128] = {0};
        gethostname(host, sizeof(host) - 1);
        j += ",\"host\":\"";
        detail::json_escape(j, host);
        j += "\",\"pid\":" + std::to_string(static_cast<long>(getpid()));
        if (!opt_.extra_hello_json.empty()) j += "," + opt_.extra_hello_json;
        j += "}";
        detail::Rec r;
        detail::put_header(r.head, T_HELLO, 0, static_cast<uint32_t>(j.size()), mono_ns());
        r.head.insert(r.head.end(), j.begin(), j.end());
        tel_.enqueue(std::move(r), true);
        std::string sc;
        {
            std::lock_guard<std::mutex> lk(scene_m_);
            sc = last_scene_;
        }
        if (!sc.empty()) send_json(T_SCENE, mono_ns(), sc);
    }

    // minimo de JSON de ordenes: busca "clave":numero / "clave":"texto" sin dependencias
    static bool jnum(const std::string& s, const char* key, double& out) {
        std::string k = std::string("\"") + key + "\"";
        size_t p = s.find(k);
        if (p == std::string::npos) return false;
        p = s.find(':', p);
        if (p == std::string::npos) return false;
        out = std::atof(s.c_str() + p + 1);
        return true;
    }
    static bool jstr(const std::string& s, const char* key, std::string& out) {
        std::string k = std::string("\"") + key + "\"";
        size_t p = s.find(k);
        if (p == std::string::npos) return false;
        p = s.find('"', s.find(':', p) + 1);
        if (p == std::string::npos) return false;
        size_t e = s.find('"', p + 1);
        if (e == std::string::npos) return false;
        out = s.substr(p + 1, e - p - 1);
        return true;
    }
    void handle_ctrl(const std::string& s) {
        double v;
        if (jnum(s, "sources", v)) {
            uint32_t m = static_cast<uint32_t>(v) & opt_.allowed;
            enabled_.store(m);
            event("DIAG_SOURCES", "fuentes activas=0x%02x", m);
        }
        if (jnum(s, "stereo_div", v)) stereo_div_.store(std::max(1, static_cast<int>(v)));
        if (jnum(s, "rgb_div", v)) rgb_div_.store(std::max(1, static_cast<int>(v)));
        if (jnum(s, "stereo_mask", v)) stereo_mask_.store(static_cast<uint32_t>(v) & 3u);
        if (jnum(s, "burst_s", v)) opt_.burst_s = v;
        if (jnum(s, "burst_now", v) && v > 0) trigger_burst(mono_ns());
        std::string cmd;
        if (jstr(s, "cmd", cmd)) {
            double val = 0;
            jnum(s, "value", val);
            std::string text;
            if (cmd == "mark") {
                jstr(s, "text", text);
                event("MARK", "%s", text.c_str());
                trigger_burst(mono_ns());
            } else if (on_command) {
                on_command(cmd, val);
            }
        }
    }

    // ---- telemetria de rendimiento (solo lectura de /proc; en Mac los ficheros no existen y se omiten)
    struct CpuTimes { uint64_t user = 0, nice = 0, sys = 0, idle = 0, iow = 0, irq = 0, sirq = 0, steal = 0;
        uint64_t total() const { return user + nice + sys + idle + iow + irq + sirq + steal; }
        uint64_t busy() const { return total() - idle - iow; } };
    static bool read_file(const char* path, std::string& out) {
        std::ifstream f(path);
        if (!f) return false;
        std::ostringstream ss;
        ss << f.rdbuf();
        out = ss.str();
        return true;
    }
    std::string build_perf() {
        std::string j = "{";
        char b[256];
        std::snprintf(b, sizeof(b), "\"mono_ns\":%llu", static_cast<unsigned long long>(mono_ns()));
        j += b;
        std::string txt;
        // CPU por nucleo
        if (read_file("/proc/stat", txt)) {
            std::map<int, CpuTimes> now_t;
            std::istringstream is(txt);
            std::string line;
            while (std::getline(is, line)) {
                if (line.rfind("cpu", 0) != 0) break;
                int id = -1;
                size_t sp = line.find(' ');
                std::string name = line.substr(0, sp);
                if (name != "cpu") id = std::atoi(name.c_str() + 3);
                CpuTimes t;
                std::sscanf(line.c_str() + sp, "%lu %lu %lu %lu %lu %lu %lu %lu", reinterpret_cast<unsigned long*>(&t.user),
                            reinterpret_cast<unsigned long*>(&t.nice), reinterpret_cast<unsigned long*>(&t.sys),
                            reinterpret_cast<unsigned long*>(&t.idle), reinterpret_cast<unsigned long*>(&t.iow),
                            reinterpret_cast<unsigned long*>(&t.irq), reinterpret_cast<unsigned long*>(&t.sirq),
                            reinterpret_cast<unsigned long*>(&t.steal));
                now_t[id] = t;
            }
            j += ",\"cpu\":[";
            bool first = true;
            for (auto& kv : now_t) {
                if (kv.first < 0) continue;
                auto it = prev_cpu_.find(kv.first);
                double pct = -1;
                if (it != prev_cpu_.end()) {
                    uint64_t dt = kv.second.total() - it->second.total();
                    uint64_t db = kv.second.busy() - it->second.busy();
                    if (dt > 0) pct = 100.0 * static_cast<double>(db) / static_cast<double>(dt);
                }
                std::snprintf(b, sizeof(b), "%s%.1f", first ? "" : ",", pct);
                j += b;
                first = false;
            }
            j += "]";
            prev_cpu_ = now_t;
        }
        // proceso y sus hilos
        const uint64_t tnow = mono_ns();
#if defined(__linux__)
        const double hz = static_cast<double>(sysconf(_SC_CLK_TCK));
        const double wall = prev_perf_ns_ ? static_cast<double>(tnow - prev_perf_ns_) * 1e-9 : 0.0;
        {
            std::map<int, std::pair<std::string, uint64_t>> th_now;
            if (DIR* d = opendir("/proc/self/task")) {
                while (dirent* e = readdir(d)) {
                    if (e->d_name[0] == '.') continue;
                    std::string p = std::string("/proc/self/task/") + e->d_name + "/stat";
                    std::string s;
                    if (!read_file(p.c_str(), s)) continue;
                    size_t l = s.find('('), r = s.rfind(')');
                    if (l == std::string::npos || r == std::string::npos) continue;
                    std::string comm = s.substr(l + 1, r - l - 1);
                    unsigned long ut = 0, st = 0;
                    std::sscanf(s.c_str() + r + 2, "%*c %*d %*d %*d %*d %*d %*u %*u %*u %*u %*u %lu %lu", &ut, &st);
                    th_now[std::atoi(e->d_name)] = {comm, ut + st};
                }
                closedir(d);
            }
            std::vector<std::pair<double, std::string>> hot;
            double proc = 0;
            for (auto& kv : th_now) {
                auto it = prev_thr_.find(kv.first);
                if (it == prev_thr_.end() || wall <= 0) continue;
                double pct = 100.0 * static_cast<double>(kv.second.second - it->second.second) / hz / wall;
                proc += pct;
                if (pct >= 0.5) hot.emplace_back(pct, kv.second.first + "/" + std::to_string(kv.first));
            }
            prev_thr_ = th_now;
            std::sort(hot.rbegin(), hot.rend());
            std::snprintf(b, sizeof(b), ",\"proc_cpu\":%.1f,\"threads\":[", proc);
            j += b;
            for (size_t i = 0; i < hot.size() && i < 8; ++i) {
                std::string nm;
                detail::json_escape(nm, hot[i].second.c_str());
                std::snprintf(b, sizeof(b), "%s[\"%s\",%.1f]", i ? "," : "", nm.c_str(), hot[i].first);
                j += b;
            }
            j += "]";
            // otros procesos: los de mayor CPU (el nucleo Python, el visor...)
            std::map<int, std::pair<std::string, uint64_t>> pr_now;
            if (DIR* d = opendir("/proc")) {
                while (dirent* e = readdir(d)) {
                    if (e->d_name[0] < '0' || e->d_name[0] > '9') continue;
                    std::string s;
                    std::string p = std::string("/proc/") + e->d_name + "/stat";
                    if (!read_file(p.c_str(), s)) continue;
                    size_t l = s.find('('), r = s.rfind(')');
                    if (l == std::string::npos || r == std::string::npos) continue;
                    unsigned long ut = 0, st = 0;
                    std::sscanf(s.c_str() + r + 2, "%*c %*d %*d %*d %*d %*d %*u %*u %*u %*u %*u %lu %lu", &ut, &st);
                    pr_now[std::atoi(e->d_name)] = {s.substr(l + 1, r - l - 1), ut + st};
                }
                closedir(d);
            }
            std::vector<std::pair<double, std::string>> top;
            for (auto& kv : pr_now) {
                auto it = prev_proc_.find(kv.first);
                if (it == prev_proc_.end() || wall <= 0 || kv.first == getpid()) continue;
                double pct = 100.0 * static_cast<double>(kv.second.second - it->second.second) / hz / wall;
                if (pct >= 1.0) top.emplace_back(pct, kv.second.first + "/" + std::to_string(kv.first));
            }
            prev_proc_ = pr_now;
            std::sort(top.rbegin(), top.rend());
            j += ",\"others\":[";
            for (size_t i = 0; i < top.size() && i < 5; ++i) {
                std::string nm;
                detail::json_escape(nm, top[i].second.c_str());
                std::snprintf(b, sizeof(b), "%s[\"%s\",%.1f]", i ? "," : "", nm.c_str(), top[i].first);
                j += b;
            }
            j += "]";
        }
#endif
        prev_perf_ns_ = tnow;
        // temperatura (la mas alta de las zonas) y frecuencia
        double tmax = -1;
        for (int z = 0; z < 8; ++z) {
            std::string s;
            char p[96];
            std::snprintf(p, sizeof(p), "/sys/class/thermal/thermal_zone%d/temp", z);
            if (!read_file(p, s)) continue;
            tmax = std::max(tmax, std::atof(s.c_str()) / 1000.0);
        }
        if (tmax >= 0) { std::snprintf(b, sizeof(b), ",\"temp_c\":%.1f", tmax); j += b; }
        std::string s;
        if (read_file("/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq", s)) {
            std::snprintf(b, sizeof(b), ",\"freq_mhz\":%.0f", std::atof(s.c_str()) / 1000.0);
            j += b;
        }
        if (read_file("/proc/meminfo", s)) {
            long tot = 0, av = 0, sw_t = 0, sw_f = 0;
            std::istringstream is(s);
            std::string k, u;
            long v;
            while (is >> k >> v >> u) {
                if (k == "MemTotal:") tot = v;
                else if (k == "MemAvailable:") av = v;
                else if (k == "SwapTotal:") sw_t = v;
                else if (k == "SwapFree:") sw_f = v;
            }
            std::snprintf(b, sizeof(b), ",\"mem_avail_mb\":%ld,\"mem_total_mb\":%ld,\"swap_used_mb\":%ld", av / 1024, tot / 1024,
                          (sw_t - sw_f) / 1024);
            j += b;
        }
        if (read_file("/proc/loadavg", s)) {
            std::snprintf(b, sizeof(b), ",\"load1\":%.2f", std::atof(s.c_str()));
            j += b;
        }
        // red: bytes de wlan0 y calidad/nivel de senal
        if (read_file("/proc/net/dev", s)) {
            std::istringstream is(s);
            std::string line;
            while (std::getline(is, line)) {
                size_t c = line.find(':');
                if (c == std::string::npos) continue;
                std::string ifn = line.substr(0, c);
                ifn.erase(0, ifn.find_first_not_of(' '));
                if (ifn != "wlan0") continue;
                unsigned long long rb = 0, rp = 0, re = 0, rd = 0, tb = 0, tp = 0, te = 0, td = 0, x;
                std::sscanf(line.c_str() + c + 1, "%llu %llu %llu %llu %llu %llu %llu %llu %llu %llu %llu %llu", &rb, &rp, &re, &rd,
                            &x, &x, &x, &x, &tb, &tp, &te, &td);
                std::snprintf(b, sizeof(b), ",\"net\":{\"rx_bytes\":%llu,\"tx_bytes\":%llu,\"tx_err\":%llu,\"tx_drop\":%llu}", rb, tb, te, td);
                j += b;
            }
        }
        if (read_file("/proc/net/wireless", s)) {
            std::istringstream is(s);
            std::string line;
            while (std::getline(is, line)) {
                size_t c = line.find("wlan0:");
                if (c == std::string::npos) continue;
                double q = 0, lvl = 0;
                std::sscanf(line.c_str() + c + 6, "%*d %lf %lf", &q, &lvl);
                std::snprintf(b, sizeof(b), ",\"wifi\":{\"link\":%.0f,\"level_dbm\":%.0f}", q, lvl);
                j += b;
            }
        }
        // estado del propio emisor: cuanto cuesta y que se pierde
        std::snprintf(b, sizeof(b),
                      ",\"diag\":{\"enabled\":%u,\"stereo_div\":%d,\"rgb_div\":%d,\"tel_drops\":%llu,\"img_drops\":%llu,"
                      "\"tel_bytes\":%llu,\"img_bytes\":%llu,\"tel_q\":%zu,\"img_q\":%zu,\"ring_kb\":%zu,\"burst\":%d,"
                      "\"stereo_cb\":%llu,\"rgb_cb\":%llu}",
                      enabled_.load(), stereo_div_.load(), rgb_div_.load(),
                      static_cast<unsigned long long>(tel_.drops()), static_cast<unsigned long long>(bulk_.drops()),
                      static_cast<unsigned long long>(tel_.bytes_sent()), static_cast<unsigned long long>(bulk_.bytes_sent()),
                      tel_.queued_bytes(), bulk_.queued_bytes(), ring_kb(),
                      mono_ns() < burst_until_ns_.load() ? 1 : 0,
                      static_cast<unsigned long long>(stereo_cb_.load()), static_cast<unsigned long long>(rgb_cb_.load()));
        j += b;
        if (perf_extra) {
            std::string e = perf_extra();
            if (!e.empty()) j += ",\"app\":{" + e + "}";
        }
        j += "}";
        return j;
    }
    size_t ring_kb() {
        std::lock_guard<std::mutex> lk(ring_m_);
        return ring_bytes_ >> 10;
    }

    void loop() {
#if defined(__linux__)
        sched_param sp{};
        sp.sched_priority = 0;
        sched_setscheduler(0, SCHED_IDLE, &sp);   // el emisor nunca compite con el SDK ni el render
#endif
        uint64_t next_perf = mono_ns() + 1000000000ULL;
        while (running_.load()) {
            pollfd fds[5];
            int n = 0;
            fds[n++] = {wake_fd_[0], POLLIN, 0};
            fds[n++] = {tel_.lfd(), POLLIN, 0};
            fds[n++] = {bulk_.lfd(), POLLIN, 0};
            const int ti = n;
            fds[n++] = {tel_.cfd(), static_cast<short>(POLLIN | (tel_.has_output() ? POLLOUT : 0)), 0};
            const int bi = n;
            fds[n++] = {bulk_.cfd(), static_cast<short>(POLLIN | (bulk_.has_output() ? POLLOUT : 0)), 0};
            ::poll(fds, static_cast<nfds_t>(n), 25);
            if (fds[0].revents & POLLIN) { char buf[64]; while (::read(wake_fd_[0], buf, sizeof(buf)) > 0) {} }
            if (tel_.accept_new()) {
                std::fprintf(stderr, "anda_diag: cliente de telemetria %s\n", tel_.peer().c_str());
                tracking_ok_.store(true);
                first_track_ = true;
                on_connect();
            }
            if (bulk_.accept_new()) std::fprintf(stderr, "anda_diag: cliente de imagenes %s\n", bulk_.peer().c_str());
            (void)ti; (void)bi;
            {
                std::lock_guard<std::mutex> lk(imu_m_);
                if (!imu_buf_.empty() && (mono_ns() - imu_buf_.front().mono_ns) > 30000000ULL) flush_imu_locked();
            }
            std::vector<std::pair<uint8_t, std::vector<uint8_t>>> msgs;
            uint64_t rx_ns = 0;
            if (!tel_.read_msgs(msgs, rx_ns)) { drop_telemetry(); }
            for (auto& m : msgs) {
                if (m.first == T_PING && m.second.size() >= 8) {
                    uint8_t body[24];
                    std::memcpy(body, m.second.data(), 8);
                    const uint64_t tx = mono_ns();
                    std::memcpy(body + 8, &rx_ns, 8);
                    std::memcpy(body + 16, &tx, 8);
                    detail::Rec r;
                    detail::put_header(r.head, T_PONG, 0, 24, tx);
                    r.head.insert(r.head.end(), body, body + 24);
                    tel_.enqueue(std::move(r), true);
                } else if (m.first == T_CTRL) {
                    handle_ctrl(std::string(m.second.begin(), m.second.end()));
                }
            }
            std::vector<std::pair<uint8_t, std::vector<uint8_t>>> junk;
            if (!bulk_.read_msgs(junk, rx_ns)) bulk_.drop_client();
            if (!tel_.pump()) drop_telemetry();
            if (!bulk_.pump()) bulk_.drop_client();
            const uint64_t now = mono_ns();
            if (now >= next_perf) {
                next_perf = now + 1000000000ULL;
                if (want(S_PERF)) send_json(T_PERF, now, build_perf());
            }
        }
    }
    void drop_telemetry() {
        tel_.drop_client();
        bulk_.drop_client();   // sin telemetria no hay sesion: las imagenes se detienen tambien
        std::lock_guard<std::mutex> lk(ring_m_);
        ring_.clear();
        ring_bytes_ = 0;
    }

    Options opt_;
    detail::Channel tel_, bulk_;
    detail::Pool pool_;
    std::thread th_;
    std::atomic<bool> running_{false};
    int wake_fd_[2] = {-1, -1};
    std::atomic<uint32_t> enabled_{0};
    std::atomic<int> stereo_div_{3}, rgb_div_{1};
    std::atomic<uint32_t> stereo_mask_{3};
    std::atomic<uint64_t> burst_until_ns_{0};
    std::atomic<uint64_t> stereo_cb_{0}, rgb_cb_{0};
    std::atomic<bool> tracking_ok_{true};
    bool first_track_ = true;
    uint64_t last_change_ns_ = 0;
    uint64_t last_scene_ns_ = 0;
    std::mutex scene_m_;
    std::string last_scene_;
    std::mutex imu_m_;
    std::vector<ImuRec> imu_buf_;
    std::mutex ring_m_;
    std::deque<detail::Rec> ring_;
    size_t ring_bytes_ = 0;
    std::map<int, CpuTimes> prev_cpu_;
    std::map<int, std::pair<std::string, uint64_t>> prev_thr_, prev_proc_;
    uint64_t prev_perf_ns_ = 0;
};

}  // namespace anda_diag
