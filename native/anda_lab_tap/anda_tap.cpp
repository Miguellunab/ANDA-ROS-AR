// Derivación para ANDA LAB entre la app y anda_engine.
// Se usa como --lite-engine: reenvía tal cual la entrada (IMU y estéreo, protocolo de stream.h) al motor real
// (ANDA_LAB_ENGINE, mismos argumentos; su salida va directa a la app) y copia cada paquete a la FIFO ANDA_LAB_TAP
// mientras haya un grabador leyéndola. La copia va en otro hilo con cola acotada: si el grabador se atrasa se
// pierden imágenes de la grabación, nunca se frena el motor.
#include <fcntl.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <mutex>
#include <thread>
#include <vector>

#include "../../research/anda_vio/stream.h"

static std::mutex g_m;
static std::condition_variable g_cv;
static std::deque<std::vector<uint8_t>> g_q;
static size_t g_bytes = 0;
static bool g_open = false;
static long g_dropped = 0;

static bool write_all(int fd, const uint8_t *d, size_t n) {
    while (n) {
        const ssize_t w = write(fd, d, n);
        if (w < 0 && errno == EINTR) continue;
        if (w <= 0) return false;
        d += w, n -= (size_t)w;
    }
    return true;
}

static void tap_thread(const char *path) {
    for (;;) {
        const int fd = open(path, O_WRONLY);  // espera a que haya un grabador
        if (fd < 0) return;
        {
            std::lock_guard<std::mutex> l(g_m);
            g_open = true;
        }
        for (;;) {
            std::vector<uint8_t> p;
            {
                std::unique_lock<std::mutex> l(g_m);
                g_cv.wait(l, [] { return !g_q.empty(); });
                p = std::move(g_q.front());
                g_q.pop_front();
                g_bytes -= p.size();
            }
            if (!write_all(fd, p.data(), p.size())) break;  // el grabador se cerró
        }
        std::lock_guard<std::mutex> l(g_m);
        g_open = false;
        g_q.clear();
        g_bytes = 0;
        close(fd);
    }
}

int main(int argc, char **argv) {
    const char *engine = getenv("ANDA_LAB_ENGINE");
    const char *tap = getenv("ANDA_LAB_TAP");
    if (!engine) {
        fprintf(stderr, "anda_tap: falta ANDA_LAB_ENGINE\n");
        return 2;
    }
    signal(SIGPIPE, SIG_IGN);
    signal(SIGINT, SIG_IGN);  // termina por fin de entrada, cuando la app cierra
    int in[2];
    if (pipe(in)) return 2;
    const pid_t pid = fork();
    if (pid < 0) return 2;
    if (pid == 0) {
        dup2(in[0], 0);
        close(in[0]), close(in[1]);
        std::vector<char *> args(argv, argv + argc);
        args[0] = const_cast<char *>(engine);
        args.push_back(nullptr);
        execv(engine, args.data());
        perror("anda_tap: execv");
        _exit(127);
    }
    close(in[0]);
    // La salida del motor pertenece solo al motor: así la app ve EOF cuando este termina.
    const int null_fd = open("/dev/null", O_WRONLY);
    if (null_fd >= 0) dup2(null_fd, 1), close(null_fd);
    if (tap) std::thread(tap_thread, tap).detach();

    std::vector<uint8_t> buf;
    uint8_t chunk[65536];
    size_t off = 0;
    for (;;) {
        const ssize_t n = read(0, chunk, sizeof chunk);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) break;
        if (!write_all(in[1], chunk, (size_t)n)) break;
        buf.insert(buf.end(), chunk, chunk + n);
        while (buf.size() - off >= sizeof(Header)) {
            Header h;
            memcpy(&h, buf.data() + off, sizeof h);
            const size_t total = sizeof(Header) + h.len;
            if (h.len > (8u << 20)) return 3;
            if (buf.size() - off < total) break;
            {
                std::lock_guard<std::mutex> l(g_m);
                const size_t limit = h.type == 'F' ? (6u << 20) : (16u << 20);
                if (g_open && g_bytes + total <= limit) {
                    g_q.emplace_back(buf.begin() + off, buf.begin() + off + total);
                    g_bytes += total;
                    g_cv.notify_one();
                } else if (g_open) {
                    ++g_dropped;
                }
            }
            off += total;
        }
        if (off) buf.erase(buf.begin(), buf.begin() + off), off = 0;
    }
    close(in[1]);
    int st = 0;
    waitpid(pid, &st, 0);
    if (g_dropped) fprintf(stderr, "anda_tap: %ld paquetes no grabados\n", g_dropped);
    _exit(WIFEXITED(st) ? WEXITSTATUS(st) : 1);
}
