// Interfaz entre los datos RAW de las VITURE (callbacks Carina del SDK) y el motor ANDA VIO (stream.h).
// Uso desde cualquier proceso que ya posea las gafas (el SDK admite un solo dueño, p. ej. anda_ar_linux):
//   VitureStream out(fd);                        // fd: tubería o socket hacia anda_engine, o un fichero
//   en imu_cb(float* imu, double ts):           out.imu(imu, ts);
//   en stereo_cb(l0, r0, l1, r1, ts, w, h):     out.stereo(l0, r0, ts, w, h);
// Las llamadas solo copian y encolan; un hilo propio escribe. Si el consumidor se atrasa se pierden imágenes (gana la
// última), nunca IMU hasta 4 s de cola. Supuestos a confirmar en la placa: values = acelerómetro(m/s²) y
// luego giróscopo(rad/s), IMU y estéreo con el mismo reloj `ts` en segundos, imágenes de 8 bits sin relleno de fila.
#pragma once
#include <signal.h>
#include <unistd.h>

#include <cmath>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <mutex>
#include <thread>
#include <vector>

#include "../stream.h"

class VitureStream {
public:
  // acc_scale/gyro_scale: p. ej. 9.81 si el acelerómetro llega en g, 0.0174533 si el giróscopo llega en °/s.
  // gyro_first: el SDK entrega giróscopo y luego acelerómetro.
  explicit VitureStream(int fd, double max_fps = 20, double acc_scale = 1, double gyro_scale = 1, bool gyro_first = false, unsigned batch = 1)
      : fd_(fd), period_(max_fps > 0 ? 1.0 / max_fps : 0), acc_scale_(acc_scale), gyro_scale_(gyro_scale), gyro_first_(gyro_first), batch_(batch > 0 && batch <= 5 ? batch : 1) {
    signal(SIGPIPE, SIG_IGN);
    writer_ = std::thread([this] { run(); });
  }
  ~VitureStream() { close(); }

  void imu(const float *v, double ts) {
    const float *a = gyro_first_ ? v + 3 : v, *g = gyro_first_ ? v : v + 3; // el protocolo lleva giróscopo primero
    const double out[6] = {g[0] * gyro_scale_, g[1] * gyro_scale_, g[2] * gyro_scale_, a[0] * acc_scale_, a[1] * acc_scale_, a[2] * acc_scale_};
    Packet p = make('I', ts, sizeof out);
    std::memcpy(p.data() + sizeof(Header), out, sizeof out);
    std::lock_guard<std::mutex> lock(m_);
    last_imu_ = ts;
    if (imu_.size() >= 4000)
      imu_.pop_front(), ++imu_dropped;
    imu_.push_back(std::move(p));
    ++imu_count;
    if (imu_.size() >= batch_)
      cv_.notify_one();
  }

  void stereo(const void *left, const void *right, double ts, int w, int h) {
    if (!left || !right || w <= 0 || h <= 0 || ts - last_frame_ < period_ * 0.8)
      return;
    {
      // Al arrancar, el SDK entrega unas imágenes con un reloj anterior (~34 s atrás en el UNO Q): se descartan las
      // que no coinciden con la última muestra de IMU.
      std::lock_guard<std::mutex> lock(m_);
      if (std::abs(ts - last_imu_) > 1.0) {
        ++frames_off_clock;
        return;
      }
    }
    last_frame_ = ts;
    const uint32_t size = (uint32_t)w * h;
    Packet p = make('F', ts, 8 + 2 * size);
    uint8_t *d = p.data() + sizeof(Header);
    const uint32_t dim[2] = {(uint32_t)w, (uint32_t)h};
    std::memcpy(d, dim, 8);
    std::memcpy(d + 8, left, size);
    std::memcpy(d + 8 + size, right, size);
    std::lock_guard<std::mutex> lock(m_);
    frames_dropped += !frame_.empty();
    frame_ = std::move(p);
    ++frame_count;
    cv_.notify_one();
  }

  bool ok() {
    std::lock_guard<std::mutex> lock(m_);
    return !failed_;
  }

  void close() {
    {
      std::lock_guard<std::mutex> lock(m_);
      quit_ = true;
      cv_.notify_one();
    }
    if (writer_.joinable())
      writer_.join();
  }

  long imu_count = 0, frame_count = 0, imu_dropped = 0, frames_dropped = 0, frames_off_clock = 0;

private:
  using Packet = std::vector<uint8_t>;
  static Packet make(char type, double ts, uint32_t len) {
    Packet p(sizeof(Header) + len);
    const Header h{type, {0, 0, 0}, len, (int64_t)(ts * 1e9), clock_ns()}; // sent_ns: llegada del dato
    std::memcpy(p.data(), &h, sizeof h);
    return p;
  }

  bool put(const Packet &p) {
    for (size_t at = 0; at < p.size();) {
      const ssize_t n = write(fd_, p.data() + at, p.size() - at);
      if (n <= 0)
        return false;
      at += n;
    }
    return true;
  }

  void run() {
    std::unique_lock<std::mutex> lock(m_);
    while (true) {
      cv_.wait(lock, [this] { return quit_ || imu_.size() >= batch_ || !frame_.empty(); });
      if (quit_ && imu_.empty() && frame_.empty())
        return;
      // En orden de reloj del sensor: la imagen sale cuando ya salió la IMU anterior a ella.
      const bool frame_first = !frame_.empty() && (imu_.empty() || stamp(frame_) < stamp(imu_.front()));
      Packet p;
      if (frame_first)
        p.swap(frame_);
      else {
        // Una escritura por lote. Conservar cada timestamp y no adelantar IMU a una imagen pendiente.
        p = std::move(imu_.front());
        imu_.pop_front();
        if (batch_ > 1) {
          p.reserve(batch_ * p.size());
          for (unsigned i = 1; i < batch_ && !imu_.empty(); ++i) {
            const auto &next = imu_.front();
            if (!frame_.empty() && stamp(frame_) < stamp(next))
              break;
            p.insert(p.end(), next.begin(), next.end());
            imu_.pop_front();
          }
        }
      }
      lock.unlock();
      const bool good = put(p);
      lock.lock();
      if (!good) {
        failed_ = true;
        return;
      }
    }
  }

  static int64_t stamp(const Packet &p) {
    Header h;
    std::memcpy(&h, p.data(), sizeof h);
    return h.t_ns;
  }

  int fd_;
  double period_, acc_scale_, gyro_scale_, last_frame_ = -1e18, last_imu_ = -1e18;
  bool gyro_first_;
  const unsigned batch_;
  std::mutex m_;
  std::condition_variable cv_;
  std::deque<Packet> imu_;
  Packet frame_;
  bool quit_ = false, failed_ = false;
  std::thread writer_;
};
