// Pose de ANDA VIO Lite en lugar del VIO de Carina (experimental, --pose-source lite).
// La app sigue siendo el único dueño de las gafas: reenvía IMU y estéreo RAW al motor (anda_engine, proceso aparte) por
// una tubería y lee sus poses. Con Carina en 3DoF (set_dof_type_carina 0) el hilo MsckfVio no corre.
// Salida en la misma convención que xr_device_provider_get_gl_pose_carina: [px,py,pz,qw,qx,qy,qz], mundo OpenGL
// (+Y arriba), cuerpo de la cabeza (+X derecha, +Y arriba, -Z al frente). status 0 = pose utilizable.
#pragma once
#include <fcntl.h>
#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "../../../research/anda_vio/unoq/viture_stream.h"

extern char **environ;

namespace anda_lite {

class PoseSource {
public:
  // log_path: si no está vacío, guarda la salida completa del motor (poses y estado) para medir después. La escritura va
  // en un hilo aparte: el 14-dic el disco (eMMC) bloqueó escrituras 0,2-0,6 s y, escribiendo desde el lector, la pose
  // envejecía >150 ms y las líneas se apagaban ~1,2 s con el motor válido (5 veces en 5 sesiones).
  // extra: argumentos clave=valor añadidos al motor (p. ej. smooth_rot_ms=60).
  bool start(const std::string &engine, const std::string &config, const std::string &log_path, std::string &error, bool tuned = false, unsigned batch = 1,
             const std::vector<std::string> &extra = {}) {
    int in[2], out[2];
    if (pipe(in) || pipe(out)) {
      error = "pipe";
      return false;
    }
    fcntl(in[1], F_SETFD, FD_CLOEXEC), fcntl(out[0], F_SETFD, FD_CLOEXEC);
    posix_spawn_file_actions_t actions;
    posix_spawn_file_actions_init(&actions);
    posix_spawn_file_actions_adddup2(&actions, in[0], 0);
    posix_spawn_file_actions_adddup2(&actions, out[1], 1);
    posix_spawn_file_actions_addclose(&actions, in[0]);
    posix_spawn_file_actions_addclose(&actions, out[1]);
    std::vector<const char *> args = {engine.c_str(), config.c_str(), "backend=1", "reloc=1", "reloc_v3=1", "keep_map=1", "mask=1", "reloc_rinf=30"};
    if (tuned)
      args.push_back("lite_noise=5");
    for (const auto &a : extra)
      args.push_back(a.c_str());
    args.push_back(nullptr);
    const int rc = posix_spawn(&pid_, engine.c_str(), &actions, nullptr, const_cast<char *const *>(args.data()), environ);
    posix_spawn_file_actions_destroy(&actions);
    close(in[0]), close(out[1]);
    if (rc) {
      close(in[1]), close(out[0]);
      error = std::string("no se pudo lanzar ") + engine + ": " + strerror(rc);
      return false;
    }
    write_fd_ = in[1];
    if (!log_path.empty() && (log_ = fopen(log_path.c_str(), "w")))
      log_thread_ = std::thread([this] { write_log(); });
    stream_ = std::make_unique<VitureStream>(write_fd_, 12.5, 1, 1, false, batch); // el motor usa ~10 Hz de visión
    reader_ = std::thread([this, fd = out[0]] { read(fd); });
    return true;
  }

  // Llamar después de detener los callbacks del SDK.
  void stop() {
    if (!stream_)
      return;
    stream_->close();
    close(write_fd_); // EOF: el motor imprime su resumen y sale
    if (reader_.joinable())
      reader_.join();
    waitpid(pid_, nullptr, 0);
    stream_.reset();
    if (log_thread_.joinable()) {
      {
        std::lock_guard<std::mutex> lock(log_m_);
        log_quit_ = true;
      }
      log_cv_.notify_one();
      log_thread_.join();
    }
    if (log_)
      fclose(log_), log_ = nullptr;
  }

  // Líneas del registro del motor descartadas porque el disco no daba abasto (cola llena).
  long log_dropped() {
    std::lock_guard<std::mutex> lock(log_m_);
    return log_dropped_;
  }

  void imu(const float *v, double ts) { // [ax,ay,az,gx,gy,gz]
    if (!stream_)
      return;
    stream_->imu(v, ts);
    std::lock_guard<std::mutex> lock(m_);
    last_imu_s_ = ts;
    gyro_[0] = v[3], gyro_[1] = v[4], gyro_[2] = v[5];
  }
  void stereo(const void *left, const void *right, double ts, int w, int h) {
    if (stream_)
      stream_->stereo(left, right, ts, w, h);
  }

  // Época, pose y predicción pertenecen a la misma muestra, incluso durante reinicios.
  long sample(float out[7], int &status, float predicted[7], double predict_s) {
    std::lock_guard<std::mutex> lock(m_);
    const double age = std::chrono::duration<double>(std::chrono::steady_clock::now() - stamp_).count();
    // El JSON recién leído puede venir de una cola atrasada. Ambos tiempos de sensor usan el mismo reloj.
    const double lag = last_imu_s_ - pose_s_;
    status = have_ && valid_ && age < 0.15 && lag < 0.15 ? 0 : 1;
    if (have_) {
      convert(out, 0);
      if (predicted && status == 0)
        convert(predicted, predict_s > 0 ? predict_s + std::min(0.03, std::max(age, lag)) : 0);
    }
    return epoch_;
  }

private:
  void convert(float out[7], double dt) const {
    double q[4] = {q_[0], q_[1], q_[2], q_[3]};
    if (dt > 0) {
      const double h = 0.5 * dt, d[4] = {1, h * gyro_[0], h * gyro_[1], h * gyro_[2]};
      const double r[4] = {q[0] * d[0] - q[1] * d[1] - q[2] * d[2] - q[3] * d[3], q[0] * d[1] + q[1] * d[0] + q[2] * d[3] - q[3] * d[2],
                           q[0] * d[2] - q[1] * d[3] + q[2] * d[0] + q[3] * d[1], q[0] * d[3] + q[1] * d[2] - q[2] * d[1] + q[3] * d[0]};
      const double n = std::sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2] + r[3] * r[3]);
      for (int i = 0; i < 4; i++)
        q[i] = r[i] / n;
    }
    // Motor: mundo con +Z arriba, cuerpo = IMU (+X izquierda, +Y atrás, +Z arriba).
    // GL: q_gl_head = q_M * q_w_imu * q_imu_head, con M = giro de -90° en X y q_imu_head la columna (-x, z, y).
    const double s = std::sqrt(0.5);
    const double m[4] = {s, -s, 0, 0}, head[4] = {0, 0, s, s};
    auto mul = [](const double a[4], const double b[4], double c[4]) {
      c[0] = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
      c[1] = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
      c[2] = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
      c[3] = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
    };
    double mq[4], g[4];
    mul(m, q, mq), mul(mq, head, g);
    out[0] = (float)p_[0], out[1] = (float)p_[2], out[2] = (float)-p_[1];
    for (int i = 0; i < 4; i++)
      out[3 + i] = (float)g[i];
  }

public:
  // Último resumen del motor (CPU % de un núcleo, ms por actualización, Hz de visión, reinicios).
  std::string status_line() {
    std::lock_guard<std::mutex> lock(m_);
    return status_;
  }

private:
  void read(int fd) {
    FILE *f = fdopen(fd, "r");
    if (!f)
      return;
    char line[4096];
    while (fgets(line, sizeof line, f)) {
      if (log_)
        queue_log(line);
      long long t, e;
      double p[3], q[4];
      char state[16];
      int valid;
      if (std::sscanf(line, "{\"k\":\"p\",\"t\":%lld,\"p\":[%lf,%lf,%lf],\"q\":[%lf,%lf,%lf,%lf],\"s\":\"%15[^\"]\",\"valid\":%d,\"e\":%lld",
                      &t, &p[0], &p[1], &p[2], &q[0], &q[1], &q[2], &q[3], state, &valid, &e) == 11) {
        std::lock_guard<std::mutex> lock(m_);
        std::memcpy(p_, p, sizeof p_), std::memcpy(q_, q, sizeof q_);
        pose_s_ = t * 1e-9;
        valid_ = valid != 0, epoch_ = (long)e, have_ = true, stamp_ = std::chrono::steady_clock::now();
      } else if (std::strncmp(line, "{\"k\":\"s\"", 8) == 0 || std::strncmp(line, "{\"k\":\"end\"", 10) == 0) {
        std::lock_guard<std::mutex> lock(m_);
        status_ = line;
        if (!status_.empty() && status_.back() == '\n')
          status_.pop_back();
      }
    }
    fclose(f);
    std::lock_guard<std::mutex> lock(m_);
    have_ = false; // el motor terminó: sin pose
  }

  void queue_log(const char *line) {
    {
      std::lock_guard<std::mutex> lock(log_m_);
      if (log_q_.size() >= kLogQueueMax) { // ~60 s de motor sin poder escribir: se pierde registro, nunca pose
        ++log_dropped_;
        return;
      }
      log_q_.emplace_back(line);
    }
    log_cv_.notify_one();
  }

  void write_log() {
    std::deque<std::string> batch;
    for (;;) {
      {
        std::unique_lock<std::mutex> lock(log_m_);
        log_cv_.wait(lock, [this] { return log_quit_ || !log_q_.empty(); });
        if (log_q_.empty() && log_quit_)
          return;
        batch.swap(log_q_);
      }
      for (const auto &l : batch)
        fputs(l.c_str(), log_);
      batch.clear();
    }
  }

  static constexpr size_t kLogQueueMax = 12000;
  std::thread log_thread_;
  std::mutex log_m_;
  std::condition_variable log_cv_;
  std::deque<std::string> log_q_;
  bool log_quit_ = false;
  long log_dropped_ = 0;
  std::unique_ptr<VitureStream> stream_;
  std::thread reader_;
  std::mutex m_;
  std::string status_;
  std::chrono::steady_clock::time_point stamp_;
  FILE *log_ = nullptr;
  pid_t pid_ = -1;
  int write_fd_ = -1;
  double p_[3] = {0, 0, 0}, q_[4] = {1, 0, 0, 0}, gyro_[3] = {0, 0, 0};
  double last_imu_s_ = 0, pose_s_ = 0;
  bool have_ = false, valid_ = false;
  long epoch_ = -1;
};

} // namespace anda_lite
