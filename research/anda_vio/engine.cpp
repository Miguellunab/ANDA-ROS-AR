// Motor ANDA VIO en vivo: paquetes IMU/estéreo por stdin (stream.h), poses JSON a 200 Hz por stdout.
// Hilo principal: lee la entrada y propaga la pose a ritmo de IMU. Hilo visual: OpenVINS a 10 Hz.
// El hilo visual es el único que toca OpenVINS; entrega una copia del estado (Snapshot) al principal.
#include <sys/resource.h>

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include <opencv2/core.hpp>

#include "cam/CamBase.h"
#include "core/VioManager.h"
#include "state/State.h"
#include "stream.h"
#include "utils/print.h"
#include "utils/quat_ops.h"
#include "utils/sensor_data.h"

using Eigen::Matrix3d;
using Eigen::Quaterniond;
using Eigen::Vector3d;

struct Imu {
  double t;
  Vector3d w, a;
};
struct Frame {
  double t = 0;
  cv::Mat left, right;
};
struct Nav {
  double t = 0;
  Vector3d p = Vector3d::Zero(), v = Vector3d::Zero();
  Quaterniond q = Quaterniond::Identity(); // IMU -> mundo
};
struct Snapshot {
  Nav nav;
  Vector3d bg = Vector3d::Zero(), ba = Vector3d::Zero();
  Matrix3d gyro = Matrix3d::Identity(), acc = Matrix3d::Identity(), tg = Matrix3d::Zero();
  double gravity = 9.81;
  bool initialized = false, healthy = false;
  int epoch = 0, support = 0;
  long serial = 0;
};

static std::mutex mtx;
static std::condition_variable wake;
static std::deque<Imu> vision_imu;   // pendiente de entregar a OpenVINS
static Frame mailbox;                // un solo hueco: gana el par más reciente
static bool has_frame = false, quit = false, reset_requested = false;
static Snapshot published;
static double vision_ms = 0;
static long vision_updates = 0;
static std::vector<double> update_ms;

static void print_line(const std::string &line) {
  static std::mutex out;
  std::lock_guard<std::mutex> lock(out);
  fputs(line.c_str(), stdout);
  fputc('\n', stdout);
  fflush(stdout);
}

static void vision_thread(const ov_msckf::VioManagerOptions &options, int min_support) {
  auto vio = std::make_unique<ov_msckf::VioManager>(const_cast<ov_msckf::VioManagerOptions &>(options));
  int epoch = 0, good = 0, bad = 0;
  long serial = 0;
  bool healthy = false;
  while (true) {
    Frame frame;
    {
      std::unique_lock<std::mutex> lock(mtx);
      // La imagen espera a que haya IMU posterior a ella (cubre el desfase cámara-IMU).
      wake.wait(lock, [] { return quit || reset_requested || (has_frame && !vision_imu.empty() && vision_imu.back().t > mailbox.t + 0.02); });
      if (quit)
        return;
      if (reset_requested) {
        reset_requested = false;
        vio = std::make_unique<ov_msckf::VioManager>(const_cast<ov_msckf::VioManagerOptions &>(options));
        healthy = false, good = bad = 0;
        published = Snapshot();
        published.epoch = ++epoch;
        published.serial = ++serial;
        has_frame = false;
        vision_imu.clear();
        continue;
      }
      frame = mailbox;
      has_frame = false;
    }
    std::deque<Imu> samples;
    {
      std::lock_guard<std::mutex> lock(mtx);
      while (!vision_imu.empty() && vision_imu.front().t <= frame.t + 0.02) {
        samples.push_back(vision_imu.front());
        vision_imu.pop_front();
      }
    }
    const int64_t mark = clock_ns();
    for (const auto &s : samples) {
      ov_core::ImuData data;
      data.timestamp = s.t, data.wm = s.w, data.am = s.a;
      vio->feed_measurement_imu(data);
    }
    ov_core::CameraData data;
    data.timestamp = frame.t;
    for (int id : {0, 1}) {
      data.sensor_ids.push_back(id);
      data.images.push_back(id == 0 ? frame.left : frame.right);
      data.masks.push_back(options.use_mask ? options.masks.at(id) : cv::Mat::zeros(frame.left.size(), CV_8UC1));
    }
    vio->feed_measurement_camera(data);
    const double spent = (clock_ns() - mark) * 1e-6;

    Snapshot snap;
    snap.epoch = epoch;
    snap.gravity = options.gravity_mag;
    if (vio->initialized()) {
      auto state = vio->get_state();
      const int support = state->_features_SLAM.size() + vio->get_good_features_MSCKF().size();
      if (support < min_support)
        ++bad, good = 0;
      else
        ++good, bad = 0;
      if (bad >= 3)
        healthy = false;
      if (good >= 3)
        healthy = true;
      snap.initialized = true, snap.healthy = healthy, snap.support = support;
      snap.nav.t = state->_timestamp + state->_calib_dt_CAMtoIMU->value()(0);
      const Eigen::Vector4d q = state->_imu->quat(); // JPL q_GtoI = Hamilton q_ItoG
      snap.nav.q = Quaterniond(q(3), q(0), q(1), q(2)).normalized();
      snap.nav.p = state->_imu->pos(), snap.nav.v = state->_imu->vel();
      snap.bg = state->_imu->bias_g(), snap.ba = state->_imu->bias_a();
      const auto model = state->_options.imu_model;
      snap.gyro = state->_calib_imu_GYROtoIMU->Rot() * ov_msckf::State::Dm(model, state->_calib_imu_dw->value());
      snap.acc = state->_calib_imu_ACCtoIMU->Rot() * ov_msckf::State::Dm(model, state->_calib_imu_da->value());
      snap.tg = ov_msckf::State::Tg(state->_calib_imu_tg->value());
    }
    std::lock_guard<std::mutex> lock(mtx);
    snap.serial = ++serial;
    published = snap;
    vision_ms += spent;
    ++vision_updates;
    update_ms.push_back(spent);
  }
}

static void propagate(const Snapshot &s, const Imu &a, const Imu &b, Nav &nav) {
  const double dt = b.t - nav.t;
  if (dt <= 0)
    return;
  const Vector3d acc = s.acc * (0.5 * (a.a + b.a) - s.ba);
  const Vector3d rate = s.gyro * (0.5 * (a.w + b.w) - s.bg - s.tg * acc);
  const Vector3d half = rate * dt * 0.5;
  auto exp = [](const Vector3d &v) {
    const double n = v.norm();
    return n > 1e-12 ? Quaterniond(Eigen::AngleAxisd(n, v / n)) : Quaterniond::Identity();
  };
  const Vector3d world = (nav.q * exp(half)) * acc - Vector3d(0, 0, s.gravity);
  nav.p += nav.v * dt + 0.5 * world * dt * dt;
  nav.v += world * dt;
  nav.q = (nav.q * exp(rate * dt)).normalized();
  nav.t = b.t;
}

static bool read_exact(void *to, size_t n) { return fread(to, 1, n, stdin) == n; }

int main(int argc, char **argv) try {
  if (argc < 2) {
    fprintf(stderr, "usage: anda_engine {estimator_config.yaml|-} [vision_hz= smooth_ms= min_support= lost_reset_s= max_speed=] < stream\n"
                    "  '-' = sin calibración: solo valida la entrada, nunca publica pose.\n");
    return 2;
  }
  std::map<std::string, double> arg = {{"vision_hz", 10}, {"smooth_ms", 100}, {"min_support", 4}, {"lost_reset_s", 8}, {"max_speed", 4}};
  for (int i = 2; i < argc; i++) {
    const std::string s = argv[i];
    const auto eq = s.find('=');
    if (eq == std::string::npos || !arg.count(s.substr(0, eq)))
      throw std::runtime_error("Unknown argument " + s);
    arg[s.substr(0, eq)] = std::stod(s.substr(eq + 1));
  }
  const bool calibrated = std::strcmp(argv[1], "-") != 0;
  ov_msckf::VioManagerOptions options;
  std::thread worker;
  if (calibrated) {
    auto parser = std::make_shared<ov_core::YamlParser>(argv[1]);
    ov_core::Printer::setPrintLevel("SILENT");
    options.print_and_load(parser);
    if (!parser->successful() || options.state_options.num_cameras != 2)
      throw std::runtime_error("Expected a valid OpenVINS stereo configuration");
    options.num_opencv_threads = 1;
    options.use_multi_threading_pubs = false;
    options.use_multi_threading_subs = false;
    // Calibración para quien dibuje: intrínsecos, distorsión y extrínsecos IMU->cámara izquierda.
    auto cam = options.camera_intrinsics.at(0);
    const Eigen::MatrixXd k = cam->get_value();
    const Matrix3d R = ov_core::quat_2_Rot(options.camera_extrinsics.at(0).head<4>());
    const Vector3d p = options.camera_extrinsics.at(0).tail<3>();
    const int scale = options.downsample_cameras ? 2 : 1;
    char line[1024];
    int n = snprintf(line, sizeof line, "{\"k\":\"calib\",\"w\":%d,\"h\":%d,\"fisheye\":%d,\"K\":[", cam->w() * scale, cam->h() * scale,
                     std::dynamic_pointer_cast<ov_core::CamEqui>(cam) ? 1 : 0);
    for (int i = 0; i < 8; i++)
      n += snprintf(line + n, sizeof line - n, "%s%.10g", i ? "," : "", k(i) * (i < 4 ? scale : 1));
    n += snprintf(line + n, sizeof line - n, "],\"R\":[");
    for (int i = 0; i < 9; i++)
      n += snprintf(line + n, sizeof line - n, "%s%.10g", i ? "," : "", R(i / 3, i % 3));
    snprintf(line + n, sizeof line - n, "],\"p\":[%.10g,%.10g,%.10g]}", p.x(), p.y(), p.z());
    print_line(line);
    worker = std::thread(vision_thread, std::cref(options), (int)arg["min_support"]);
  }

  std::deque<Imu> history; // IMU desde la última imagen integrada
  Snapshot snap;
  Nav nav;
  Vector3d offset_p = Vector3d::Zero(); // corrección visual aún no aplicada a la salida
  double origin = -1, next_frame = 0, last_out = -1, last_imu = -1, invalid_since = -1, last_status = -1, latency_ms = 0;
  int64_t origin_ns = 0, cpu_mark = clock_ns(CLOCK_PROCESS_CPUTIME_ID), wall_mark = clock_ns();
  const int64_t cpu_start = cpu_mark, wall_start = wall_mark;
  long frames_in = 0, frames_used = 0, frames_dropped = 0, imu_in = 0, poses = 0, resets = 0, gaps = 0, updates_mark = 0;
  double first_valid = -1;
  bool was_initialized = false;

  auto request_reset = [&] {
    std::lock_guard<std::mutex> lock(mtx);
    reset_requested = true;
    ++resets;
    wake.notify_one();
    was_initialized = false;
    snap.initialized = false;
    history.clear();
  };

  Header h;
  std::vector<uint8_t> payload;
  while (read_exact(&h, sizeof h)) {
    if (h.len > (64u << 20))
      throw std::runtime_error("Corrupt stream");
    payload.resize(h.len);
    if (h.len && !read_exact(payload.data(), h.len))
      break;
    if (origin < 0)
      origin_ns = h.t_ns, origin = 0;
    const double t = (h.t_ns - origin_ns) * 1e-9;

    if (h.type == 'F') {
      uint32_t w, height;
      if (h.len < 8)
        throw std::runtime_error("Bad frame");
      std::memcpy(&w, payload.data(), 4);
      std::memcpy(&height, payload.data() + 4, 4);
      if ((uint64_t)w * height * 2 + 8 != h.len)
        throw std::runtime_error("Bad frame size");
      ++frames_in;
      if (!calibrated)
        continue;
      const int scale = options.downsample_cameras ? 2 : 1;
      if ((int)w != options.camera_intrinsics.at(0)->w() * scale || (int)height != options.camera_intrinsics.at(0)->h() * scale)
        throw std::runtime_error("Frame size does not match calibration");
      // Antes de inicializar se ofrecen todas las imágenes; después, a vision_hz según el reloj del sensor.
      if (was_initialized && t < next_frame - 0.02)
        continue;
      next_frame = was_initialized ? std::max(next_frame + 1.0 / arg["vision_hz"], t + 0.5 / arg["vision_hz"]) : t + 1.0 / arg["vision_hz"];
      Frame frame;
      frame.t = t;
      frame.left = cv::Mat(height, w, CV_8UC1, payload.data() + 8).clone();
      frame.right = cv::Mat(height, w, CV_8UC1, payload.data() + 8 + (size_t)w * height).clone();
      std::lock_guard<std::mutex> lock(mtx);
      frames_dropped += has_frame;
      ++frames_used;
      mailbox = std::move(frame);
      has_frame = true;
      wake.notify_one();
      continue;
    }
    if (h.type != 'I' || h.len != 48)
      continue;
    double v[6];
    std::memcpy(v, payload.data(), 48);
    const Imu sample{t, Vector3d(v[0], v[1], v[2]), Vector3d(v[3], v[4], v[5])};
    ++imu_in;
    if (last_imu >= 0 && sample.t <= last_imu)
      continue; // reloj repetido o hacia atrás
    const bool gap = last_imu >= 0 && sample.t - last_imu > 0.1;
    last_imu = sample.t;
    if (gap && calibrated) { // integrar a través de un hueco no es válido: se empieza de nuevo
      ++gaps;
      request_reset();
    }

    long serial_before = snap.serial;
    Snapshot fresh;
    {
      std::lock_guard<std::mutex> lock(mtx);
      if (calibrated && !reset_requested) {
        vision_imu.push_back(sample);
        while (vision_imu.size() > 6000)
          vision_imu.pop_front();
        wake.notify_one();
      }
      fresh = published;
    }
    history.push_back(sample);
    while (history.size() > 1 && history[1].t < sample.t - 5)
      history.pop_front();

    if (fresh.serial != serial_before && !(gap && calibrated) && fresh.epoch == resets) {
      const bool had = was_initialized;
      const Nav before = nav;
      snap = fresh;
      if (snap.initialized) {
        while (history.size() > 1 && history[1].t <= snap.nav.t)
          history.pop_front();
        nav = snap.nav;
        for (size_t i = 1; i + 1 < history.size(); i++)
          propagate(snap, history[i - 1], history[i], nav);
        if (had && history.size() > 1) {
          Nav old = before;
          propagate(snap, history[history.size() - 2], history.back(), nav);
          propagate(snap, history[history.size() - 2], history.back(), old);
          offset_p += old.p - nav.p;
          if (offset_p.norm() > 0.25) // un salto grande no se disimula
            offset_p.setZero();
        } else {
          offset_p.setZero();
        }
        was_initialized = true;
      }
    }
    if (snap.initialized && history.size() > 1)
      propagate(snap, history[history.size() - 2], history.back(), nav);

    // Salida a 200 Hz de reloj de sensor como máximo.
    if (last_out >= 0 && sample.t - last_out < 0.0049)
      continue;
    const double dt = last_out < 0 ? 0 : sample.t - last_out;
    last_out = sample.t;
    offset_p *= arg["smooth_ms"] > 0 ? std::exp(-dt / (arg["smooth_ms"] * 1e-3)) : 0.0;
    const bool valid = snap.initialized && snap.healthy && sample.t - snap.nav.t < 0.5;
    const char *state = !calibrated ? "NO_CALIB" : !snap.initialized ? "INIT" : valid ? "TRACKING" : "COASTING";
    if (valid) {
      invalid_since = -1;
      if (first_valid < 0)
        first_valid = sample.t;
    } else if (snap.initialized && invalid_since < 0) {
      invalid_since = sample.t;
    }
    latency_ms = (clock_ns() - h.sent_ns) * 1e-6;
    const Vector3d p = snap.initialized ? Vector3d(nav.p + offset_p) : Vector3d::Zero();
    const Quaterniond q = snap.initialized ? nav.q : Quaterniond::Identity();
    char line[512];
    snprintf(line, sizeof line,
             "{\"k\":\"p\",\"t\":%lld,\"p\":[%.9g,%.9g,%.9g],\"q\":[%.9g,%.9g,%.9g,%.9g],\"s\":\"%s\",\"valid\":%d,\"e\":%ld,\"lat\":%.3f,\"age\":%.1f}",
             (long long)h.t_ns, p.x(), p.y(), p.z(), q.w(), q.x(), q.y(), q.z(), state, valid, resets, latency_ms,
             snap.initialized ? (sample.t - snap.nav.t) * 1e3 : -1.0);
    print_line(line);
    ++poses;

    // Pérdida prolongada o estado absurdo: estimador nuevo (nueva época; hay que volver a anclar el suelo).
    if (snap.initialized && ((invalid_since >= 0 && sample.t - invalid_since > arg["lost_reset_s"]) || nav.v.norm() > arg["max_speed"])) {
      invalid_since = -1;
      request_reset();
    }

    if (last_status < 0)
      last_status = sample.t;
    if (sample.t - last_status >= 1.0) {
      last_status = sample.t;
      const int64_t cpu = clock_ns(CLOCK_PROCESS_CPUTIME_ID), wall = clock_ns();
      long updates;
      double last_ms;
      {
        std::lock_guard<std::mutex> lock(mtx);
        updates = vision_updates;
        last_ms = update_ms.empty() ? 0 : update_ms.back();
      }
      const double seconds = (wall - wall_mark) * 1e-9;
      snprintf(line, sizeof line, "{\"k\":\"s\",\"cpu\":%.1f,\"upd_ms\":%.1f,\"vis_hz\":%.1f,\"drop\":%ld,\"resets\":%ld,\"sup\":%d}",
               100 * (cpu - cpu_mark) * 1e-9 / seconds, last_ms, (updates - updates_mark) / seconds, frames_dropped, resets, snap.support);
      print_line(line);
      cpu_mark = cpu, wall_mark = wall, updates_mark = updates;
    }
  }

  if (worker.joinable()) {
    {
      std::lock_guard<std::mutex> lock(mtx);
      quit = true;
      wake.notify_one();
    }
    worker.join();
  }
  rusage usage;
  getrusage(RUSAGE_SELF, &usage);
  std::sort(update_ms.begin(), update_ms.end());
  auto pct = [&](double q) { return update_ms.empty() ? 0.0 : update_ms[std::min(update_ms.size() - 1, size_t(q * update_ms.size()))]; };
  char line[768];
  snprintf(line, sizeof line,
           "{\"k\":\"end\",\"duration_s\":%.3f,\"wall_s\":%.3f,\"imu\":%ld,\"frames\":%ld,\"frames_used\":%ld,\"frames_dropped\":%ld,\"poses\":%ld,"
           "\"updates\":%ld,\"cpu_s\":%.3f,\"cpu_vision_s\":%.3f,\"update_ms_p50\":%.2f,\"update_ms_p95\":%.2f,\"first_valid_s\":%.3f,"
           "\"resets\":%ld,\"imu_gaps\":%ld,\"peak_rss_kib\":%ld}",
           last_imu, (clock_ns() - wall_start) * 1e-9, imu_in, frames_in, frames_used, frames_dropped, poses, vision_updates,
           (clock_ns(CLOCK_PROCESS_CPUTIME_ID) - cpu_start) * 1e-9, vision_ms * 1e-3, pct(0.5), pct(0.95), first_valid, resets, gaps,
           usage.ru_maxrss);
  print_line(line);
} catch (const std::exception &error) {
  fprintf(stderr, "%s\n", error.what());
  return 1;
}
