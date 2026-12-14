// Motor ANDA VIO en vivo: paquetes IMU/estéreo por stdin (stream.h), poses JSON a 200 Hz por stdout.
// Hilo principal: lee la entrada y propaga la pose a ritmo de IMU. Hilo visual: OpenVINS a vision_hz.
// El hilo visual es el único que toca OpenVINS; entrega una copia del estado (Snapshot) al principal.
//
// v2 (todo por parámetro; los valores por defecto reproducen v1):
//  - warm_init (3 = solo tras un reinicio): arranque inmediato con la inclinación del acelerómetro y los sesgos del estimador anterior,
//    en lugar de esperar a la inicialización estática/dinámica de OpenVINS (1 = solo quieto, 2 = siempre).
//  - tilt_sigma_deg / pos_sigma_m: la pose solo es válida si la covarianza del filtro lo respalda.
//  - hold_still: con la IMU quieta la salida conserva la posición (la rotación sigue al giróscopo).
//  - smooth_rot_ms: la corrección visual de rotación se reparte en el tiempo, como la de posición.
//  - jump_deg / jump_m: una corrección visual mayor apaga la salida (negro) en vez de mostrar el salto.
//  - still_vel: quieto según la IMU pero el filtro cree que se mueve más rápido -> divergencia.
//  - vision_hz_fast / fast_dps: más visión durante giros rápidos de cabeza.
//
// v3 (reloc_v3=1): dos capas. La odometría (v1) da el movimiento inmediato; el mapa estima aparte la corrección
// VIO -> mundo con medidas agrupadas por consenso (relocal.h). La salida aplica esa corrección con enmascaramiento
// perceptivo (mask=1): sobre todo mientras la cabeza gira o se desplaza, pivotando en el usuario, y casi nada con la
// cabeza quieta. Con keep_map=1 el mapa sobrevive a los reinicios del estimador y el mundo (`e`) vuelve a ser el mismo
// cuando el estimador nuevo se relocaliza en él.
#include <sys/resource.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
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
#include "state/StateHelper.h"
#include "lite_vio.h"
#include "relocal.h"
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
  double sig_tilt = 1e9, sig_yaw = 1e9, sig_pos = 1e9; // grados, grados, m (1 sigma, marco mundo)
  Correction corr; // mundo VIO -> mundo corregido (relocalización)
  int world = 0;    // marco en que se publica la pose: cambia con un reinicio salvo que el mapa lo recupere
  bool locked = false;
  double conf = 99;
  bool initialized = false, healthy = false, broken = false; // broken: el estimador pide reinicio (lite)
  int epoch = 0, support = 0;
  long serial = 0;
};

static std::map<std::string, double> arg = {
    {"vision_hz", 10}, {"imu_hz", 0}, {"sync", 0}, {"smooth_ms", 100}, {"min_support", 4}, {"lost_reset_s", 8}, {"max_speed", 4},
    // v2
    {"warm_init", 0}, {"tilt_sigma_deg", 0}, {"pos_sigma_m", 0}, {"hold_still", 0}, {"smooth_rot_ms", 0},
    {"jump_deg", 0}, {"jump_m", 0.25}, {"still_vel", 0}, {"vision_hz_fast", 0}, {"fast_dps", 60},
    {"still_gyro_dps", 1.2}, {"still_acc", 0.12}, {"warm_vel_sigma", 0.5},
    {"backend", 0}, {"lite_feats", 120}, {"lite_anchors", 3}, {"lite_refine", 0}, {"lite_predict", 1}, {"lite_hist", 1}, {"lite_px", 1},
    {"lite_noise", 1}, {"lite_kf", 0.6}, {"lite_win", 15}, {"lite_levels", 3}, {"lite_gate", 9.21}, {"lite_fast", 20},
    {"lite_vi", 1}, {"lite_prior", 1}, {"lite_suspect", 1},
    {"reloc_v3", 0}, {"robust", 0}, {"keep_map", 0}, {"batch_s", 1.0}, {"lock_hz", 1.0}, {"bind_timeout", 12},
    {"mask", 0}, {"mask_dps", 0.15}, {"mask_rot_gain", 0.08}, {"mask_mps", 0.005}, {"mask_lin_gain", 0.05}, {"mask_rot_m", 0.02},
    {"relock_deg", 3}, {"relock_m", 0.3},
    {"reloc", 0}, {"reloc_every", 2}, {"reloc_qyaw", 0.05}, {"reloc_qpos", 0.01}, {"reloc_px", 1.5}, {"reloc_rinf", 2}, {"reloc_age", 3}, {"reloc_smooth_ms", 500}, {"reloc_rate_dps", 0}, {"reloc_rate_mps", 0.02}};
static RelocStats reloc_stats;

static std::mutex mtx;
static std::condition_variable wake, idle;
static bool vision_busy = false; // solo se consulta con sync=1
static std::deque<Imu> vision_imu;   // pendiente de entregar a OpenVINS
static Frame mailbox;                // un solo hueco: gana el par más reciente
static bool has_frame = false, quit = false, reset_requested = false;
static Snapshot published;
static Snapshot last_good;           // último estado sano: sesgos para el arranque en caliente
static double lite_nis = 0;      // NIS medio por grado de libertad (lite)
static long init_modes[4] = {0};  // arranques lite: [1] quieto, [2] visual-inercial, [3] por plazo
static double vision_ms = 0, reloc_ms = 0;
static long vision_updates = 0, warm_starts = 0;
static std::vector<double> update_ms;

static void print_line(const std::string &line) {
  static std::mutex out;
  std::lock_guard<std::mutex> lock(out);
  fputs(line.c_str(), stdout);
  fputc('\n', stdout);
  fflush(stdout);
}

// Quietud a partir de una ventana de IMU (sin sesgo de giróscopo conocido se usa el dado).
static bool imu_still(const std::deque<Imu> &w, const Vector3d &bg, Vector3d *mean_acc = nullptr) {
  static const double still_acc = arg["still_acc"], still_rad = arg["still_gyro_dps"] * M_PI / 180;
  if (w.size() < 10 || w.back().t - w.front().t < 0.15)
    return false;
  Vector3d ma = Vector3d::Zero(), mw = Vector3d::Zero();
  for (const auto &s : w)
    ma += s.a, mw += s.w;
  ma /= w.size(), mw /= w.size();
  double va = 0, peak = 0;
  for (const auto &s : w) {
    va += (s.a - ma).squaredNorm();
    peak = std::max(peak, (s.w - bg).norm());
  }
  va = std::sqrt(va / w.size());
  if (mean_acc)
    *mean_acc = ma;
  return va < still_acc && (mw - bg).norm() < still_rad && peak < 3 * still_rad;
}

// Arranque en caliente: inclinación del acelerómetro, guiñada libre (es la libertad de gauge), sesgos previos.
static bool warm_start(ov_msckf::VioManager &vio, const std::deque<Imu> &recent, double t) {
  std::deque<Imu> w;
  for (const auto &s : recent)
    if (s.t > t - 0.25 && s.t <= t + 0.005)
      w.push_back(s);
  Vector3d bg = Vector3d::Zero(), ba = Vector3d::Zero();
  bool have_bias;
  {
    std::lock_guard<std::mutex> lock(mtx);
    have_bias = last_good.initialized;
    if (have_bias)
      bg = last_good.bg, ba = last_good.ba;
  }
  Vector3d mean_acc;
  const bool still = imu_still(w, bg, &mean_acc);
  if (arg["warm_init"] >= 3 && !have_bias) // 3: solo tras un reinicio, con los sesgos ya estimados
    return false;
  if (w.size() < 10 || (!still && arg["warm_init"] < 2))
    return false;
  if (!still) {
    mean_acc.setZero();
    for (const auto &s : w)
      mean_acc += s.a;
    mean_acc /= w.size();
  }
  const Vector3d up = (mean_acc - ba).normalized();
  const Quaterniond q_ItoG = Quaterniond::FromTwoVectors(up, Vector3d::UnitZ());
  Eigen::Matrix<double, 17, 1> x;
  x(0) = t;
  x.segment<4>(1) << q_ItoG.x(), q_ItoG.y(), q_ItoG.z(), q_ItoG.w(); // JPL q_GtoI = Hamilton q_ItoG
  x.segment<3>(5).setZero();
  x.segment<3>(8).setZero();
  x.segment<3>(11) = bg;
  x.segment<3>(14) = ba;
  vio.initialize_with_gt(x);
  auto state = vio.get_state();
  Eigen::MatrixXd cov = Eigen::MatrixXd::Zero(15, 15);
  const double tilt = (still ? 1.0 : 4.0) * M_PI / 180;
  cov.block<3, 3>(0, 0) = Eigen::Vector3d(tilt * tilt, tilt * tilt, std::pow(1.0 * M_PI / 180, 2)).asDiagonal();
  cov.block<3, 3>(3, 3) = std::pow(0.001, 2) * Matrix3d::Identity();
  const double sv = still ? 0.03 : arg["warm_vel_sigma"];
  cov.block<3, 3>(6, 6) = sv * sv * Matrix3d::Identity();
  cov.block<3, 3>(9, 9) = std::pow(have_bias ? 0.003 : 0.02, 2) * Matrix3d::Identity();
  cov.block<3, 3>(12, 12) = std::pow(have_bias ? 0.05 : 0.2, 2) * Matrix3d::Identity();
  // El error de orientación de OpenVINS es local (marco IMU): se lleva desde el marco mundo.
  const Matrix3d R_GtoI = q_ItoG.toRotationMatrix().transpose();
  cov.block<3, 3>(0, 0) = R_GtoI * cov.block<3, 3>(0, 0) * R_GtoI.transpose();
  std::vector<std::shared_ptr<ov_type::Type>> order = {state->_imu};
  ov_msckf::StateHelper::set_initial_covariance(state, cov, order);
  ++warm_starts;
  return true;
}

// Backend ligero (lite_vio.h): misma calibración que OpenVINS, sin estimarla en línea.
static std::unique_ptr<lite::Vio> make_lite(const ov_msckf::VioManagerOptions &o) {
  lite::Camera cam[2];
  for (int c : {0, 1}) {
    auto model = o.camera_intrinsics.at(c);
    cam[c].undistort = [model](const Eigen::Vector2d &uv) { return model->undistort_d(uv); };
    cam[c].distort = [model](const Eigen::Vector2d &n) { return model->distort_d(n); };
    const cv::Matx33d K = model->get_K();
    cam[c].f = 0.5 * (K(0, 0) + K(1, 1));
    cam[c].R_ItoC = ov_core::quat_2_Rot(o.camera_extrinsics.at(c).head<4>());
    cam[c].p_IinC = o.camera_extrinsics.at(c).tail<3>();
    if (o.use_mask && o.masks.count(c))
      cam[c].mask = o.masks.at(c);
  }
  lite::Params p;
  p.max_feats = arg["lite_feats"], p.max_anchors = arg["lite_anchors"], p.refine = arg["lite_refine"] > 0, p.predict = arg["lite_predict"] > 0;
  p.hist = arg["lite_hist"] > 0, p.px_sigma = arg["lite_px"], p.noise_mult = arg["lite_noise"], p.kf_ratio = arg["lite_kf"];
  p.win = arg["lite_win"], p.levels = arg["lite_levels"], p.gate = arg["lite_gate"], p.fast_th = arg["lite_fast"];
  p.sigma_w = o.imu_noises.sigma_w, p.sigma_a = o.imu_noises.sigma_a, p.sigma_wb = o.imu_noises.sigma_wb, p.sigma_ab = o.imu_noises.sigma_ab;
  p.gravity = o.gravity_mag, p.dt_cam = o.calib_camimu_dt;
  p.init_vi = arg["lite_vi"] > 0;
  cv::setNumThreads(1);
  return std::make_unique<lite::Vio>(p, cam[0], cam[1]);
}

static void vision_thread(const ov_msckf::VioManagerOptions &options, int min_support) {
  const bool use_lite = arg["backend"] > 0;
  auto make_ov = [&] { return std::make_unique<ov_msckf::VioManager>(const_cast<ov_msckf::VioManagerOptions &>(options)); };
  std::unique_ptr<ov_msckf::VioManager> vio = use_lite ? nullptr : make_ov();
  std::unique_ptr<lite::Vio> lite = use_lite ? make_lite(options) : nullptr;
  int epoch = 0, good = 0, bad = 0;
  long serial = 0;
  bool healthy = false, started = false;
  bool counted_init = false;
  std::deque<Imu> recent; // IMU ya entregada, para el arranque en caliente
  Relocalizer reloc;
  reloc.P.v3 = arg["reloc_v3"] > 0, reloc.P.keep_map = arg["keep_map"] > 0, reloc.P.batch_s = arg["batch_s"], reloc.P.lock_hz = arg["lock_hz"];
  reloc.P.bind_timeout = arg["bind_timeout"], reloc.P.robust = arg["robust"] > 0;
  reloc.P.min_age = arg["reloc_age"], reloc.P.q_yaw_deg = arg["reloc_qyaw"], reloc.P.q_pos_m = arg["reloc_qpos"], reloc.P.px_sigma = arg["reloc_px"], reloc.P.r_inflate = arg["reloc_rinf"];
  long frame_count = 0;
  cv::Mat no_mask; // máscara vacía reutilizada entre cuadros
  while (true) {
    Frame frame;
    {
      std::unique_lock<std::mutex> lock(mtx);
      vision_busy = false;
      idle.notify_one();
      // La imagen espera a que haya IMU posterior a ella (cubre el desfase cámara-IMU).
      wake.wait(lock, [] { return quit || reset_requested || (has_frame && !vision_imu.empty() && vision_imu.back().t > mailbox.t + 0.02); });
      if (quit)
        return;
      if (reset_requested) {
        reset_requested = false;
        if (use_lite) {
          lite = make_lite(options);
          if (arg["lite_prior"] > 0 && last_good.initialized) // sesgos del último estado sano
            lite->set_prior(last_good.bg, last_good.ba);
        }
        else
          vio = make_ov();
        healthy = started = false, good = bad = 0;
        counted_init = false;
        reloc.on_reset();
        published = Snapshot();
        published.world = reloc.world;
        published.epoch = ++epoch;
        published.serial = ++serial;
        has_frame = false;
        vision_imu.clear();
        recent.clear();
        continue;
      }
      frame = mailbox;
      has_frame = false;
      vision_busy = true;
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
      if (use_lite) {
        lite->feed_imu(s.t, s.w, s.a);
      } else {
        ov_core::ImuData data;
        data.timestamp = s.t, data.wm = s.w, data.am = s.a;
        vio->feed_measurement_imu(data);
      }
      recent.push_back(s);
    }
    while (!recent.empty() && recent.front().t < frame.t - 0.5)
      recent.pop_front();
    if (!use_lite && !started && arg["warm_init"] > 0)
      started = warm_start(*vio, recent, frame.t);
    if (use_lite) {
      lite->feed_stereo(frame.t, frame.left, frame.right);
    } else {
      ov_core::CameraData data;
      data.timestamp = frame.t;
      for (int id : {0, 1}) {
        data.sensor_ids.push_back(id);
        data.images.push_back(id == 0 ? frame.left : frame.right);
        if (no_mask.size() != frame.left.size())
          no_mask = cv::Mat::zeros(frame.left.size(), CV_8UC1);
        data.masks.push_back(options.use_mask ? options.masks.at(id) : no_mask);
      }
      vio->feed_measurement_camera(data);
    }
    const double spent = (clock_ns() - mark) * 1e-6;

    Snapshot snap;
    snap.epoch = epoch;
    snap.world = reloc.world;
    snap.gravity = options.gravity_mag;
    if (use_lite ? lite->initialized() : vio->initialized()) {
      started = true;
      auto state = use_lite ? nullptr : vio->get_state();
      const int support = use_lite ? lite->support() : state->_features_SLAM.size() + vio->get_good_features_MSCKF().size();
      if (support < min_support)
        ++bad, good = 0;
      else
        ++good, bad = 0;
      if (bad >= 3)
        healthy = false;
      if (good >= 3)
        healthy = true;
      if (use_lite && arg["lite_suspect"] > 0 && lite->suspect())
        healthy = false, good = 0;
      snap.broken = use_lite && arg["lite_suspect"] > 0 && lite->broken();
      if (snap.broken) { // motivo del reinicio por estado imposible
        char ev[200];
        snprintf(ev, sizeof ev, "{\"k\":\"b\",\"t\":%.3f,\"ba\":%.3f,\"bg\":%.4f,\"v\":%.3f}", frame.t, lite->ba().norm(), lite->bg().norm(), lite->v().norm());
        print_line(ev);
      }
      lite_nis = use_lite ? lite->nis_mean() : 0;
      if (use_lite && lite->init_mode() > 0 && !counted_init) {
        ++init_modes[std::min(3, lite->init_mode())], counted_init = true;
        char ev[160];
        snprintf(ev, sizeof ev, "{\"k\":\"i\",\"t\":%.3f,\"mode\":%d,\"v\":%.3f}", frame.t, lite->init_mode(), lite->v().norm());
        print_line(ev);
      }
      snap.initialized = true, snap.healthy = healthy, snap.support = support;
      Eigen::MatrixXd P;
      if (use_lite) {
        snap.nav.t = lite->time();
        snap.nav.q = Quaterniond(lite->R()).normalized();
        snap.nav.p = lite->p(), snap.nav.v = lite->v();
        snap.bg = lite->bg(), snap.ba = lite->ba();
        P = lite->cov_pose();
      } else {
        snap.nav.t = state->_timestamp + state->_calib_dt_CAMtoIMU->value()(0);
        const Eigen::Vector4d q = state->_imu->quat(); // JPL q_GtoI = Hamilton q_ItoG
        snap.nav.q = Quaterniond(q(3), q(0), q(1), q(2)).normalized();
        snap.nav.p = state->_imu->pos(), snap.nav.v = state->_imu->vel();
        snap.bg = state->_imu->bias_g(), snap.ba = state->_imu->bias_a();
        const auto model = state->_options.imu_model;
        snap.gyro = state->_calib_imu_GYROtoIMU->Rot() * ov_msckf::State::Dm(model, state->_calib_imu_dw->value());
        snap.acc = state->_calib_imu_ACCtoIMU->Rot() * ov_msckf::State::Dm(model, state->_calib_imu_da->value());
        snap.tg = ov_msckf::State::Tg(state->_calib_imu_tg->value());
        // Incertidumbre en el marco mundo: inclinación (x,y), guiñada (z) y posición.
        std::vector<std::shared_ptr<ov_type::Type>> vars = {state->_imu->q(), state->_imu->p()};
        P = ov_msckf::StateHelper::get_marginal_covariance(state, vars);
      }
      const Matrix3d R = snap.nav.q.toRotationMatrix();
      const Matrix3d Pq = R * P.block<3, 3>(0, 0) * R.transpose();
      snap.sig_tilt = std::sqrt(std::max(Pq(0, 0), Pq(1, 1))) * 180 / M_PI;
      snap.sig_yaw = std::sqrt(Pq(2, 2)) * 180 / M_PI;
      snap.sig_pos = std::sqrt(P.block<3, 3>(3, 3).trace());
      if (arg["reloc"] > 0 && healthy) {
        const int64_t r0 = clock_ns();
        Relocalizer::View view;
        for (int c : {0, 1}) {
          view.img[c] = c ? frame.right : frame.left;
          view.mask[c] = options.use_mask ? options.masks.at(c) : cv::Mat();
          if (use_lite) {
            view.cam[c] = options.camera_intrinsics.at(c);
            view.R_ItoC[c] = ov_core::quat_2_Rot(options.camera_extrinsics.at(c).head<4>());
            view.p_IinC[c] = options.camera_extrinsics.at(c).tail<3>();
          } else {
            view.cam[c] = state->_cam_intrinsics_cameras.at(c);
            view.R_ItoC[c] = state->_calib_IMUtoCAM.at(c)->Rot();
            view.p_IinC[c] = state->_calib_IMUtoCAM.at(c)->pos();
          }
        }
        reloc.process(frame.t, view, snap.nav.q.toRotationMatrix(), snap.nav.p, ++frame_count % (int)arg["reloc_every"] == 0 && reloc.due(frame.t));
        reloc_ms += (clock_ns() - r0) * 1e-6;
      }
      snap.corr = reloc.corr;
      snap.world = reloc.world;
      snap.locked = reloc.locked(frame.t);
      snap.conf = reloc.bound ? reloc.conf_deg() : 99;
    }
    std::lock_guard<std::mutex> lock(mtx);
    snap.serial = ++serial;
    published = snap;
    if (snap.initialized && snap.healthy)
      last_good = snap;
    vision_ms += spent;
    reloc_stats = reloc.stats;
    for (const auto &e : reloc.stats.log) {
      char buf[300];
      snprintf(buf, sizeof buf, "{\"k\":\"r\",\"w\":%d,", reloc.world);
      snprintf(buf + strlen(buf), sizeof buf - strlen(buf), "\"t\":%.3f,\"dyaw\":%.4f,\"dp\":[%.4f,%.4f,%.4f],\"n\":%.0f,\"fit\":%.2f,\"m2\":%.2f,\"sR\":%.4f,\"sP\":%.4f}",
               e[0], e[1], e[2], e[3], e[4], e[5], e[6], e[7], e[8], e[9]);
      print_line(buf);
    }
    reloc.stats.log.clear();
    ++vision_updates;
    update_ms.push_back(spent);
  }
}

static Quaterniond qexp(const Vector3d &v) {
  const double n = v.norm();
  return n > 1e-12 ? Quaterniond(Eigen::AngleAxisd(n, v / n)) : Quaterniond::Identity();
}

static Vector3d qlog(const Quaterniond &q0) {
  Quaterniond q = q0.w() < 0 ? Quaterniond(-q0.w(), -q0.x(), -q0.y(), -q0.z()) : q0;
  const Eigen::AngleAxisd aa(q);
  return aa.angle() * aa.axis();
}

static void propagate(const Snapshot &s, const Imu &a, const Imu &b, Nav &nav, bool hold = false) {
  const double dt = b.t - nav.t;
  if (dt <= 0)
    return;
  const Vector3d acc = s.acc * (0.5 * (a.a + b.a) - s.ba);
  const Vector3d rate = s.gyro * (0.5 * (a.w + b.w) - s.bg - s.tg * acc);
  const Vector3d half = rate * dt * 0.5;
  if (hold) {
    nav.v.setZero();
  } else {
    const Vector3d world = (nav.q * qexp(half)) * acc - Vector3d(0, 0, s.gravity);
    nav.p += nav.v * dt + 0.5 * world * dt * dt;
    nav.v += world * dt;
  }
  nav.q = (nav.q * qexp(rate * dt)).normalized();
  nav.t = b.t;
}

static bool read_exact(void *to, size_t n) { return fread(to, 1, n, stdin) == n; }

int main(int argc, char **argv) try {
  if (argc < 2) {
    fprintf(stderr, "usage: anda_engine {estimator_config.yaml|-} [clave=valor ...] < stream\n"
                    "  '-' = sin calibración: solo valida la entrada, nunca publica pose.\n");
    return 2;
  }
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
  std::deque<Imu> window;  // últimos 0,3 s para detectar quietud
  Snapshot snap;
  Nav nav;
  Vector3d offset_p = Vector3d::Zero(); // corrección visual aún no aplicada a la salida
  Vector3d offset_r = Vector3d::Zero(); // ídem en rotación (marco mundo, rad)
  Correction shown;                     // corrección de relocalización que se muestra (llega suavizada)
  long shown_epoch = -1;
  double mask_slow_deg = 0, mask_slow_m = 0, mask_all_deg = 0, mask_all_m = 0; // corrección aplicada (total / con la cabeza casi quieta)
  long relocks_shown = 0;
  double origin = -1, next_frame = 0, last_out = -1, last_imu = -1, invalid_since = -1, last_status = -1, latency_ms = 0;
  double blank_until = -1, still_moving_since = -1;
  int64_t origin_ns = 0, cpu_mark = clock_ns(CLOCK_PROCESS_CPUTIME_ID), wall_mark = clock_ns();
  const int64_t cpu_start = cpu_mark, wall_start = wall_mark;
  long frames_in = 0, frames_used = 0, frames_dropped = 0, imu_in = 0, poses = 0, resets = 0, gaps = 0, updates_mark = 0;
  long jumps = 0, divergences = 0;
  long broken_resets = 0;
  double first_valid = -1, rate_dps = 0;
  bool was_initialized = false, still = false;

  auto request_reset = [&] {
    std::lock_guard<std::mutex> lock(mtx);
    reset_requested = true;
    ++resets;
    wake.notify_one();
    was_initialized = false;
    snap.initialized = false;
    history.clear();
  };

  // Parámetros leídos una vez: el bucle corre a ritmo de IMU (hasta 1 kHz) y no debe buscar en el std::map.
  const double k_fast_dps = arg["fast_dps"];
  const double k_hold_still = arg["hold_still"];
  const double k_jump_deg = arg["jump_deg"];
  const double k_jump_m = arg["jump_m"];
  const double k_lost_reset_s = arg["lost_reset_s"];
  const double k_mask = arg["mask"];
  const double k_mask_dps = arg["mask_dps"];
  const double k_mask_lin_gain = arg["mask_lin_gain"];
  const double k_mask_mps = arg["mask_mps"];
  const double k_mask_rot_gain = arg["mask_rot_gain"];
  const double k_mask_rot_m = arg["mask_rot_m"];
  const double k_max_speed = arg["max_speed"];
  const double k_pos_sigma_m = arg["pos_sigma_m"];
  const double k_reloc_rate_dps = arg["reloc_rate_dps"];
  const double k_reloc_rate_mps = arg["reloc_rate_mps"];
  const double k_reloc_smooth_ms = arg["reloc_smooth_ms"];
  const double k_reloc_v3 = arg["reloc_v3"];
  const double k_relock_deg = arg["relock_deg"];
  const double k_relock_m = arg["relock_m"];
  const double k_smooth_ms = arg["smooth_ms"];
  const double k_smooth_rot_ms = arg["smooth_rot_ms"];
  const double k_still_vel = arg["still_vel"];
  const double k_tilt_sigma_deg = arg["tilt_sigma_deg"];
  const double k_vision_hz = arg["vision_hz"];
  const double k_vision_hz_fast = arg["vision_hz_fast"];
  // imu_hz > 0: el estimador recibe la IMU promediada a ese ritmo (la salida sigue propagando cada muestra).
  const double k_imu_hz = arg["imu_hz"], k_sync = arg["sync"];
  Imu sum{0, Vector3d::Zero(), Vector3d::Zero()};
  int sum_n = 0;
  double sum_from = 0;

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
      // Antes de inicializar se ofrecen todas las imágenes; después, a vision_hz según el reloj del sensor
      // (vision_hz_fast durante giros rápidos).
      const double hz = k_vision_hz_fast > 0 && rate_dps > k_fast_dps ? k_vision_hz_fast : k_vision_hz;
      if (was_initialized && t < next_frame - 0.02)
        continue;
      next_frame = was_initialized ? std::max(next_frame + 1.0 / hz, t + 0.5 / hz) : t + 1.0 / hz;
      if (was_initialized && hz != k_vision_hz)
        next_frame = std::min(next_frame, t + 1.0 / hz);
      Frame frame;
      frame.t = t;
      frame.left = cv::Mat(height, w, CV_8UC1, payload.data() + 8).clone();
      frame.right = cv::Mat(height, w, CV_8UC1, payload.data() + 8 + (size_t)w * height).clone();
      std::unique_lock<std::mutex> lock(mtx);
      // sync=1 (grabaciones, no en vivo): la entrada espera al hilo visual, así no se pierde ningún cuadro aunque la
      // máquina sea lenta y cpu_s / duración mide el coste real por segundo de datos.
      if (k_sync > 0)
        idle.wait_for(lock, std::chrono::seconds(2), [] { return !has_frame && !vision_busy; });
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
      window.clear();
      request_reset();
    }

    window.push_back(sample);
    while (window.size() > 1 && window.front().t < sample.t - 0.3)
      window.pop_front();
    still = imu_still(window, snap.bg);
    rate_dps = 0.9 * rate_dps + 0.1 * (sample.w - snap.bg).norm() * 180 / M_PI;

    long serial_before = snap.serial;
    Snapshot fresh;
    {
      std::lock_guard<std::mutex> lock(mtx);
      if (calibrated && !reset_requested) {
        bool ready = k_imu_hz <= 0;
        Imu out = sample;
        if (!ready) {
          if (sum_n == 0 || gap)
            sum = {0, Vector3d::Zero(), Vector3d::Zero()}, sum_n = 0, sum_from = sample.t;
          sum.t += sample.t, sum.w += sample.w, sum.a += sample.a, ++sum_n;
          if (sample.t - sum_from >= 0.9 / k_imu_hz)
            out = {sum.t / sum_n, sum.w / sum_n, sum.a / sum_n}, ready = true, sum_n = 0;
        }
        if (ready) {
          vision_imu.push_back(out);
          while (vision_imu.size() > 6000)
            vision_imu.pop_front();
          wake.notify_one();
        }
      }
      if (published.serial != snap.serial) // copiar el estado solo cuando cambia
        fresh = published;
      else
        fresh.serial = snap.serial;
    }
    history.push_back(sample);
    while (history.size() > 1 && history[1].t < sample.t - 5)
      history.pop_front();

    const bool hold = k_hold_still > 0 && still;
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
          const Vector3d dp = old.p - nav.p;
          const Vector3d dr = qlog(old.q * nav.q.conjugate());
          const bool jump = (k_jump_m > 0 && (offset_p + dp).norm() > k_jump_m) ||
                            (k_jump_deg > 0 && (offset_r + dr).norm() * 180 / M_PI > k_jump_deg);
          if (jump) { // un salto grande no se disimula: se apaga un instante y se muestra la nueva pose
            ++jumps;
            offset_p.setZero(), offset_r.setZero();
            if (k_jump_deg > 0)
              blank_until = sample.t + 0.3;
          } else {
            offset_p += dp;
            if (k_smooth_rot_ms > 0)
              offset_r += dr;
          }
        } else {
          offset_p.setZero(), offset_r.setZero();
        }
        was_initialized = true;
      }
    }
    if (snap.initialized && history.size() > 1) {
      const Vector3d before = nav.p;
      propagate(snap, history[history.size() - 2], history.back(), nav);
      if (hold) // quieto: la posición de salida no se mueve; al moverse de nuevo se recupera con smooth_ms
        offset_p -= nav.p - before;
    }

    // Salida a 200 Hz de reloj de sensor como máximo.
    if (last_out >= 0 && sample.t - last_out < 0.0049)
      continue;
    const double dt = last_out < 0 ? 0 : sample.t - last_out;
    last_out = sample.t;
    if (!hold)
      offset_p *= k_smooth_ms > 0 ? std::exp(-dt / (k_smooth_ms * 1e-3)) : 0.0;
    offset_r *= k_smooth_rot_ms > 0 ? std::exp(-dt / (k_smooth_rot_ms * 1e-3)) : 0.0;
    const long frame_id = k_reloc_v3 > 0 ? snap.world : snap.epoch;
    if (shown_epoch != frame_id) {
      if (k_reloc_v3 > 0 && shown_epoch >= 0 && snap.initialized)
        blank_until = sample.t + 0.15; // cambio de marco (p. ej. relocalizado en el mapa anterior)
      shown = snap.corr, shown_epoch = frame_id;
    } else if (k_mask > 0 && snap.initialized) {
      // Diferencia entre la corrección del mapa y la mostrada, expresada alrededor del usuario: giro dy en torno a su
      // posición y desplazamiento e de su posición. Se aplica a un ritmo que crece con el movimiento de la cabeza.
      const Vector3d u = shown.apply(nav.p + offset_p);
      const double dy = std::atan2(std::sin(snap.corr.yaw - shown.yaw), std::cos(snap.corr.yaw - shown.yaw));
      const Vector3d e = snap.corr.apply(nav.p + offset_p) - u;
      const double w = (sample.w - snap.bg).norm(), lin = nav.v.norm();
      if (std::abs(dy) * 180 / M_PI > k_relock_deg || e.norm() > k_relock_m) {
        shown = snap.corr; // salto grande: no se disimula, negro un instante
        blank_until = sample.t + 0.15;
        ++relocks_shown;
      } else {
        const double my = (k_mask_dps * M_PI / 180 + k_mask_rot_gain * w) * dt;
        const double mt = (k_mask_mps + k_mask_lin_gain * lin + k_mask_rot_m * w) * dt;
        const double a = std::max(-my, std::min(my, dy));
        const Vector3d b = e.norm() > mt ? Vector3d(e * (mt / e.norm())) : e;
        shown.T = Eigen::AngleAxisd(a, Vector3d::UnitZ()) * (shown.T - u) + u + b;
        shown.yaw += a;
        mask_all_deg += std::abs(a) * 180 / M_PI, mask_all_m += b.norm();
        if (w < 10 * M_PI / 180 && lin < 0.1)
          mask_slow_deg += std::abs(a) * 180 / M_PI, mask_slow_m += b.norm();
      }
    } else {
      const double u = k_reloc_smooth_ms > 0 ? 1 - std::exp(-dt / (k_reloc_smooth_ms * 1e-3)) : 1.0;
      double dyaw = u * (snap.corr.yaw - shown.yaw);
      Vector3d dT = u * (snap.corr.T - shown.T);
      if (k_reloc_rate_dps > 0) { // por debajo de lo que se percibe como movimiento del mundo
        const double my = k_reloc_rate_dps * M_PI / 180 * dt, mt = k_reloc_rate_mps * dt;
        dyaw = std::max(-my, std::min(my, snap.corr.yaw - shown.yaw));
        dT = snap.corr.T - shown.T;
        if (dT.norm() > mt)
          dT *= mt / dT.norm();
      }
      shown.yaw += dyaw;
      shown.T += dT;
    }

    // Integridad: quieto según la IMU pero el filtro cree que se mueve -> divergencia.
    bool diverged = false;
    if (k_still_vel > 0 && snap.initialized && still && snap.nav.v.norm() > k_still_vel) {
      if (still_moving_since < 0)
        still_moving_since = sample.t;
      diverged = sample.t - still_moving_since > 0.5;
    } else {
      still_moving_since = -1;
    }
    const bool confident = (k_tilt_sigma_deg <= 0 || snap.sig_tilt < k_tilt_sigma_deg) &&
                           (k_pos_sigma_m <= 0 || snap.sig_pos < k_pos_sigma_m);
    const bool valid = snap.initialized && snap.healthy && confident && !diverged && sample.t >= blank_until &&
                       sample.t - snap.nav.t < 0.5;
    const char *state = !calibrated ? "NO_CALIB" : !snap.initialized ? "INIT" : valid ? "TRACKING" : "COASTING";
    if (valid) {
      invalid_since = -1;
      if (first_valid < 0)
        first_valid = sample.t;
    } else if (snap.initialized && invalid_since < 0) {
      invalid_since = sample.t;
    }
    latency_ms = (clock_ns() - h.sent_ns) * 1e-6;
    const Vector3d p = snap.initialized ? shown.apply(nav.p + offset_p) : Vector3d::Zero();
    const Quaterniond q = snap.initialized ? Quaterniond((Quaterniond(shown.Rz()) * qexp(offset_r) * nav.q).normalized()) : Quaterniond::Identity();
    char line[640];
    snprintf(line, sizeof line,
             "{\"k\":\"p\",\"t\":%lld,\"p\":[%.9g,%.9g,%.9g],\"q\":[%.9g,%.9g,%.9g,%.9g],\"s\":\"%s\",\"valid\":%d,\"e\":%ld,\"lat\":%.3f,\"age\":%.1f,"
             "\"still\":%d,\"st\":%.3g,\"sp\":%.3g,\"rs\":%ld,\"lk\":%d,\"cf\":%.3g}",
             (long long)h.t_ns, p.x(), p.y(), p.z(), q.w(), q.x(), q.y(), q.z(), state, valid, k_reloc_v3 > 0 ? (long)snap.world : resets, latency_ms,
             snap.initialized ? (sample.t - snap.nav.t) * 1e3 : -1.0, (int)still, std::min(snap.sig_tilt, 99.0), std::min(snap.sig_pos, 99.0), resets,
             (int)(valid && snap.locked), std::min(snap.conf, 99.0));
    print_line(line);
    ++poses;

    // Pérdida prolongada, divergencia o estado absurdo: estimador nuevo (nueva época; hay que volver a anclar el suelo).
    if (snap.initialized && ((invalid_since >= 0 && sample.t - invalid_since > k_lost_reset_s) || nav.v.norm() > k_max_speed ||
                             (diverged && sample.t - still_moving_since > 1.5) || snap.broken)) {
      divergences += diverged;
      broken_resets += snap.broken;
      invalid_since = -1, still_moving_since = -1;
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
  char line[1800];
  snprintf(line, sizeof line,
           "{\"k\":\"end\",\"duration_s\":%.3f,\"wall_s\":%.3f,\"imu\":%ld,\"frames\":%ld,\"frames_used\":%ld,\"frames_dropped\":%ld,\"poses\":%ld,"
           "\"updates\":%ld,\"cpu_s\":%.3f,\"cpu_vision_s\":%.3f,\"update_ms_p50\":%.2f,\"update_ms_p95\":%.2f,\"first_valid_s\":%.3f,"
           "\"resets\":%ld,\"imu_gaps\":%ld,\"peak_rss_kib\":%ld,\"jumps\":%ld,\"divergences\":%ld,\"warm_starts\":%ld,\"reloc_ms\":%.1f,\"reloc_kf\":%ld,\"reloc_q\":%ld,\"reloc_ok\":%ld,\"reloc_rej\":%ld,\"reloc_few\":%ld,\"reloc_pairs\":%ld,\"reloc_kfpts\":%ld,"
           "\"batches\":%ld,\"fused\":%ld,\"relocks\":%ld,\"inconsistent\":%ld,\"global_tries\":%ld,\"binds\":%ld,\"abandons\":%ld,\"culled\":%ld,"
           "\"dead_pts\":%ld,\"relocks_shown\":%ld,\"mask_slow_deg\":%.3f,\"mask_slow_m\":%.4f,\"mask_all_deg\":%.3f,\"mask_all_m\":%.4f,"
           "\"init_still\":%ld,\"init_vi\":%ld,\"init_late\":%ld,\"broken_resets\":%ld,\"nis\":%.3f}",
           last_imu, (clock_ns() - wall_start) * 1e-9, imu_in, frames_in, frames_used, frames_dropped, poses, vision_updates,
           (clock_ns(CLOCK_PROCESS_CPUTIME_ID) - cpu_start) * 1e-9, vision_ms * 1e-3, pct(0.5), pct(0.95), first_valid, resets, gaps,
           usage.ru_maxrss, jumps, divergences, warm_starts, reloc_ms, reloc_stats.keyframes, reloc_stats.queries, reloc_stats.matches_ok,
           reloc_stats.rejected, reloc_stats.few, reloc_stats.pairs, reloc_stats.pairs_kf, reloc_stats.batches, reloc_stats.fused, reloc_stats.relocks,
           reloc_stats.inconsistent, reloc_stats.global_tries, reloc_stats.binds, reloc_stats.abandons, reloc_stats.culled, reloc_stats.dead_pts,
           relocks_shown, mask_slow_deg, mask_slow_m, mask_all_deg, mask_all_m, init_modes[1], init_modes[2], init_modes[3], broken_resets, lite_nis);
  print_line(line);
} catch (const std::exception &error) {
  fprintf(stderr, "%s\n", error.what());
  return 1;
}
