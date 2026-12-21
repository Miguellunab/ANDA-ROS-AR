// ANDA VIO experimental: OpenVINS a frecuencia visual reducida + pose causal a ritmo de IMU.
// Offline sobre formato ASL. La pose en t solo usa imágenes ya "terminadas de procesar" en t.
#include <algorithm>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>

#include <opencv2/imgcodecs.hpp>

#include "core/VioManager.h"
#include "state/Propagator.h"
#include "state/State.h"
#include "utils/print.h"
#include "utils/sensor_data.h"

static double cpu_now() {
  timespec t;
  clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &t);
  return t.tv_sec + t.tv_nsec * 1e-9;
}

static std::vector<std::string> rows(const std::string &path) {
  std::ifstream file(path);
  if (!file)
    throw std::runtime_error("Cannot open " + path);
  std::vector<std::string> out;
  for (std::string row; std::getline(file, row);) {
    if (!row.empty() && row.back() == '\r')
      row.pop_back();
    if (!row.empty() && row[0] != '#')
      out.push_back(row);
  }
  return out;
}

struct Pose {
  Eigen::Vector3d p = Eigen::Vector3d::Zero();
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity(); // IMU -> mundo
};

int main(int argc, char **argv) try {
  if (argc < 4) {
    std::cerr << "usage: anda_vio CONFIG DATASET OUTDIR [stride= latency_ms= smooth_ms= smooth_rot_ms= blackout_s= blackout_len= min_support=]\n";
    return 2;
  }
  std::map<std::string, double> arg = {{"stride", 1}, {"latency_ms", 30}, {"smooth_ms", 0}, {"smooth_rot_ms", 0}, {"blackout_s", -1}, {"blackout_len", 0},
                                      {"min_support", 4}};
  for (int i = 4; i < argc; i++) {
    const std::string s = argv[i];
    const auto eq = s.find('=');
    if (eq == std::string::npos || !arg.count(s.substr(0, eq)))
      throw std::runtime_error("Unknown argument " + s);
    arg[s.substr(0, eq)] = std::stod(s.substr(eq + 1));
  }
  const int stride = std::max(1, (int)arg["stride"]);
  const double latency = arg["latency_ms"] * 1e-3, tau = arg["smooth_ms"] * 1e-3, tau_rot = arg["smooth_rot_ms"] * 1e-3;

  auto parser = std::make_shared<ov_core::YamlParser>(argv[1]);
  ov_core::Printer::setPrintLevel("WARNING");
  ov_msckf::VioManagerOptions options;
  options.print_and_load(parser);
  if (!parser->successful() || options.state_options.num_cameras != 2)
    throw std::runtime_error("Expected a valid OpenVINS stereo configuration");
  options.num_opencv_threads = 1;
  options.use_multi_threading_pubs = false;
  options.use_multi_threading_subs = false;
  ov_msckf::VioManager vio(options);

  const std::string mav = std::string(argv[2]) + "/mav0/";
  const auto imu = rows(mav + "imu0/data.csv");
  const auto cam = rows(mav + "cam0/data.csv");
  if (imu.empty() || cam.empty() || cam != rows(mav + "cam1/data.csv"))
    throw std::runtime_error("Empty streams or unmatched stereo rows");

  std::ofstream out(std::string(argv[3]) + "/trajectory.csv");
  out.exceptions(std::ios::failbit | std::ios::badbit);
  out << "# t_ns,p_x,p_y,p_z,q_w,q_x,q_y,q_z,valid\n" << std::setprecision(12);

  const long long origin = std::stoll(imu.front());
  size_t frame = 0, updates = 0, emitted = 0;
  std::ofstream health(std::string(argv[3]) + "/health.csv");
  health << "# t_s,slam,msckf\n";
  double cpu_vision = 0, cpu_imu = 0, cpu_decode = 0, first_pose = -1;
  std::vector<double> update_ms;

  // Corrección visual todavía no aplicada a la salida (salida = estimación + offset).
  Pose offset;
  double last_emit = -1, last_update = -1;
  bool healthy = false;
  int bad_updates = 0, good_updates = 0;

  auto predict = [&](double t_imu, Pose &pose) {
    if (!vio.initialized())
      return false;
    auto state = vio.get_state();
    Eigen::Matrix<double, 13, 1> x;
    Eigen::Matrix<double, 12, 12> cov;
    if (!vio.get_propagator()->fast_state_propagate(state, t_imu - state->_calib_dt_CAMtoIMU->value()(0), x, cov))
      return false;
    // JPL q_GtoI (xyzw) tiene las mismas componentes que Hamilton q_ItoG.
    pose.q = Eigen::Quaterniond(x(3), x(0), x(1), x(2)).normalized();
    pose.p = x.segment<3>(4);
    return true;
  };

  for (const auto &row : imu) {
    std::string text = row;
    std::replace(text.begin(), text.end(), ',', ' ');
    std::istringstream fields(text);
    long long stamp;
    ov_core::ImuData sample;
    if (!(fields >> stamp >> sample.wm.x() >> sample.wm.y() >> sample.wm.z() >> sample.am.x() >> sample.am.y() >> sample.am.z()))
      throw std::runtime_error("Invalid IMU row");
    const double t = (stamp - origin) * 1e-9;
    sample.timestamp = t;
    double mark = cpu_now();
    vio.feed_measurement_imu(sample);
    cpu_imu += cpu_now() - mark;

    // Procesa las imágenes cuyo resultado ya estaría disponible en t.
    while (frame < cam.size()) {
      const long long cam_ns = std::stoll(cam[frame]);
      const double cam_t = (cam_ns - origin) * 1e-9;
      const double toff = vio.get_state()->_calib_dt_CAMtoIMU->value()(0);
      if (t <= cam_t + toff + latency)
        break;
      const size_t index = frame++;
      // Antes de inicializar se usan todas las imágenes; después, una de cada `stride`.
      if (cam_t + toff < 0 || (vio.initialized() && index % stride != 0))
        continue;

      const double since_start = (cam_ns - std::stoll(cam.front())) * 1e-9;
      const bool dark = arg["blackout_s"] >= 0 && since_start >= arg["blackout_s"] && since_start < arg["blackout_s"] + arg["blackout_len"];
      ov_core::CameraData data;
      data.timestamp = cam_t;
      mark = cpu_now();
      for (int id : {0, 1}) {
        auto image = cv::imread(mav + "cam" + std::to_string(id) + "/data/" + std::to_string(cam_ns) + ".png", cv::IMREAD_UNCHANGED);
        const auto intrinsics = options.camera_intrinsics.at(id);
        const int scale = options.downsample_cameras ? 2 : 1;
        if (image.cols != intrinsics->w() * scale || image.rows != intrinsics->h() * scale)
          throw std::runtime_error("Missing image or unexpected size at " + std::to_string(cam_ns));
        if (image.type() == CV_16UC1)
          image.convertTo(image, CV_8UC1, 1.0 / 256.0);
        if (dark)
          image.setTo(0);
        data.sensor_ids.push_back(id);
        data.images.push_back(image);
        data.masks.push_back(options.use_mask ? options.masks.at(id) : cv::Mat::zeros(image.size(), CV_8UC1));
      }
      cpu_decode += cpu_now() - mark;

      Pose before, after;
      mark = cpu_now();
      const bool had = (tau > 0 || tau_rot > 0) && predict(t, before);
      vio.feed_measurement_camera(data);
      const bool has = had && predict(t, after);
      const double spent = cpu_now() - mark;
      cpu_vision += spent;
      update_ms.push_back(spent * 1e3);
      if (has) {
        offset.p += before.p - after.p;
        offset.q = (offset.q * before.q * after.q.conjugate()).normalized();
        // Un salto enorme no se disimula: se aplica de golpe.
        if (offset.p.norm() > 0.25 || offset.q.angularDistance(Eigen::Quaterniond::Identity()) > 0.15)
          offset = Pose();
      }
      if (vio.initialized()) {
        ++updates;
        last_update = t;
        // Salud: características que realmente sostienen el estado.
        const size_t support = vio.get_state()->_features_SLAM.size() + vio.get_good_features_MSCKF().size();
        health << t << ',' << vio.get_state()->_features_SLAM.size() << ',' << vio.get_good_features_MSCKF().size() << '\n';
        if (support < (size_t)arg["min_support"]) {
          ++bad_updates, good_updates = 0;
        } else {
          ++good_updates, bad_updates = 0;
        }
        if (bad_updates >= 3)
          healthy = false;
        if (good_updates >= 3)
          healthy = true;
      }
    }

    mark = cpu_now();
    Pose pose;
    if (predict(t, pose)) {
      if (last_emit >= 0) {
        offset.p *= tau > 0 ? std::exp(-(t - last_emit) / tau) : 0.0;
        offset.q = Eigen::Quaterniond::Identity().slerp(tau_rot > 0 ? std::exp(-(t - last_emit) / tau_rot) : 0.0, offset.q);
      }
      last_emit = t;
      pose.p += offset.p;
      pose.q = (offset.q * pose.q).normalized();
      // Sin visión reciente la predicción inercial deriva: no se muestra.
      const bool valid = healthy && t - last_update < 0.5;
      if (first_pose < 0 && valid)
        first_pose = t - (std::stoll(cam.front()) - origin) * 1e-9;
      out << stamp << ',' << pose.p.x() << ',' << pose.p.y() << ',' << pose.p.z() << ',' << pose.q.w() << ',' << pose.q.x() << ','
          << pose.q.y() << ',' << pose.q.z() << ',' << valid << '\n';
      ++emitted;
    }
    cpu_imu += cpu_now() - mark;
  }
  if (!emitted)
    throw std::runtime_error("Never initialized");
  std::sort(update_ms.begin(), update_ms.end());
  const double duration = (std::stoll(imu.back()) - origin) * 1e-9;
  std::ofstream stats(std::string(argv[3]) + "/stats.txt");
  stats << "duration_s=" << duration << "\nupdates=" << updates << "\ncpu_vision_s=" << cpu_vision << "\ncpu_imu_s=" << cpu_imu
        << "\ncpu_decode_s=" << cpu_decode << "\nfirst_valid_s=" << first_pose << "\nupdate_ms_p50=" << update_ms[update_ms.size() / 2]
        << "\nupdate_ms_p95=" << update_ms[update_ms.size() * 95 / 100] << '\n';
} catch (const std::exception &error) {
  std::cerr << error.what() << '\n';
  return 1;
}
