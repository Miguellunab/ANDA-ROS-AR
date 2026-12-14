// Standalone OpenVINS reader for synchronized stereo and EuRoC-format IMU.
#include <cmath>
#include <algorithm>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>

#include <opencv2/imgcodecs.hpp>

#include "core/VioManager.h"
#include "state/State.h"
#include "utils/print.h"
#include "utils/sensor_data.h"

using Timestamp = int64_t;

std::ifstream input(const std::string &path) {
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("Cannot open " + path);
  }
  return file;
}

bool next_row(std::istream &file, std::string &row) {
  while (std::getline(file, row)) {
    if (!row.empty() && row.back() == '\r') {
      row.pop_back();
    }
    if (!row.empty() && row.front() != '#') {
      return true;
    }
  }
  return false;
}

int main(int argc, char **argv) try {
  if (argc != 5) {
    std::cerr << "usage: openvins_replay CONFIG DATASET OUTPUT THREADS\n";
    return 2;
  }
  auto parser = std::make_shared<ov_core::YamlParser>(argv[1]);
  ov_core::Printer::setPrintLevel("WARNING");
  ov_msckf::VioManagerOptions options;
  options.print_and_load(parser);
  if (!parser->successful() || options.state_options.num_cameras != 2 || !options.use_stereo) {
    throw std::runtime_error("Expected a valid OpenVINS stereo configuration");
  }
  options.num_opencv_threads = std::stoi(argv[4]);
  options.use_multi_threading_pubs = false;
  options.use_multi_threading_subs = false;
  ov_msckf::VioManager vio(options);

  const std::string mav = std::string(argv[2]) + "/mav0/";
  auto imu_file = input(mav + "imu0/data.csv");
  auto left_file = input(mav + "cam0/data.csv");
  auto right_file = input(mav + "cam1/data.csv");
  std::ofstream output(argv[3]);
  output.exceptions(std::ios::failbit | std::ios::badbit);
  output << "# timestamp [ns],p_x,p_y,p_z,q_w,q_x,q_y,q_z\n" << std::setprecision(17);

  Timestamp origin = 0, imu_ns = 0, last_cam = 0;
  auto feed_imu = [&] {
    std::string row;
    if (!next_row(imu_file, row)) {
      return false;
    }
    std::replace(row.begin(), row.end(), ',', ' ');
    std::istringstream fields(row);
    ov_core::ImuData sample;
    Timestamp stamp;
    if (!(fields >> stamp >> sample.wm.x() >> sample.wm.y() >> sample.wm.z()
                >> sample.am.x() >> sample.am.y() >> sample.am.z()) ||
        stamp <= imu_ns || !sample.wm.allFinite() || !sample.am.allFinite()) {
      throw std::runtime_error("Invalid or unordered IMU sample");
    }
    if (origin == 0) {
      origin = stamp;
    }
    imu_ns = stamp;
    sample.timestamp = (stamp - origin) * 1e-9;
    vio.feed_measurement_imu(sample);
    return true;
  };
  if (!feed_imu()) {
    throw std::runtime_error("Empty IMU stream");
  }

  std::string left, right;
  size_t poses = 0, frames = 0;
  while (next_row(left_file, left)) {
    if (!next_row(right_file, right) || left != right) {
      throw std::runtime_error("Expected matched stereo timestamps and filenames");
    }
    size_t filename_start = 0;
    Timestamp camera_ns = std::stoll(left, &filename_start);
    if (camera_ns <= last_cam || left.substr(filename_start) != "," + std::to_string(camera_ns) + ".png") {
      throw std::runtime_error("Invalid or unordered stereo row");
    }
    last_cam = camera_ns;
    ++frames;
    const auto state = vio.get_state();
    const Timestamp adjusted_ns = camera_ns + std::llround(state->_calib_dt_CAMtoIMU->value()(0) * 1e9);
    if (adjusted_ns < origin) {
      continue;
    }
    // Supply the first IMU sample strictly after the adjusted camera timestamp.
    while (imu_ns <= adjusted_ns && feed_imu()) {
    }
    if (imu_ns <= adjusted_ns) {
      continue;
    }

    ov_core::CameraData camera;
    camera.timestamp = (camera_ns - origin) * 1e-9;
    for (int id : {0, 1}) {
      auto image = cv::imread(mav + "cam" + std::to_string(id) + "/data/" +
                                  std::to_string(camera_ns) + ".png", cv::IMREAD_UNCHANGED);
      const auto intrinsics = options.camera_intrinsics.at(id);
      if (image.cols != intrinsics->w() || image.rows != intrinsics->h() ||
          (image.type() != CV_8UC1 && image.type() != CV_16UC1)) {
        throw std::runtime_error("Missing image or unexpected size/type at " + std::to_string(camera_ns));
      }
      if (image.type() == CV_16UC1) {
        // OpenVINS KLT takes mono8. Use a fixed linear conversion for every frame.
        image.convertTo(image, CV_8UC1, 1.0 / 256.0);
      }
      camera.sensor_ids.push_back(id);
      camera.images.push_back(image);
      camera.masks.push_back(options.use_mask ? options.masks.at(id) : cv::Mat::zeros(image.size(), CV_8UC1));
    }
    vio.feed_measurement_camera(camera);
    if (vio.initialized() && state->_timestamp == camera.timestamp) {
      const auto position = state->_imu->pos();
      const auto quat = state->_imu->quat();
      const Timestamp stamp = camera_ns + std::llround(state->_calib_dt_CAMtoIMU->value()(0) * 1e9);
      output << stamp << ',' << position.x() << ',' << position.y() << ',' << position.z()
             << ',' << quat.w() << ',' << quat.x() << ',' << quat.y() << ',' << quat.z() << '\n';
      ++poses;
    }
  }
  if (next_row(right_file, right) || poses == 0) {
    throw std::runtime_error("Unmatched stereo rows or no initialized poses");
  }
  output.close();
  std::cout << "Stereo pairs: " << frames << ", poses: " << poses << '\n';
} catch (const std::exception &error) {
  std::cerr << error.what() << '\n';
  return 1;
}
