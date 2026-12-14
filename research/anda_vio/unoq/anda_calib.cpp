// anda_calib: comprobaciones y medidas sobre un flujo grabado (stream.h), en la placa o en el PC.
//
//   anda_calib info   SESION.stream
//       Ritmos, huecos, orden temporal, solape IMU/estéreo, tamaño y brillo de imagen, unidades probables de la IMU
//       (|a| ≈ 9,8 en reposo; giróscopo en rad/s o en °/s) y ruido en los tramos quietos.
//   anda_calib imucam SESION.stream kalibr_imucam_chain.yaml [--max-dt 0.08]
//       Rotación IMU -> cámara izquierda y desfase temporal a partir de giros: compara la velocidad angular visual
//       (rotación relativa entre cuadros con la matriz esencial) con el giróscopo. Lee solo los intrínsecos de cam0.
//       La traslación IMU-cámara NO se observa así: hay que medirla o tomarla del diseño.
//
// La salida es JSON por stdout. Mide; no sustituye a una calibración Kalibr con patrón.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

#include "../stream.h"

struct Imu {
  double t;
  Eigen::Vector3d w, a;
};
struct Frame {
  double t;
  cv::Mat left;
  double mean;
};

static bool load(const char *path, std::vector<Imu> &imu, std::vector<Frame> &frames, bool keep_images, int &w, int &h, long &bad) {
  FILE *f = fopen(path, "rb");
  if (!f)
    return false;
  Header hd;
  std::vector<uint8_t> d;
  bad = 0;
  while (fread(&hd, sizeof hd, 1, f) == 1) {
    if (hd.len > (64u << 20))
      break;
    d.resize(hd.len);
    if (hd.len && fread(d.data(), 1, hd.len, f) != hd.len)
      break;
    const double t = hd.t_ns * 1e-9;
    if (hd.type == 'I' && hd.len == 48) {
      double v[6];
      std::memcpy(v, d.data(), 48);
      imu.push_back({t, {v[0], v[1], v[2]}, {v[3], v[4], v[5]}});
    } else if (hd.type == 'F' && hd.len >= 8) {
      uint32_t dim[2];
      std::memcpy(dim, d.data(), 8);
      w = dim[0], h = dim[1];
      if (hd.len != 8 + 2ull * w * h) {
        ++bad;
        continue;
      }
      cv::Mat l(h, w, CV_8UC1, d.data() + 8);
      Frame fr{t, keep_images ? l.clone() : cv::Mat(), cv::mean(l)[0]};
      frames.push_back(fr);
    } else {
      ++bad;
    }
  }
  fclose(f);
  return true;
}

template <class T> static double rate(const std::vector<T> &v) {
  return v.size() > 1 ? (v.size() - 1) / (v.back().t - v.front().t) : 0;
}

static int info(const char *path) {
  std::vector<Imu> imu;
  std::vector<Frame> fr;
  int w = 0, h = 0;
  long bad = 0;
  if (!load(path, imu, fr, false, w, h, bad))
    return perror(path), 1;
  long back_imu = 0, back_fr = 0, gaps = 0;
  double max_gap = 0;
  for (size_t i = 1; i < imu.size(); i++) {
    const double dt = imu[i].t - imu[i - 1].t;
    back_imu += dt <= 0, gaps += dt > 0.02, max_gap = std::max(max_gap, dt);
  }
  double max_fgap = 0, dark = 0;
  for (size_t i = 1; i < fr.size(); i++)
    back_fr += fr[i].t <= fr[i - 1].t, max_fgap = std::max(max_fgap, fr[i].t - fr[i - 1].t);
  for (const auto &f : fr)
    dark += f.mean < 15;
  // Tramos quietos: ventanas de 1 s con giro y aceleración casi constantes.
  std::vector<double> anorm, wstd, astd;
  double wmax = 0;
  for (const auto &s : imu)
    wmax = std::max(wmax, s.w.norm());
  for (size_t i = 0; i < imu.size();) {
    size_t j = i;
    while (j < imu.size() && imu[j].t - imu[i].t < 1.0)
      ++j;
    if (j - i > 20) {
      Eigen::Vector3d mw = Eigen::Vector3d::Zero(), ma = Eigen::Vector3d::Zero();
      for (size_t k = i; k < j; k++)
        mw += imu[k].w, ma += imu[k].a;
      mw /= double(j - i), ma /= double(j - i);
      double sw = 0, sa = 0;
      for (size_t k = i; k < j; k++)
        sw += (imu[k].w - mw).squaredNorm(), sa += (imu[k].a - ma).squaredNorm();
      sw = std::sqrt(sw / (3.0 * (j - i))), sa = std::sqrt(sa / (3.0 * (j - i)));
      if (sa < 0.08 * std::max(1.0, ma.norm() / 9.81) && sw < 0.02 * (wmax > 20 ? 57.3 : 1))
        anorm.push_back(ma.norm()), wstd.push_back(sw), astd.push_back(sa);
    }
    i = j;
  }
  auto med = [](std::vector<double> v) {
    if (v.empty())
      return -1.0;
    std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
    return v[v.size() / 2];
  };
  const double ir = rate(imu), a = med(anorm);
  const char *acc_units = a < 0 ? "sin tramo quieto" : std::abs(a - 9.81) < 0.6 ? "m/s2" : std::abs(a - 1) < 0.1 ? "g (multiplicar por 9.81)" : "desconocidas";
  const char *gyro_units = wmax > 20 ? "probablemente grados/s (pico > 20)" : "rad/s compatible";
  const double t0 = std::max(imu.empty() ? 0 : imu.front().t, fr.empty() ? 0 : fr.front().t);
  const double t1 = std::min(imu.empty() ? 0 : imu.back().t, fr.empty() ? 0 : fr.back().t);
  printf("{\"imu\":%zu,\"imu_hz\":%.1f,\"imu_backwards\":%ld,\"imu_gaps_20ms\":%ld,\"imu_max_gap_ms\":%.1f,"
         "\"frames\":%zu,\"frame_hz\":%.2f,\"frame_backwards\":%ld,\"frame_max_gap_ms\":%.1f,\"bad_packets\":%ld,\"size\":[%d,%d],"
         "\"dark_frames\":%.0f,\"overlap_s\":%.2f,\"cam_minus_imu_start_s\":%.4f,\"still_windows\":%zu,\"acc_norm_still\":%.3f,"
         "\"acc_units\":\"%s\",\"gyro_peak\":%.2f,\"gyro_units\":\"%s\",\"gyro_std_still\":%.5f,\"acc_std_still\":%.4f,"
         "\"gyro_noise_density\":%.3g,\"acc_noise_density\":%.3g}\n",
         imu.size(), ir, back_imu, gaps, max_gap * 1e3, fr.size(), rate(fr), back_fr, max_fgap * 1e3, bad, w, h, dark, t1 - t0,
         (fr.empty() || imu.empty()) ? 0.0 : fr.front().t - imu.front().t, anorm.size(), a, acc_units, wmax, gyro_units, med(wstd),
         med(astd), med(wstd) > 0 && ir > 0 ? med(wstd) / std::sqrt(ir) : -1.0, med(astd) > 0 && ir > 0 ? med(astd) / std::sqrt(ir) : -1.0);
  return 0;
}

static int imucam(const char *path, const char *yaml, double max_dt) {
  cv::FileStorage fs(yaml, cv::FileStorage::READ);
  if (!fs.isOpened())
    return fprintf(stderr, "no se puede leer %s\n", yaml), 1;
  std::vector<double> in, dist;
  fs["cam0"]["intrinsics"] >> in;
  fs["cam0"]["distortion_coeffs"] >> dist;
  std::string model;
  fs["cam0"]["distortion_model"] >> model;
  if (in.size() != 4 || dist.size() != 4)
    return fprintf(stderr, "cam0 necesita intrinsics [fu,fv,cu,cv] y 4 distortion_coeffs (usar rig_to_kalibr.py)\n"), 1;
  const cv::Matx33d K(in[0], 0, in[2], 0, in[1], in[3], 0, 0, 1);
  const cv::Vec4d D(dist[0], dist[1], dist[2], dist[3]);
  auto undist = [&](const std::vector<cv::Point2f> &p) {
    std::vector<cv::Point2f> o;
    if (model == "equidistant")
      cv::fisheye::undistortPoints(p, o, K, D);
    else
      cv::undistortPoints(p, o, K, D);
    return o;
  };
  std::vector<Imu> imu;
  std::vector<Frame> fr;
  int w = 0, h = 0;
  long bad = 0;
  if (!load(path, imu, fr, true, w, h, bad) || imu.size() < 100 || fr.size() < 10)
    return fprintf(stderr, "flujo insuficiente\n"), 1;
  // Velocidad angular visual entre cuadros consecutivos (marco de la cámara izquierda).
  struct Obs {
    double ta, tb;
    Eigen::Vector3d w;
  };
  std::vector<Obs> obs;
  std::vector<cv::Point2f> prev;
  for (size_t k = 1; k < fr.size(); k++) {
    std::vector<cv::Point2f> a;
    cv::goodFeaturesToTrack(fr[k - 1].left, a, 300, 0.01, 12);
    if (a.size() < 40)
      continue;
    std::vector<cv::Point2f> b;
    std::vector<uchar> st;
    std::vector<float> err;
    cv::calcOpticalFlowPyrLK(fr[k - 1].left, fr[k].left, a, b, st, err, cv::Size(21, 21), 3);
    std::vector<cv::Point2f> pa, pb;
    for (size_t i = 0; i < a.size(); i++)
      if (st[i])
        pa.push_back(a[i]), pb.push_back(b[i]);
    if (pa.size() < 30)
      continue;
    const auto na = undist(pa), nb = undist(pb);
    cv::Mat mask;
    const cv::Mat E = cv::findEssentialMat(na, nb, 1.0, cv::Point2d(0, 0), cv::RANSAC, 0.999, 1.0 / in[0], mask);
    if (E.rows != 3)
      continue;
    cv::Mat R, t;
    if (cv::recoverPose(E, na, nb, R, t, 1.0, cv::Point2d(0, 0), mask) < 25)
      continue;
    cv::Mat rv;
    cv::Rodrigues(R, rv); // x_b = R x_a: R = rotación del cuadro a al b; el giro de la cámara es Rᵀ
    const double dt = fr[k].t - fr[k - 1].t;
    if (dt <= 0 || dt > 0.2)
      continue;
    const Eigen::Vector3d wv = -Eigen::Vector3d(rv.at<double>(0), rv.at<double>(1), rv.at<double>(2)) / dt;
    if (wv.norm() > 0.3) // los giros lentos no aportan dirección
      obs.push_back({fr[k - 1].t, fr[k].t, wv});
  }
  if (obs.size() < 20)
    return fprintf(stderr, "solo %zu pares con giro > 0,3 rad/s: gira las gafas en los tres ejes delante de una escena con textura\n", obs.size()), 1;
  auto gyro_mean = [&](double ta, double tb, Eigen::Vector3d &m) {
    m.setZero();
    int n = 0;
    for (const auto &s : imu)
      if (s.t >= ta && s.t <= tb)
        m += s.w, ++n;
    if (n)
      m /= n;
    return n > 0;
  };
  double best = 1e18, best_dt = 0;
  Eigen::Matrix3d best_R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d best_b = Eigen::Vector3d::Zero();
  size_t best_n = 0;
  double best_scale = 1;
  for (double off = -max_dt; off <= max_dt + 1e-9; off += 0.001) { // t_imu = t_cam + off
    std::vector<Eigen::Vector3d> C, I;
    for (const auto &o : obs) {
      Eigen::Vector3d m;
      if (gyro_mean(o.ta + off, o.tb + off, m))
        C.push_back(o.w), I.push_back(m);
    }
    if (C.size() < 20)
      continue;
    Eigen::Vector3d mc = Eigen::Vector3d::Zero(), mi = Eigen::Vector3d::Zero();
    for (size_t i = 0; i < C.size(); i++)
      mc += C[i], mi += I[i];
    mc /= C.size(), mi /= C.size();
    Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
    double nc = 0, ni = 0;
    for (size_t i = 0; i < C.size(); i++)
      H += (I[i] - mi) * (C[i] - mc).transpose(), nc += (C[i] - mc).squaredNorm(), ni += (I[i] - mi).squaredNorm();
    Eigen::JacobiSVD<Eigen::Matrix3d> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3d R = svd.matrixV() * svd.matrixU().transpose(); // C ≈ R I
    if (R.determinant() < 0) {
      Eigen::Matrix3d V = svd.matrixV();
      V.col(2) *= -1;
      R = V * svd.matrixU().transpose();
    }
    double res = 0;
    for (size_t i = 0; i < C.size(); i++)
      res += (C[i] - mc - R * (I[i] - mi)).squaredNorm();
    res = std::sqrt(res / C.size());
    if (res < best)
      best = res, best_dt = off, best_R = R, best_n = C.size(), best_b = mi - R.transpose() * mc, best_scale = std::sqrt(nc / std::max(1e-12, ni));
  }
  const Eigen::Quaterniond q(best_R);
  printf("{\"pairs\":%zu,\"timeshift_cam_imu\":%.4f,\"residual_rad_s\":%.4f,\"gyro_scale_visual_over_imu\":%.3f,"
         "\"R_cam0_imu\":[[%.6f,%.6f,%.6f],[%.6f,%.6f,%.6f],[%.6f,%.6f,%.6f]],\"q_cam0_imu_wxyz\":[%.6f,%.6f,%.6f,%.6f],"
         "\"gyro_bias\":[%.5f,%.5f,%.5f],\"edge_of_search\":%s}\n",
         best_n, best_dt, best, best_scale, best_R(0, 0), best_R(0, 1), best_R(0, 2), best_R(1, 0), best_R(1, 1), best_R(1, 2), best_R(2, 0),
         best_R(2, 1), best_R(2, 2), q.w(), q.x(), q.y(), q.z(), best_b.x(), best_b.y(), best_b.z(),
         std::abs(std::abs(best_dt) - max_dt) < 0.0015 ? "true" : "false");
  if (std::abs(best_scale - 1) > 0.15)
    fprintf(stderr, "AVISO: escala giro visual/IMU = %.2f (¿giróscopo en grados/s? ¿intrínsecos erróneos?)\n", best_scale);
  if (best > 0.2)
    fprintf(stderr, "AVISO: residuo alto (%.3f rad/s): ejes de la IMU, reloj común o intrínsecos dudosos\n", best);
  return 0;
}

int main(int argc, char **argv) {
  if (argc >= 3 && !strcmp(argv[1], "info"))
    return info(argv[2]);
  if (argc >= 4 && !strcmp(argv[1], "imucam")) {
    double max_dt = 0.08;
    for (int i = 4; i + 1 < argc; i += 2)
      if (!strcmp(argv[i], "--max-dt"))
        max_dt = atof(argv[i + 1]);
    return imucam(argv[2], argv[3], max_dt);
  }
  fprintf(stderr, "uso: anda_calib info SESION.stream\n     anda_calib imucam SESION.stream kalibr_imucam_chain.yaml [--max-dt 0.08]\n");
  return 2;
}
