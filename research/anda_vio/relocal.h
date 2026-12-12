// Mapa local de keyframes y relocalización para fijar el marco del mundo.
//
// OpenVINS es odometría: su guiñada y su posición derivan sin límite. Las líneas se anclan en el mundo, así que
// esa deriva las mueve respecto al suelo real. Aquí se guarda, cada pocos decímetros o grados, un keyframe con los
// puntos 3D que OpenVINS ya estima (SLAM + MSCKF) y sus descriptores ORB. Al volver a ver una zona (pasados unos
// segundos), los puntos del keyframe se proyectan con la pose predicha, se emparejan con ORB del cuadro actual en
// una ventana pequeña y PnP-RANSAC da la pose medida. La diferencia se reduce a 4 grados de libertad (guiñada y
// traslación: la inclinación ya es observable con la gravedad) y se aplica con ganancia a la corrección
// VIO -> mundo corregido. Las líneas viven en el mundo corregido.
#pragma once
#include <array>
#include <cmath>
#include <memory>
#include <vector>

#include <Eigen/Dense>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>

#include "cam/CamBase.h"

static inline double clamp1(double x) { return x < -1 ? -1 : x > 1 ? 1 : x; }

struct Correction {
  double yaw = 0;                         // rad, alrededor de z del mundo
  Eigen::Vector3d T = Eigen::Vector3d::Zero();
  Eigen::Matrix3d Rz() const { return Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix(); }
  Eigen::Vector3d apply(const Eigen::Vector3d &p) const { return Rz() * p + T; }
};

struct RelocStats {
  long queries = 0, matches_ok = 0, rejected = 0, keyframes = 0, few = 0, pairs = 0, pairs_kf = 0;
  double last_dp = 0, last_dyaw = 0;
  std::vector<std::array<double, 10>> log; // t, dyaw°, dx, dy, dz, n, chi_fit, mahal, sR, sP
};

class Relocalizer {
public:
  struct Params {
    double kf_dist = 0.4, kf_deg = 20, min_age = 3.0, search_dist = 1.5, search_deg = 35, radius_px = 24;
    double max_dp = 0.3, max_dyaw_deg = 5, px_sigma = 1.5, r_inflate = 2, chi2_gate = 13.3;
    double q_yaw_deg = 0.05, q_pos_m = 0.01; // deriva de la odometría por raíz de segundo
    int min_inliers = 15, max_kf = 400, max_desc = 50;
  } P;
  Correction corr;
  RelocStats stats;
  Eigen::Matrix4d Pc = Eigen::Matrix4d::Zero(); // covarianza de la corrección (guiñada, T)
  double last_t = -1, t_now = 0;

  Relocalizer() : orb(cv::ORB::create(600, 1.2f, 1, 19, 0, 2, cv::ORB::FAST_SCORE, 31, 12)) {}

  void clear() {
    kfs.clear();
    corr = Correction();
    Pc.setZero();
    last_t = -1;
  }

  // Par estéreo con su calibración actual (OpenVINS la refina en línea).
  struct View {
    cv::Mat img[2], mask[2];
    std::shared_ptr<ov_core::CamBase> cam[2];
    Eigen::Matrix3d R_ItoC[2];
    Eigen::Vector3d p_IinC[2];
  };

  // R_wi, p_wi: pose VIO (IMU -> mundo VIO).
  void process(double t, const View &v, const Eigen::Matrix3d &R_wi, const Eigen::Vector3d &p_wi, bool query) {
    if (last_t >= 0) {
      const double dt = std::max(0.0, t - last_t), qy = P.q_yaw_deg * M_PI / 180;
      Pc.diagonal() += Eigen::Vector4d(qy * qy, P.q_pos_m * P.q_pos_m, P.q_pos_m * P.q_pos_m, P.q_pos_m * P.q_pos_m) * dt;
    }
    last_t = t_now = t;
    const cv::Mat &left = v.img[0], &mask = v.mask[0];
    const auto &cam = v.cam[0];
    const Eigen::Matrix3d &R_ItoC = v.R_ItoC[0];
    const Eigen::Vector3d &p_IinC = v.p_IinC[0];
    // Pose corregida actual de la cámara.
    const Eigen::Matrix3d Rz = corr.Rz();
    const Eigen::Matrix3d Rw = Rz * R_wi;
    const Eigen::Vector3d pw = corr.apply(p_wi);
    const Eigen::Matrix3d R_wc = Rw * R_ItoC.transpose();
    const Eigen::Vector3d c = pw - R_wc * p_IinC;
    const Eigen::Vector3d dir = R_wc.col(2);

    // ¿Keyframe nuevo? Lejos (en posición o ángulo) de todos los existentes.
    bool near = false;
    const Keyframe *best[2] = {nullptr, nullptr};
    double best_d[2] = {1e9, 1e9};
    for (const auto &k : kfs) {
      const double d = (k.c - c).norm(), a = std::acos(clamp1(k.dir.dot(dir))) * 180 / M_PI;
      if (d < P.kf_dist && a < P.kf_deg)
        near = true;
      if (query && t - k.t > P.min_age && d < P.search_dist && a < P.search_deg) {
        const double score = d + a / 30; // m + 30° ~ 1 m
        if (score < best_d[0])
          best[1] = best[0], best_d[1] = best_d[0], best[0] = &k, best_d[0] = score;
        else if (score < best_d[1])
          best[1] = &k, best_d[1] = score;
      }
    }

    std::vector<cv::KeyPoint> kps;
    cv::Mat desc;
    if (best[0] || !near) {
      detect(left, mask, kps, desc);
    }
    if (best[0]) {
      ++stats.queries;
      if (best[0] && try_match(*best[0], kps, desc, R_wc, c, Rw, pw, R_ItoC, p_IinC, cam))
        ++stats.matches_ok;
      else if (best[1] && try_match(*best[1], kps, desc, R_wc, c, Rw, pw, R_ItoC, p_IinC, cam))
        ++stats.matches_ok;
    }
    if (!near)
      add_keyframe(t, v, kps, desc, R_wi, p_wi);
  }

  size_t size() const { return kfs.size(); }

private:
  struct Keyframe {
    double t;
    Eigen::Vector3d c, dir;
    std::vector<Eigen::Vector3d> X; // mundo corregido
    std::vector<double> sz;         // sigma de profundidad estéreo (m)
    Eigen::Matrix4d Pk;             // incertidumbre de la corrección al crearlo
    cv::Mat desc;
  };
  std::vector<Keyframe> kfs;
  cv::Ptr<cv::ORB> orb;

  void detect(const cv::Mat &img, const cv::Mat &mask, std::vector<cv::KeyPoint> &kps, cv::Mat &desc) {
    // BRIEF sin orientación y a una sola escala: la cabeza apenas gira en roll y se vuelve a distancias parecidas.
    orb->detect(img, kps, mask.empty() ? cv::noArray() : (cv::Mat)(mask == 0));
    for (auto &kp : kps)
      kp.angle = 0;
    orb->compute(img, kps, desc);
  }

  // Keyframe: ORB de la izquierda triangulados con la derecha (búsqueda por descriptor + comprobación epipolar).
  void add_keyframe(double t, const View &v, const std::vector<cv::KeyPoint> &kl, const cv::Mat &dl, const Eigen::Matrix3d &R_wi,
                    const Eigen::Vector3d &p_wi) {
    if ((int)kl.size() < P.min_inliers)
      return;
    std::vector<cv::KeyPoint> kr;
    cv::Mat dr;
    detect(v.img[1], v.mask[1], kr, dr);
    if ((int)kr.size() < P.min_inliers)
      return;
    // C0 -> C1
    const Eigen::Matrix3d R01 = v.R_ItoC[1] * v.R_ItoC[0].transpose();
    const Eigen::Vector3d t01 = v.p_IinC[1] - R01 * v.p_IinC[0];
    const Eigen::Vector3d o1 = -R01.transpose() * t01; // centro de C1 en C0
    std::vector<Eigen::Vector3d> nr(kr.size());
    for (size_t j = 0; j < kr.size(); j++) {
      const cv::Point2f n = v.cam[1]->undistort_cv(kr[j].pt);
      nr[j] = R01.transpose() * Eigen::Vector3d(n.x, n.y, 1);
    }
    const double tol0 = P.px_sigma / std::max(1.0, v.cam[0]->get_K()(0, 0)), tol1 = P.px_sigma / std::max(1.0, v.cam[1]->get_K()(0, 0));
    Keyframe k;
    k.t = t;
    const Eigen::Matrix3d R_wc = corr.Rz() * R_wi * v.R_ItoC[0].transpose();
    k.c = corr.apply(p_wi) - R_wc * v.p_IinC[0];
    k.dir = R_wc.col(2);
    k.Pk = Pc;
    std::vector<int> rows;
    for (size_t i = 0; i < kl.size(); i++) {
      const cv::Point2f n = v.cam[0]->undistort_cv(kl[i].pt);
      const Eigen::Vector3d b0(n.x, n.y, 1);
      int best = -1, d1 = 256, d2 = 256;
      // Distancia del rayo derecho al plano epipolar (normal b0 x o1), en radianes aproximados.
      const Eigen::Vector3d nrm = b0.cross(o1).normalized();
      for (size_t j = 0; j < kr.size(); j++) {
        if (std::abs(nrm.dot(nr[j].normalized())) > 3 * tol1)
          continue;
        const int d = cv::norm(dl.row(i), dr.row(j), cv::NORM_HAMMING);
        if (d < d1)
          d2 = d1, d1 = d, best = j;
        else if (d < d2)
          d2 = d;
      }
      if (best < 0 || d1 > P.max_desc || d1 > 0.8 * d2)
        continue;
      // Punto medio entre rayos: d0*b0 = o1 + d1*b1.
      const Eigen::Vector3d b1 = nr[best];
      Eigen::Matrix2d A;
      A << b0.dot(b0), -b0.dot(b1), b0.dot(b1), -b1.dot(b1);
      const Eigen::Vector2d rhs(b0.dot(o1), b1.dot(o1));
      if (std::abs(A.determinant()) < 1e-9)
        continue;
      const Eigen::Vector2d s = A.inverse() * rhs;
      if (s(0) < 0.3 || s(0) > 6 || s(1) < 0.3)
        continue;
      const Eigen::Vector3d X0 = 0.5 * (s(0) * b0 + o1 + s(1) * b1);
      const Eigen::Vector3d X1 = R01 * X0 + t01;
      const Eigen::Vector2d e0 = X0.head<2>() / X0.z() - b0.head<2>();
      const cv::Point2f n1 = v.cam[1]->undistort_cv(kr[best].pt);
      const Eigen::Vector2d e1 = X1.head<2>() / X1.z() - Eigen::Vector2d(n1.x, n1.y);
      if (X1.z() < 0.3 || e0.norm() > tol0 * 1.5 || e1.norm() > tol1 * 1.5)
        continue;
      k.X.push_back(R_wc * X0 + k.c);
      k.sz.push_back(X0.squaredNorm() * tol0 / std::max(0.01, o1.norm()));
      rows.push_back(i);
    }
    if ((int)rows.size() < 2 * P.min_inliers)
      return;
    k.desc = cv::Mat((int)rows.size(), dl.cols, dl.type());
    for (size_t r = 0; r < rows.size(); r++)
      dl.row(rows[r]).copyTo(k.desc.row(r));
    stats.pairs_kf += rows.size();
    if ((int)kfs.size() >= P.max_kf)
      kfs.erase(kfs.begin());
    kfs.push_back(std::move(k));
    ++stats.keyframes;
  }
  bool try_match(const Keyframe &k, const std::vector<cv::KeyPoint> &kps, const cv::Mat &desc, const Eigen::Matrix3d &R_wc,
                 const Eigen::Vector3d &c, const Eigen::Matrix3d &Rw, const Eigen::Vector3d &pw, const Eigen::Matrix3d &R_ItoC,
                 const Eigen::Vector3d &p_IinC, const std::shared_ptr<ov_core::CamBase> &cam) {
    std::vector<cv::Point3f> obj;
    std::vector<cv::Point2f> img;
    std::vector<int> idx;
    for (size_t i = 0; i < k.X.size(); i++) {
      const Eigen::Vector3d pc = R_wc.transpose() * (k.X[i] - c);
      if (pc.z() < 0.2)
        continue;
      const Eigen::Vector2d uv = cam->distort_d(pc.head<2>() / pc.z());
      int best = -1, d1 = 256, d2 = 256;
      for (size_t j = 0; j < kps.size(); j++) {
        const double dx = kps[j].pt.x - uv.x(), dy = kps[j].pt.y - uv.y();
        if (dx * dx + dy * dy > P.radius_px * P.radius_px)
          continue;
        const int d = cv::norm(k.desc.row(i), desc.row(j), cv::NORM_HAMMING);
        if (d < d1)
          d2 = d1, d1 = d, best = j;
        else if (d < d2)
          d2 = d;
      }
      if (best < 0 || d1 > P.max_desc || d1 > 0.8 * d2)
        continue;
      obj.emplace_back(k.X[i].x(), k.X[i].y(), k.X[i].z());
      const cv::Point2f n = cam->undistort_cv(kps[best].pt);
      img.push_back(n);
      idx.push_back(i);
    }
    stats.pairs += obj.size();
    if ((int)obj.size() < P.min_inliers) {
      ++stats.few;
      return false;
    }
    // PnP en coordenadas normalizadas, partiendo de la pose predicha.
    Eigen::Matrix3d R_cw = R_wc.transpose();
    Eigen::Vector3d t_cw = -R_cw * c;
    cv::Mat rvec, tvec, Rcv(3, 3, CV_64F);
    for (int r = 0; r < 3; r++)
      for (int q = 0; q < 3; q++)
        Rcv.at<double>(r, q) = R_cw(r, q);
    cv::Rodrigues(Rcv, rvec);
    tvec = (cv::Mat_<double>(3, 1) << t_cw.x(), t_cw.y(), t_cw.z());
    const double f = std::max(1.0, cam->get_K()(0, 0));
    std::vector<int> inliers;
    if (!cv::solvePnPRansac(obj, img, cv::Mat::eye(3, 3, CV_64F), cv::noArray(), rvec, tvec, true, 100, 3 * P.px_sigma / f, 0.99, inliers,
                            cv::SOLVEPNP_ITERATIVE) ||
        (int)inliers.size() < P.min_inliers || inliers.size() < 0.5 * obj.size()) {
      ++stats.rejected;
      return false;
    }
    // Estimación de 4 GDL (guiñada alrededor de la IMU + traslación) con pesos: la inclinación ya la fija la gravedad.
    // Cada punto pesa según el error de reproyección y lo que su profundidad estéreo puede desviarlo desde esta vista.
    const double s_px = P.px_sigma / f;
    std::vector<Eigen::Vector3d> Xs;
    std::vector<Eigen::Vector2d> ns;
    std::vector<double> w;
    for (int i : inliers) {
      const Eigen::Vector3d X(obj[i].x, obj[i].y, obj[i].z);
      const Eigen::Vector3d ray = X - c;
      const double sin_par = ray.normalized().cross((X - k.c).normalized()).norm();
      const double sp = k.sz[idx[i]] * sin_par / ray.norm();
      Xs.push_back(X), ns.emplace_back(img[i].x, img[i].y), w.push_back(1.0 / (s_px * s_px + sp * sp));
    }
    auto residuals = [&](const Eigen::Vector4d &x, Eigen::VectorXd &r) {
      const Eigen::Matrix3d Rz = Eigen::AngleAxisd(x(0), Eigen::Vector3d::UnitZ()).toRotationMatrix();
      const Eigen::Matrix3d Rc = Rz * R_wc;
      const Eigen::Vector3d cc = pw + x.tail<3>() + Rz * (c - pw);
      r.resize(2 * Xs.size());
      for (size_t i = 0; i < Xs.size(); i++) {
        const Eigen::Vector3d pc = Rc.transpose() * (Xs[i] - cc);
        r.segment<2>(2 * i) = std::sqrt(w[i]) * (pc.head<2>() / std::max(pc.z(), 0.05) - ns[i]);
      }
    };
    Eigen::Vector4d x = Eigen::Vector4d::Zero();
    Eigen::Matrix4d info;
    Eigen::VectorXd r0, r1;
    for (int it = 0; it < 5; it++) {
      residuals(x, r0);
      Eigen::MatrixXd J(r0.size(), 4);
      for (int j = 0; j < 4; j++) {
        Eigen::Vector4d e = x;
        e(j) += 1e-6;
        residuals(e, r1);
        J.col(j) = (r1 - r0) / 1e-6;
      }
      info = J.transpose() * J;
      const Eigen::Vector4d dx = info.ldlt().solve(-J.transpose() * r0);
      x += dx;
      if (dx.norm() < 1e-7)
        break;
    }
    residuals(x, r0);
    const double chi_fit = r0.squaredNorm() / std::max<double>(1, r0.size() - 4);
    const double dyaw = x(0);
    const Eigen::Vector3d dp = x.tail<3>();
    if (std::abs(dyaw) * 180 / M_PI > P.max_dyaw_deg || dp.norm() > P.max_dp || chi_fit > 9) {
      ++stats.rejected;
      return false;
    }
    // Filtro de Kalman sobre la corrección: la deriva de la odometría es el ruido de proceso.
    const Eigen::Matrix4d R = P.r_inflate * std::max(1.0, chi_fit) * info.inverse();
    const Eigen::Matrix4d S = Pc + R + k.Pk;
    const double m2 = x.dot(S.ldlt().solve(x));
    if (m2 > P.chi2_gate) {
      ++stats.rejected;
      return false;
    }
    const Eigen::Matrix4d K = Pc * S.inverse();
    stats.log.push_back({t_now, x(0) * 180 / M_PI, x(1), x(2), x(3), (double)Xs.size(), chi_fit, m2, std::sqrt(R(1, 1)), std::sqrt(Pc(1, 1))});
    const Eigen::Vector4d d = K * x;
    const Eigen::Matrix3d Rg = Eigen::AngleAxisd(d(0), Eigen::Vector3d::UnitZ()).toRotationMatrix();
    corr.T = Rg * (corr.T - pw) + pw + d.tail<3>();
    corr.yaw += d(0);
    Pc = (Eigen::Matrix4d::Identity() - K) * Pc;
    Pc = 0.5 * (Pc + Pc.transpose());
    stats.last_dp = d.tail<3>().norm(), stats.last_dyaw = d(0) * 180 / M_PI;
    return true;
  }
};
