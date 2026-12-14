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
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <memory>
#include <vector>

#include <Eigen/Dense>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>

#include "cam/CamBase.h"

static inline double clamp1(double x) { return x < -1 ? -1 : x > 1 ? 1 : x; }

// Distancia de Hamming entre dos descriptores ORB (32 bytes): mismo valor que cv::norm(NORM_HAMMING), sin su sobrecoste.
static inline int hamming32(const uint8_t *a, const uint8_t *b) {
  uint64_t x[4], y[4];
  std::memcpy(x, a, 32), std::memcpy(y, b, 32);
  return __builtin_popcountll(x[0] ^ y[0]) + __builtin_popcountll(x[1] ^ y[1]) + __builtin_popcountll(x[2] ^ y[2]) +
         __builtin_popcountll(x[3] ^ y[3]);
}

// Rejilla de puntos clave para buscar vecinos en un radio. Devuelve los candidatos en orden creciente de índice,
// para que la elección (y los empates) sea idéntica a recorrer la lista entera.
struct KpGrid {
  double cell = 24;
  int cols = 0, rows = 0;
  std::vector<std::vector<int>> bins;
  void build(const std::vector<cv::KeyPoint> &kps, cv::Size size, double c) {
    cell = c, cols = (int)(size.width / c) + 1, rows = (int)(size.height / c) + 1;
    bins.assign(cols * rows, {});
    for (size_t j = 0; j < kps.size(); j++) {
      const int x = std::min(cols - 1, std::max(0, (int)(kps[j].pt.x / c))), y = std::min(rows - 1, std::max(0, (int)(kps[j].pt.y / c)));
      bins[y * cols + x].push_back((int)j);
    }
  }
  void near(double u, double v, std::vector<int> &out) const {
    out.clear();
    const int x = (int)std::floor(u / cell), y = (int)std::floor(v / cell);
    for (int yy = y - 1; yy <= y + 1; yy++)
      for (int xx = x - 1; xx <= x + 1; xx++)
        if (xx >= 0 && yy >= 0 && xx < cols && yy < rows)
          out.insert(out.end(), bins[yy * cols + xx].begin(), bins[yy * cols + xx].end());
    std::sort(out.begin(), out.end());
  }
};

struct Correction {
  double yaw = 0;                         // rad, alrededor de z del mundo
  Eigen::Vector3d T = Eigen::Vector3d::Zero();
  Eigen::Matrix3d Rz() const { return Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix(); }
  Eigen::Vector3d apply(const Eigen::Vector3d &p) const { return Rz() * p + T; }
};

struct RelocStats {
  long queries = 0, matches_ok = 0, rejected = 0, keyframes = 0, few = 0, pairs = 0, pairs_kf = 0;
  long batches = 0, fused = 0, relocks = 0, inconsistent = 0, global_tries = 0, binds = 0, abandons = 0, culled = 0, dead_pts = 0;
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
    // v3: medidas agrupadas por consenso, consulta adaptativa, higiene del mapa y mapa que sobrevive a los reinicios.
    int v3 = 0, keep_map = 0, batch_min = 2;
    int robust = 0;
    double relock_deg = 2, relock_m = 0.15;
    double batch_s = 1.0, lock_hz = 1.0, lock_m2 = 4, big_dyaw_deg = 15, big_dp = 1.0, bind_timeout = 12, global_hz = 2;
  } P;
  Correction corr;
  RelocStats stats;
  Eigen::Matrix4d Pc = Eigen::Matrix4d::Zero(); // covarianza de la corrección (guiñada, T)
  double last_t = -1, t_now = 0;
  // Marco del mundo: `world` es el identificador que ve quien ancla. Tras un reinicio el estimador nuevo vive en un
  // marco provisional hasta que se engancha al mapa (vuelve a `map_id`) o se abandona el mapa.
  int world = 0, map_id = 0, next_id = 1;
  bool bound = true;
  double last_fuse = -1e9, unbound_healthy = 0, last_global = -1e9;

  Relocalizer() : orb(cv::ORB::create(600, 1.2f, 1, 19, 0, 2, cv::ORB::FAST_SCORE, 31, 12)) {}

  void clear() {
    kfs.clear();
    corr = Correction();
    Pc.setZero();
    last_t = -1;
    batch.clear(), cands.clear();
    pending = false;
    bound = true, world = map_id = next_id++;
    last_fuse = -1e9;
  }

  // Reinicio del estimador: con v3 se conserva el mapa y se busca de nuevo en él.
  void on_reset() {
    if (!P.keep_map || kfs.empty())
      return clear();
    corr = Correction();
    Pc.setZero();
    last_t = -1;
    batch.clear(), cands.clear();
    bound = false, world = next_id++;
    unbound_healthy = 0, last_global = -1e9, last_fuse = -1e9;
  }

  // ¿Merece la pena consultar el mapa en este cuadro? Enganchado y coherente: a lock_hz; si no, siempre.
  bool due(double t) const {
    if (!P.v3 || !bound)
      return true;
    const bool locked = t - last_fuse < 3 && last_m2 < P.lock_m2;
    return !locked || t - last_query >= 1.0 / P.lock_hz;
  }
  bool locked(double t) const { return bound && t - last_fuse < 2.5; }
  double conf_deg() const { // incertidumbre del marco corregido vista a 2 m
    return std::sqrt(std::max(0.0, Pc(0, 0))) * 180 / M_PI + std::atan(std::sqrt(std::max(0.0, Pc.block<3, 3>(1, 1).trace())) / 2) * 180 / M_PI;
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
    if (P.v3 && last_t >= 0 && !bound)
      unbound_healthy += std::max(0.0, t - last_t);
    last_t = t_now = t;
    const cv::Mat &left = v.img[0], &mask = v.mask[0];
    if (!bound) {
      if (unbound_healthy > P.bind_timeout) { // el mapa no aparece: se empieza otro en el marco actual
        ++stats.abandons;
        const int w = world;
        clear();
        --next_id, world = map_id = w;
      } else {
        if (t - last_global >= 1.0 / P.global_hz) {
          last_global = t;
          std::vector<cv::KeyPoint> kps;
          cv::Mat desc;
          detect(left, mask, kps, desc);
          global_match(t, v, kps, desc, R_wi, p_wi);
        }
        return;
      }
    }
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
      last_query = t;
      if (best[0] && try_match(*const_cast<Keyframe *>(best[0]), kps, desc, R_wc, c, Rw, pw, R_ItoC, p_IinC, cam, left.size()))
        ++stats.matches_ok;
      else if (best[1] && try_match(*const_cast<Keyframe *>(best[1]), kps, desc, R_wc, c, Rw, pw, R_ItoC, p_IinC, cam, left.size()))
        ++stats.matches_ok;
    }
    if (!near)
      add_keyframe(t, v, kps, desc, R_wi, p_wi);
    if (P.v3 && !batch.empty() && (t - batch.front().t >= P.batch_s || (int)batch.size() >= 4))
      flush(corr.apply(p_wi));
  }

  size_t size() const { return kfs.size(); }

private:
  struct Keyframe {
    double t;
    Eigen::Vector3d c, dir;
    std::vector<Eigen::Vector3d> X; // mundo corregido
    std::vector<double> sz;         // sigma de profundidad estéreo (m)
    std::vector<uint8_t> hit, miss; // v3: puntos que dejan de verse (objetos movidos, reflejos) se descartan
    int id = 0;
    Eigen::Matrix4d Pk;             // incertidumbre de la corrección al crearlo
    cv::Mat desc;
  };
  std::vector<Keyframe> kfs;
  cv::Ptr<cv::ORB> orb;
  struct Meas {
    double t;
    Eigen::Vector4d x; // guiñada, traslación (alrededor de pw)
    Eigen::Matrix4d R, Pk;
    Eigen::Vector3d pw;
    int kf;
  };
  std::vector<Meas> batch;
  struct Cand {
    double t, yaw;
    Eigen::Vector3d T;
  };
  std::vector<Cand> cands;
  double last_query = -1e9, last_m2 = 1e9;
  bool pending = false;
  Eigen::Vector4d pend_x;
  Eigen::Matrix4d pend_R;
  int kf_ids = 0;

  static double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }

  // Aplica a la corrección un cambio (guiñada d0 alrededor de pivot, traslación d123).
  void apply(const Eigen::Vector4d &d, const Eigen::Vector3d &pivot) {
    const Eigen::Matrix3d Rg = Eigen::AngleAxisd(d(0), Eigen::Vector3d::UnitZ()).toRotationMatrix();
    corr.T = Rg * (corr.T - pivot) + pivot + d.tail<3>();
    corr.yaw += d(0);
  }

  // Lote de medidas: solo se corrige con lo que varias medidas coherentes respaldan.
  void flush(const Eigen::Vector3d &pivot) {
    ++stats.batches;
    std::vector<Meas> b;
    b.swap(batch);
    // Todas alrededor del mismo pivote (la medida i corrige alrededor de su pw_i).
    for (auto &m : b) {
      const Eigen::Matrix3d Rg = Eigen::AngleAxisd(m.x(0), Eigen::Vector3d::UnitZ()).toRotationMatrix();
      m.x.tail<3>() += (Eigen::Matrix3d::Identity() - Rg) * (m.pw - pivot);
    }
    Eigen::Vector4d med;
    for (int j = 0; j < 4; j++) {
      std::vector<double> c;
      for (const auto &m : b)
        c.push_back(m.x(j));
      std::nth_element(c.begin(), c.begin() + c.size() / 2, c.end());
      med(j) = c[c.size() / 2];
    }
    Eigen::Matrix4d I = Eigen::Matrix4d::Zero(), Pk = Eigen::Matrix4d::Zero();
    Eigen::Vector4d iv = Eigen::Vector4d::Zero();
    std::vector<int> kf_seen;
    int n = 0;
    for (const auto &m : b) {
      const Eigen::Vector4d e = m.x - med;
      if (e.dot((m.R + m.R).ldlt().solve(e)) > P.chi2_gate)
        continue;
      const Eigen::Matrix4d Ri = m.R.inverse();
      I += Ri, iv += Ri * m.x, Pk += m.Pk, ++n;
      if (std::find(kf_seen.begin(), kf_seen.end(), m.kf) == kf_seen.end())
        kf_seen.push_back(m.kf);
    }
    if (n < P.batch_min || n < 0.6 * b.size()) {
      ++stats.inconsistent;
      return;
    }
    // Medidas contra el mismo keyframe comparten su error: se cuentan como una.
    const Eigen::Matrix4d R = I.inverse() * (double(n) / kf_seen.size());
    const Eigen::Vector4d x = I.ldlt().solve(iv);
    Pk /= n;
    const Eigen::Matrix4d S = Pc + R + Pk;
    const double m2 = x.dot(S.ldlt().solve(x));
    last_m2 = m2;
    const bool big = std::abs(x(0)) * 180 / M_PI > P.relock_deg || x.tail<3>().norm() > P.relock_m;
    if (m2 <= P.chi2_gate || (P.robust && !big)) {
      // Discrepancia moderada fuera de la puerta: el filtro estaba sobreconfiado; se corrige con R inflada (Huber),
      // no de golpe.
      const Eigen::Matrix4d Sr = m2 <= P.chi2_gate ? S : Eigen::Matrix4d(Pc + (R + Pk) * (m2 / P.chi2_gate));
      const Eigen::Matrix4d K = Pc * Sr.inverse();
      apply(K * x, pivot);
      Pc = (Eigen::Matrix4d::Identity() - K) * Pc;
      Pc = 0.5 * (Pc + Pc.transpose());
      ++stats.fused;
      last_fuse = t_now;
      stats.log.push_back({t_now, x(0) * 180 / M_PI, x(1), x(2), x(3), (double)n, (double)kf_seen.size(), m2, std::sqrt(R(1, 1)), std::sqrt(Pc(1, 1))});
      pending = false;
    } else if (kf_seen.size() >= 2 && n >= 3 && (!P.robust || (pending && (x - pend_x).dot((R + pend_R).ldlt().solve(x - pend_x)) < P.chi2_gate))) {
      // Varias zonas del mapa y dos lotes seguidos coinciden en una discrepancia grande: la deriva es real.
      pending = false;
      apply(x, pivot);
      Pc = R + Pk;
      ++stats.relocks;
      last_fuse = t_now;
      stats.log.push_back({t_now, x(0) * 180 / M_PI, x(1), x(2), x(3), (double)n, -(double)kf_seen.size(), m2, std::sqrt(R(1, 1)), std::sqrt(Pc(1, 1))});
    } else {
      if (P.robust && kf_seen.size() >= 2 && n >= 3)
        pending = true, pend_x = x, pend_R = R + Pk;
      ++stats.rejected;
    }
  }

  // Relocalización sin pose previa (tras un reinicio): ORB contra todos los keyframes, PnP-RANSAC, comprobación de
  // que la diferencia con la odometría es solo guiñada (la gravedad fija la inclinación) y dos candidatos coherentes.
  void global_match(double t, const View &v, const std::vector<cv::KeyPoint> &kps, const cv::Mat &desc, const Eigen::Matrix3d &R_wi,
                    const Eigen::Vector3d &p_wi) {
    ++stats.global_tries;
    if ((int)kps.size() < P.min_inliers || kfs.empty())
      return;
    cv::BFMatcher bf(cv::NORM_HAMMING);
    // Preselección barata: 64 descriptores de cada keyframe.
    std::vector<std::pair<int, int>> score;
    for (size_t k = 0; k < kfs.size(); k++) {
      const cv::Mat &d = kfs[k].desc;
      if (d.rows < 2 * P.min_inliers)
        continue;
      std::vector<std::vector<cv::DMatch>> mm;
      bf.knnMatch(d.rowRange(0, std::min(64, d.rows)), desc, mm, 2);
      int good = 0;
      for (const auto &m : mm)
        good += m.size() == 2 && m[0].distance <= P.max_desc && m[0].distance < 0.8 * m[1].distance;
      score.emplace_back(-good, (int)k);
    }
    std::sort(score.begin(), score.end());
    const auto &cam = v.cam[0];
    const double f = std::max(1.0, cam->get_K()(0, 0));
    for (size_t r = 0; r < std::min<size_t>(3, score.size()); r++) {
      if (-score[r].first < 8)
        break;
      Keyframe &k = kfs[score[r].second];
      std::vector<std::vector<cv::DMatch>> mm;
      bf.knnMatch(k.desc, desc, mm, 2);
      std::vector<cv::Point3f> obj;
      std::vector<cv::Point2f> img;
      for (const auto &m : mm)
        if (m.size() == 2 && m[0].distance <= P.max_desc && m[0].distance < 0.8 * m[1].distance) {
          const auto &X = k.X[m[0].queryIdx];
          obj.emplace_back(X.x(), X.y(), X.z());
          img.push_back(cam->undistort_cv(kps[m[0].trainIdx].pt));
        }
      if ((int)obj.size() < 2 * P.min_inliers)
        continue;
      cv::Mat rvec, tvec;
      std::vector<int> inl;
      if (!cv::solvePnPRansac(obj, img, cv::Mat::eye(3, 3, CV_64F), cv::noArray(), rvec, tvec, false, 200, 3 * P.px_sigma / f, 0.99, inl,
                              cv::SOLVEPNP_EPNP) ||
          (int)inl.size() < 2 * P.min_inliers || inl.size() < 0.4 * obj.size())
        continue;
      cv::Mat Rcv;
      cv::Rodrigues(rvec, Rcv);
      Eigen::Matrix3d R_cw;
      for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
          R_cw(i, j) = Rcv.at<double>(i, j);
      const Eigen::Vector3d t_cw(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2));
      const Eigen::Matrix3d R_wc_old = R_cw.transpose();
      const Eigen::Vector3d c_old = -R_wc_old * t_cw;
      const Eigen::Matrix3d R_wc_new = R_wi * v.R_ItoC[0].transpose();
      const Eigen::Vector3d c_new = p_wi - R_wc_new * v.p_IinC[0];
      const Eigen::Matrix3d D = R_wc_old * R_wc_new.transpose();
      if (std::acos(clamp1(D(2, 2))) * 180 / M_PI > 3)
        continue; // la inclinación no cuadra con la gravedad: emparejamiento falso
      Cand c{t, std::atan2(D(1, 0), D(0, 0)), Eigen::Vector3d::Zero()};
      c.T = c_old - Eigen::AngleAxisd(c.yaw, Eigen::Vector3d::UnitZ()) * c_new;
      for (const auto &o : cands)
        if (t - o.t < 4 && t > o.t && std::abs(wrap(o.yaw - c.yaw)) * 180 / M_PI < 2 && (o.T - c.T).norm() < 0.15) {
          corr.yaw = c.yaw, corr.T = c.T;
          const double sy = 1.0 * M_PI / 180;
          Pc = Eigen::Vector4d(sy * sy, 0.05 * 0.05, 0.05 * 0.05, 0.05 * 0.05).asDiagonal();
          bound = true, world = map_id;
          cands.clear();
          ++stats.binds;
          last_fuse = t;
          return;
        }
      cands.push_back(c);
      while (!cands.empty() && t - cands.front().t > 4)
        cands.erase(cands.begin());
      return;
    }
  }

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
    std::vector<Eigen::Vector3d> nr(kr.size()), nrn(kr.size());
    // Índice epipolar: todos los planos epipolares contienen la línea base `o1`. Un rayo r (unitario) está a distancia
    // |nrm·r| = |r⊥|·|sin(φr − φb)| del plano del rayo izquierdo b, con φ el ángulo de r⊥ alrededor de la base (mod π).
    // Con |r⊥| ≥ s_cut basta mirar |Δφ| ≤ asin(3·tol1/s_cut); los rayos casi paralelos a la base se miran siempre.
    const Eigen::Vector3d ub = o1.normalized();
    const Eigen::Vector3d e1 = ub.unitOrthogonal(), e2 = ub.cross(e1);
    auto phi_of = [&](const Eigen::Vector3d &r) {
      const double a = std::atan2(r.dot(e2), r.dot(e1));
      return a < 0 ? a + M_PI : a;
    };
    std::vector<std::pair<double, int>> by_phi;
    std::vector<int> always;
    const double s_cut = 0.3;
    for (size_t j = 0; j < kr.size(); j++) {
      const cv::Point2f n = v.cam[1]->undistort_cv(kr[j].pt);
      nr[j] = R01.transpose() * Eigen::Vector3d(n.x, n.y, 1);
      nrn[j] = nr[j].normalized();
      const Eigen::Vector3d perp = nrn[j] - nrn[j].dot(ub) * ub;
      if (perp.norm() < s_cut)
        always.push_back((int)j);
      else
        by_phi.emplace_back(phi_of(nrn[j]), (int)j);
    }
    std::sort(by_phi.begin(), by_phi.end());
    std::vector<int> cand;
    const double tol0 = P.px_sigma / std::max(1.0, v.cam[0]->get_K()(0, 0)), tol1 = P.px_sigma / std::max(1.0, v.cam[1]->get_K()(0, 0));
    Keyframe k;
    k.t = t;
    const Eigen::Matrix3d R_wc = corr.Rz() * R_wi * v.R_ItoC[0].transpose();
    k.c = corr.apply(p_wi) - R_wc * v.p_IinC[0];
    k.dir = R_wc.col(2);
    k.Pk = Pc;
    k.id = ++kf_ids;
    std::vector<int> rows;
    for (size_t i = 0; i < kl.size(); i++) {
      const cv::Point2f n = v.cam[0]->undistort_cv(kl[i].pt);
      const Eigen::Vector3d b0(n.x, n.y, 1);
      int best = -1, d1 = 256, d2 = 256;
      // Distancia del rayo derecho al plano epipolar (normal b0 x o1), en radianes aproximados.
      const Eigen::Vector3d nrm = b0.cross(o1).normalized();
      cand = always;
      const double win = 3 * tol1 / s_cut;
      if (win >= 1 || by_phi.size() < 64) {
        for (const auto &e : by_phi)
          cand.push_back(e.second);
      } else {
        const double w = std::asin(win) + 1e-6, pb = phi_of(b0.normalized());
        auto take = [&](double lo, double hi) { // [lo, hi] dentro de [0, π)
          for (auto it = std::lower_bound(by_phi.begin(), by_phi.end(), std::make_pair(lo, -1)); it != by_phi.end() && it->first <= hi; ++it)
            cand.push_back(it->second);
        };
        if (pb - w < 0)
          take(0, pb + w), take(pb - w + M_PI, M_PI);
        else if (pb + w >= M_PI)
          take(pb - w, M_PI), take(0, pb + w - M_PI);
        else
          take(pb - w, pb + w);
      }
      std::sort(cand.begin(), cand.end());
      for (int j : cand) {
        if (std::abs(nrm.dot(nrn[j])) > 3 * tol1)
          continue;
        const int d = hamming32(dl.ptr<uint8_t>(i), dr.ptr<uint8_t>(j));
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
    k.hit.assign(rows.size(), 0), k.miss.assign(rows.size(), 0);
    if ((int)kfs.size() >= P.max_kf && P.v3) { // se descarta el más redundante, no el más antiguo
      size_t worst = 0;
      double wd = 1e9;
      for (size_t a = 0; a < kfs.size(); a++)
        for (size_t b = a + 1; b < kfs.size(); b++) {
          const double d = (kfs[a].c - kfs[b].c).norm() + std::acos(clamp1(kfs[a].dir.dot(kfs[b].dir))) * 180 / M_PI / 30;
          if (d < wd)
            wd = d, worst = kfs[a].X.size() < kfs[b].X.size() ? a : b;
        }
      kfs.erase(kfs.begin() + worst);
      ++stats.culled;
    } else if ((int)kfs.size() >= P.max_kf)
      kfs.erase(kfs.begin());
    kfs.push_back(std::move(k));
    ++stats.keyframes;
  }
  bool try_match(Keyframe &k, const std::vector<cv::KeyPoint> &kps, const cv::Mat &desc, const Eigen::Matrix3d &R_wc,
                 const Eigen::Vector3d &c, const Eigen::Matrix3d &Rw, const Eigen::Vector3d &pw, const Eigen::Matrix3d &R_ItoC,
                 const Eigen::Vector3d &p_IinC, const std::shared_ptr<ov_core::CamBase> &cam, cv::Size size) {
    std::vector<cv::Point3f> obj;
    std::vector<cv::Point2f> img;
    std::vector<int> idx, cand;
    KpGrid grid;
    grid.build(kps, size, P.radius_px);
    for (size_t i = 0; i < k.X.size(); i++) {
      const Eigen::Vector3d pc = R_wc.transpose() * (k.X[i] - c);
      if (pc.z() < 0.2)
        continue;
      if (P.v3 && k.miss[i] >= 5 && k.miss[i] > 3 * k.hit[i])
        continue; // punto que ya no está
      const Eigen::Vector2d uv = cam->distort_d(pc.head<2>() / pc.z());
      const bool inside = uv.x() > 8 && uv.y() > 8 && uv.x() < size.width - 8 && uv.y() < size.height - 8;
      int best = -1, d1 = 256, d2 = 256;
      grid.near(uv.x(), uv.y(), cand);
      for (int j : cand) {
        const double dx = kps[j].pt.x - uv.x(), dy = kps[j].pt.y - uv.y();
        if (dx * dx + dy * dy > P.radius_px * P.radius_px)
          continue;
        const int d = hamming32(k.desc.ptr<uint8_t>(i), desc.ptr<uint8_t>(j));
        if (d < d1)
          d2 = d1, d1 = d, best = j;
        else if (d < d2)
          d2 = d;
      }
      if (best < 0 || d1 > P.max_desc || d1 > 0.8 * d2) {
        if (P.v3 && inside && k.miss[i] < 255 && ++k.miss[i] == 5 && k.hit[i] < 2)
          ++stats.dead_pts;
        continue;
      }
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
    if (P.v3)
      for (int i : inliers)
        if (k.hit[idx[i]] < 255)
          ++k.hit[idx[i]];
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
    if (std::abs(dyaw) * 180 / M_PI > (P.v3 ? P.big_dyaw_deg : P.max_dyaw_deg) || dp.norm() > (P.v3 ? P.big_dp : P.max_dp) || chi_fit > 9) {
      ++stats.rejected;
      return false;
    }
    if (P.v3) { // al lote: se decide con varias medidas
      batch.push_back({t_now, x, P.r_inflate * std::max(1.0, chi_fit) * info.inverse(), k.Pk, pw, k.id});
      return true;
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
