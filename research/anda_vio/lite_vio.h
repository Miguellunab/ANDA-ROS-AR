// ANDA VIO Lite: estimador visual-inercial estéreo de bajo coste.
//
// Filtro de Kalman de error (ESKF) con 15 estados de IMU (θ, p, v, bg, ba) y hasta `max_anchors` clones de pose
// de keyframe (anclas). Los landmarks NO están en el estado: cada uno vive en el marco de la cámara izquierda de su
// ancla como rayo + profundidad inversa, triangulado por estéreo al nacer. Su incertidumbre (ρ y rayo) entra como
// ruido de medida, al estilo de un filtro de Schmidt ("consider"), y después de cada actualización la profundidad se
// refina con un filtro escalar (como el filtro de profundidad de SVO). Así no hay triangulación multi-vista, ni
// proyección al espacio nulo, ni estados SLAM: el estado tiene como máximo 15 + 6·3 = 33 dimensiones.
//
// Fundamentos reutilizados (matemática, no código): ESKF con perturbación a la derecha (Solà, "Quaternion kinematics
// for the error-state Kalman filter"), clonación estocástica de poses (Roumeliotis & Burdick 2002; MSCKF de Mourikis
// & Roumeliotis 2007 y su implementación en OpenVINS), compresión de medidas por QR (OpenVINS UpdaterHelper),
// parametrización de profundidad inversa anclada (Civera et al. 2008), seguimiento KLT con predicción inercial y
// rejilla de FAST (OpenVINS TrackKLT, Basalt), y el filtro de profundidad de SVO (Forster et al. 2014).
// Código propio sobre Eigen (MPL-2.0) y OpenCV (Apache-2.0); no depende de OpenVINS (GPL-3.0).
#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <functional>
#include <vector>

#include <Eigen/Dense>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

namespace lite {

using Eigen::Matrix3d;
using Eigen::MatrixXd;
using Eigen::Vector2d;
using Eigen::Vector3d;
using Eigen::VectorXd;

struct Camera {
  std::function<Vector2d(const Vector2d &)> undistort; // píxel -> plano normalizado
  std::function<Vector2d(const Vector2d &)> distort;   // plano normalizado -> píxel
  double f = 300;                                      // focal media (px), para pasar píxeles a plano normalizado
  Matrix3d R_ItoC = Matrix3d::Identity();
  Vector3d p_IinC = Vector3d::Zero();
  cv::Mat mask; // >127 = zona excluida (convención de OpenVINS)
};

struct Params {
  int max_feats = 120, grid_x = 8, grid_y = 6, min_px = 15, fast_th = 20;
  int win = 15, levels = 3;
  double px_sigma = 1.0, gate = 9.21, max_px = 12;
  int max_anchors = 3;
  double kf_ratio = 0.6;
  double sigma_w = 1.6e-4, sigma_a = 2.8e-3, sigma_wb = 2.2e-5, sigma_ab = 8.6e-4, noise_mult = 1.0;
  double gravity = 9.81, dt_cam = 0;
  bool hist = true, refine = false, predict = true; // refine: el filtro de profundidad reutiliza la misma medida y empeoró a10 y ATE
  double refine_inflate = 2.0, reanchor_rel = 0.02;
  double depth_min = 0.15, depth_max = 40;
  double init_window = 0.4, init_min_feats = 20;
  double sig_v0 = 1.0, sig_tilt0_deg = 10.0, sig_bg0 = 0.02, sig_ba0 = 0.1;
  // Arranque en movimiento (alineación visual-inercial). init_vi=false reproduce el arranque anterior.
  bool init_vi = true;
  double vi_window = 0.45, vi_max_s = 1.2, vi_min_pts = 15, vi_max_rms = 0.03, vi_max_deg = 3.0;
  double vi_sig_tilt_deg = 2.5, vi_sig_v = 0.2;
  double quiet_acc = 0.5, quiet_dps = 15, quiet_mps = 0.12, vi_fallback_s = 2.5, vi_min_speed = 0.3, vi_min_dps = 30;
  // Detección de pose incorrecta: muchas medidas rechazadas seguidas o sesgos imposibles.
  double bad_gated = 0.5, max_ba = 1.0, max_bg = 0.3, max_sig_v = 1.0; // EuRoC tiene ~0,1 rad/s de sesgo real
};

inline Matrix3d skew(const Vector3d &v) {
  Matrix3d m;
  m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
  return m;
}
inline Matrix3d so3_exp(const Vector3d &w) {
  const double n = w.norm();
  if (n < 1e-10)
    return Matrix3d::Identity() + skew(w);
  return Eigen::AngleAxisd(n, w / n).toRotationMatrix();
}

class Vio {
public:
  struct Stats {
    long frames = 0, keyframes = 0, tracked = 0, inliers = 0, gated = 0, born = 0;
    double ms_track = 0, ms_update = 0, ms_kf = 0;
  } stats;

  Vio(const Params &p, const Camera &c0, const Camera &c1) : P_(p) {
    cam_[0] = c0, cam_[1] = c1;
    // Cámara izquierda -> derecha: x_R = R_RL x_L + t_RL.
    R_RL_ = c1.R_ItoC * c0.R_ItoC.transpose();
    t_RL_ = c1.p_IinC - R_RL_ * c0.p_IinC;
    sig_rho_stereo_ = std::sqrt(2.0) * P_.px_sigma / (c0.f * std::max(0.01, t_RL_.norm()));
  }

  void feed_imu(double t, const Vector3d &w, const Vector3d &a) {
    if (!imu_.empty() && t <= imu_.back().t)
      return;
    imu_.push_back({t, w, a});
  }

  // Devuelve true si el estado avanzó a este par.
  bool feed_stereo(double t_cam, const cv::Mat &left, const cv::Mat &right) {
    const double t = t_cam + P_.dt_cam;
    ++stats.frames;
    cv::Mat img;
    if (P_.hist)
      cv::equalizeHist(left, img);
    else
      img = left;
    if (!init_) {
      if (!try_init(t, img, right))
        return false;
      return true;
    }
    if (t <= t_)
      return false;
    propagate_to(t);
    const double c0 = cv::getTickCount();
    std::vector<cv::Mat> pyr;
    cv::buildOpticalFlowPyramid(img, pyr, cv::Size(P_.win, P_.win), P_.levels);
    track(pyr, img.size());
    const double c1 = cv::getTickCount();
    update();
    const double c2 = cv::getTickCount();
    prune_anchors();
    if (needs_keyframe())
      keyframe(img, pyr, right);
    const double c3 = cv::getTickCount();
    const double f = 1000.0 / cv::getTickFrequency();
    stats.ms_track += (c1 - c0) * f, stats.ms_update += (c2 - c1) * f, stats.ms_kf += (c3 - c2) * f;
    prev_pyr_ = std::move(pyr);
    return true;
  }

  bool initialized() const { return init_; }
  double time() const { return t_; }
  int support() const { return support_; }
  int tracked() const { return (int)lms_.size(); }
  int anchors() const { return (int)anc_.size(); }
  const Matrix3d &R() const { return R_; }
  const Vector3d &p() const { return p_; }
  const Vector3d &v() const { return v_; }
  const Vector3d &bg() const { return bg_; }
  const Vector3d &ba() const { return ba_; }
  // Covarianza 6x6 de (θ local, p), mismo orden que OpenVINS {q, p}.
  Eigen::Matrix<double, 6, 6> cov_pose() const { return Cov_.topLeftCorner<6, 6>(); }
  // Sesgos de un estimador anterior sano: el arranque los usa en vez de suponer cero.
  void set_prior(const Vector3d &bg, const Vector3d &ba) {
    if (bg.norm() < 0.5 * P_.max_bg && ba.norm() < 0.5 * P_.max_ba)
      prior_bg_ = bg, prior_ba_ = ba, has_prior_ = true;
  }
  // 0 = sin arrancar, 1 = quieto (aceleración media), 2 = alineación visual-inercial, 3 = quieto por agotar el plazo.
  int init_mode() const { return init_mode_; }
  // Pose dudosa: tres cuadros seguidos con la mayoría de medidas rechazadas o con muy poco apoyo.
  bool suspect() const { return suspect_run_ >= 3 || broken(); }
  // Estado imposible (sesgos fuera de rango o velocidad sin observar): hay que reiniciar ya.
  bool broken() const {
    if (!init_)
      return false;
    return ba_.norm() > P_.max_ba || bg_.norm() > P_.max_bg ||
           (t_ - t_init_ > 2.0 && std::sqrt(Cov_.block<3, 3>(6, 6).trace()) > P_.max_sig_v);
  }
  // Coherencia: media del NIS por grado de libertad de las medidas aceptadas (≈1 si el ruido está bien modelado).
  double nis_mean() const { return nis_n_ ? nis_sum_ / (2.0 * nis_n_) : 0; }

private:
  struct Imu {
    double t;
    Vector3d w, a;
  };
  struct Anchor {
    long id;
    double t;
    Matrix3d R;
    Vector3d p;
    int born = 0;
  };
  struct Landmark {
    long anchor;     // id del ancla
    Vector2d bear;   // rayo normalizado en la cámara izquierda del ancla
    double rho, var; // profundidad inversa y su varianza
    cv::Point2f px;  // última posición en la imagen izquierda
    Vector2d obs;    // última observación normalizada
    int fails = 0;
  };

  Params P_;
  Camera cam_[2];
  Matrix3d R_RL_;
  Vector3d t_RL_;
  double sig_rho_stereo_;

  bool init_ = false;
  double t_init_ = 0; // el primer segundo la compuerta es 4 veces más ancha: la velocidad inicial es desconocida
  double t_ = 0;
  Matrix3d R_ = Matrix3d::Identity();
  Vector3d p_ = Vector3d::Zero(), v_ = Vector3d::Zero(), bg_ = Vector3d::Zero(), ba_ = Vector3d::Zero();
  std::vector<Anchor> anc_;
  MatrixXd Cov_;
  std::vector<Landmark> lms_;
  std::deque<Imu> imu_;
  Imu last_{0, Vector3d::Zero(), Vector3d::Zero()};
  std::vector<cv::Mat> prev_pyr_;
  long next_anchor_ = 0;
  int support_ = 0;
  int init_mode_ = 0, suspect_run_ = 0;
  double first_try_ = -1, textured_since_ = -1, nis_sum_ = 0;
  long nis_n_ = 0;
  bool has_prior_ = false;
  Vector3d prior_bg_ = Vector3d::Zero(), prior_ba_ = Vector3d::Zero();

  int anchor_index(long id) const {
    for (size_t i = 0; i < anc_.size(); i++)
      if (anc_[i].id == id)
        return (int)i;
    return -1;
  }
  int dim() const { return 15 + 6 * (int)anc_.size(); }

  static Imu lerp(const Imu &a, const Imu &b, double t) {
    const double s = b.t > a.t ? (t - a.t) / (b.t - a.t) : 0;
    return {t, a.w + s * (b.w - a.w), a.a + s * (b.a - a.a)};
  }

  // ---------- Arranque ----------
  // Dos caminos. Quieto (IMU tranquila y, si ya hay pose visual, casi sin desplazamiento): inclinación por la
  // aceleración media y velocidad cero. En movimiento: alineación visual-inercial sobre ~0,45 s. La estéreo del primer
  // cuadro da puntos 3D métricos, PnP da la pose de cada cuadro siguiente y, con la rotación del giróscopo y la doble
  // integral del acelerómetro, mínimos cuadrados dan la velocidad inicial y la gravedad en el cuerpo del primer cuadro:
  //   p_k = v0·t_k − ½·g·t_k² + α_k
  // (alineación al estilo de VINS-Mono; la estéreo fija la escala, así que es lineal y sin incógnita de escala).
  // Posición y guiñada fijan el gauge.
  struct BootPose {
    double t;
    Matrix3d R; // cuerpo k -> cuerpo 0, según la visión
    Vector3d p; // cuerpo k en el cuerpo 0
  };
  struct Boot {
    double t0 = -1;
    std::vector<Vector3d> X;     // puntos en la cámara izquierda del primer cuadro
    std::vector<cv::Point2f> px; // su posición en el último cuadro
    std::vector<cv::Mat> pyr;
    std::vector<BootPose> poses;
  } boot_;

  bool imu_at(double t, Imu &out) const {
    for (size_t i = 0; i + 1 < imu_.size(); i++)
      if (imu_[i].t <= t && t <= imu_[i + 1].t) {
        out = lerp(imu_[i], imu_[i + 1], t);
        return true;
      }
    return false;
  }

  // Rotación, α (doble integral) y β (integral) de la aceleración específica desde t0, en el cuerpo de t0.
  bool preintegrate(double t0, const std::vector<double> &ts, std::vector<Matrix3d> &R, std::vector<Vector3d> &al, std::vector<Vector3d> &be) const {
    std::vector<double> grid{t0};
    for (const auto &s : imu_)
      if (s.t > t0 && s.t < ts.back())
        grid.push_back(s.t);
    grid.insert(grid.end(), ts.begin(), ts.end());
    std::sort(grid.begin(), grid.end());
    Imu a;
    if (!imu_at(t0, a))
      return false;
    Matrix3d Rk = Matrix3d::Identity();
    Vector3d alpha = Vector3d::Zero(), beta = Vector3d::Zero();
    size_t k = 0;
    R.clear(), al.clear(), be.clear();
    for (double t : grid) {
      Imu b;
      if (!imu_at(t, b))
        return false;
      const double dt = t - a.t;
      if (dt > 0) {
        const Vector3d w = 0.5 * (a.w + b.w) - bg_, acc = 0.5 * (a.a + b.a) - ba_;
        const Vector3d f = Rk * so3_exp(0.5 * w * dt) * acc;
        alpha += beta * dt + 0.5 * f * dt * dt;
        beta += f * dt;
        Rk = Rk * so3_exp(w * dt);
      }
      a = b;
      while (k < ts.size() && ts[k] <= t)
        R.push_back(Rk), al.push_back(alpha), be.push_back(beta), ++k;
    }
    return k == ts.size();
  }

  void boot_start(double t, const cv::Mat &img, const std::vector<cv::Mat> &pyr, const cv::Mat &right) {
    boot_ = Boot();
    std::vector<cv::Point2f> cand = detect(img, {}, P_.max_feats);
    std::vector<Vector3d> X;
    std::vector<cv::Point2f> px;
    stereo(pyr, right, cand, 2.0, px, X);
    if ((int)X.size() < 2 * P_.vi_min_pts)
      return;
    boot_.t0 = t, boot_.X = X, boot_.px = px, boot_.pyr = pyr;
    boot_.poses.push_back({t, Matrix3d::Identity(), Vector3d::Zero()});
  }

  // KLT desde el cuadro anterior y PnP contra los puntos del primero. false = hay que empezar de nuevo.
  bool boot_track(double t, const std::vector<cv::Mat> &pyr) {
    std::vector<cv::Point2f> next = boot_.px;
    std::vector<uchar> st;
    std::vector<float> err;
    cv::calcOpticalFlowPyrLK(boot_.pyr, pyr, boot_.px, next, st, err, cv::Size(P_.win, P_.win), P_.levels,
                             cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 20, 0.03), cv::OPTFLOW_USE_INITIAL_FLOW);
    std::vector<cv::Point3f> obj;
    std::vector<cv::Point2f> nrm;
    std::vector<int> id;
    for (size_t i = 0; i < next.size(); i++) {
      if (!st[i] || !usable(next[i], pyr[0].size(), 2))
        continue;
      const Vector2d n = cam_[0].undistort(Vector2d(next[i].x, next[i].y));
      obj.emplace_back((float)boot_.X[i].x(), (float)boot_.X[i].y(), (float)boot_.X[i].z());
      nrm.emplace_back((float)n.x(), (float)n.y());
      id.push_back((int)i);
    }
    if ((int)obj.size() < P_.vi_min_pts)
      return false;
    cv::Mat rvec, tvec;
    std::vector<int> inl;
    if (!cv::solvePnPRansac(obj, nrm, cv::Mat::eye(3, 3, CV_64F), cv::Mat(), rvec, tvec, false, 60, 2.0 * P_.px_sigma / cam_[0].f, 0.99, inl) ||
        (int)inl.size() < P_.vi_min_pts)
      return false;
    cv::Mat Rcv;
    cv::Rodrigues(rvec, Rcv);
    Matrix3d Rp;
    for (int r = 0; r < 3; r++)
      for (int c = 0; c < 3; c++)
        Rp(r, c) = Rcv.at<double>(r, c);
    const Vector3d tp(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2));
    // X_Ck = Rp X_C0 + tp, X_C = Rc X_I + pc  ->  cuerpo k respecto al cuerpo 0.
    const Matrix3d &Rc = cam_[0].R_ItoC;
    const Vector3d &pc = cam_[0].p_IinC;
    const Matrix3d Rk0 = Rc.transpose() * Rp * Rc;
    const Vector3d tk0 = Rc.transpose() * (Rp * pc + tp - pc);
    boot_.poses.push_back({t, Rk0.transpose(), -Rk0.transpose() * tk0});
    std::vector<Vector3d> X;
    std::vector<cv::Point2f> px;
    for (int i : inl)
      X.push_back(boot_.X[id[i]]), px.push_back(next[id[i]]);
    boot_.X.swap(X), boot_.px.swap(px), boot_.pyr = pyr;
    return true;
  }

  // Alineación: velocidad y gravedad en el cuerpo 0. Devuelve false si los datos no son coherentes.
  bool boot_align(Matrix3d &R_wb, Vector3d &v_w) const {
    const auto &ps = boot_.poses;
    if (ps.size() < 4 || ps.back().t - boot_.t0 < P_.vi_window)
      return false;
    std::vector<double> ts;
    for (const auto &q : ps)
      ts.push_back(q.t);
    std::vector<Matrix3d> R;
    std::vector<Vector3d> al, be;
    if (!preintegrate(boot_.t0, ts, R, al, be))
      return false;
    const int n = (int)ps.size() - 1;
    MatrixXd A = MatrixXd::Zero(3 * n, 6);
    VectorXd b(3 * n);
    for (int k = 1; k <= n; k++) {
      // la visión y el giróscopo deben contar el mismo giro
      if (Eigen::AngleAxisd(ps[k].R.transpose() * R[k]).angle() * 180 / M_PI > P_.vi_max_deg)
        return false;
      const double t = ps[k].t - boot_.t0;
      A.block<3, 3>(3 * (k - 1), 0) = t * Matrix3d::Identity();
      A.block<3, 3>(3 * (k - 1), 3) = -0.5 * t * t * Matrix3d::Identity();
      b.segment<3>(3 * (k - 1)) = ps[k].p - al[k];
    }
    const VectorXd x = A.colPivHouseholderQr().solve(b);
    const Vector3d g_free = x.tail<3>();
    if (std::abs(g_free.norm() - P_.gravity) > 1.0)
      return false;
    const Vector3d g = P_.gravity * g_free.normalized();
    double num_t2 = 0;
    Vector3d num = Vector3d::Zero();
    for (int k = 1; k <= n; k++) {
      const double t = ps[k].t - boot_.t0;
      num += t * (b.segment<3>(3 * (k - 1)) + 0.5 * t * t * g), num_t2 += t * t;
    }
    const Vector3d v0 = num / num_t2;
    double rss = 0;
    for (int k = 1; k <= n; k++) {
      const double t = ps[k].t - boot_.t0;
      rss += (ps[k].p - (v0 * t - 0.5 * g * t * t + al[k])).squaredNorm();
    }
    if (std::sqrt(rss / n) > P_.vi_max_rms)
      return false;
    const Matrix3d R_w0 = Eigen::Quaterniond::FromTwoVectors(g, Vector3d::UnitZ()).toRotationMatrix();
    R_wb = R_w0 * R[n];
    v_w = R_w0 * (v0 - g * (ps[n].t - boot_.t0) + be[n]);
    return true;
  }

  bool try_init(double t, const cv::Mat &img, const cv::Mat &right) {
    while (!imu_.empty() && imu_.front().t < t - 1.5)
      imu_.pop_front();
    if (first_try_ < 0)
      first_try_ = t;
    Vector3d am = Vector3d::Zero(), wm = Vector3d::Zero();
    double w2 = 0, a2 = 0;
    int n = 0;
    double t0 = 1e18;
    for (const auto &s : imu_)
      if (s.t <= t && s.t >= t - P_.init_window)
        am += s.a, wm += s.w, w2 += s.w.squaredNorm(), a2 += s.a.squaredNorm(), ++n, t0 = std::min(t0, s.t);
    if (n < 20 || t - t0 < 0.8 * P_.init_window)
      return false;
    am /= n, wm /= n;
    const double wvar = w2 / n - wm.squaredNorm(), astd = std::sqrt(std::max(0.0, a2 / n - am.squaredNorm()));
    bg_ = has_prior_ ? prior_bg_ : wvar < 1e-5 ? wm : Vector3d::Zero(); // quieto: sesgo del giróscopo directo
    ba_ = has_prior_ ? prior_ba_ : Vector3d::Zero();
    std::vector<cv::Mat> pyr;
    cv::buildOpticalFlowPyramid(img, pyr, cv::Size(P_.win, P_.win), P_.levels);

    int mode = 0;
    Matrix3d R0;
    Vector3d v0 = Vector3d::Zero();
    if (P_.init_vi) {
      if (boot_.t0 < 0 || t - boot_.t0 > P_.vi_max_s || !boot_track(t, pyr))
        boot_start(t, img, pyr, right);
      else if (boot_align(R0, v0))
        // solo con movimiento claro; despacio, el arranque de siempre (validado) es mejor
        mode = v0.norm() > P_.vi_min_speed || (wm - bg_).norm() > P_.vi_min_dps * M_PI / 180 ? 2 : 1;
      const bool imu_quiet = astd < P_.quiet_acc && (wm - bg_).norm() < P_.quiet_dps * M_PI / 180;
      // Desplazamiento visual desde el primer cuadro, con margen para el ruido de PnP en intervalos cortos.
      bool still_vis = false;
      if (boot_.poses.size() >= 2)
        still_vis = boot_.poses.back().p.norm() < 0.02 + P_.quiet_mps * (boot_.poses.back().t - boot_.t0);
      // Quieto según la visión (aunque la IMU vibre, p. ej. un dron en tierra) o según la IMU con poco desplazamiento visual.
      const bool slow_turn = (wm - bg_).norm() < P_.quiet_dps * M_PI / 180;
      if (mode == 0 && still_vis && (slow_turn || imu_quiet))
        mode = 1;
      if (boot_.t0 >= 0 && textured_since_ < 0)
        textured_since_ = t;
      if (mode == 0 && textured_since_ >= 0 && t - textured_since_ > P_.vi_fallback_s)
        mode = 3; // sin alineación posible (poca textura): el arranque anterior
      if (mode == 0)
        return false;
    } else {
      mode = 1;
    }
    if (mode != 2) {
      R0 = Eigen::Quaterniond::FromTwoVectors(am, Vector3d::UnitZ()).toRotationMatrix();
      v0.setZero();
    }
    R_ = R0, p_.setZero(), v_ = v0;
    Cov_ = MatrixXd::Zero(15, 15);
    const double st = (mode == 2 ? P_.vi_sig_tilt_deg : P_.sig_tilt0_deg) * M_PI / 180;
    const double sv = mode == 2 ? P_.vi_sig_v : P_.sig_v0;
    Cov_.block<3, 3>(0, 0) = Vector3d(st * st, st * st, 1e-6).asDiagonal();
    Cov_.block<3, 3>(3, 3) = 1e-6 * Matrix3d::Identity();
    Cov_.block<3, 3>(6, 6) = sv * sv * Matrix3d::Identity();
    Cov_.block<3, 3>(9, 9) = P_.sig_bg0 * P_.sig_bg0 * Matrix3d::Identity();
    Cov_.block<3, 3>(12, 12) = P_.sig_ba0 * P_.sig_ba0 * Matrix3d::Identity();
    // El estado vive en el instante de la imagen.
    Imu before = imu_.front(), after = imu_.back();
    for (const auto &s : imu_) {
      if (s.t <= t)
        before = s;
      else {
        after = s;
        break;
      }
    }
    last_ = after.t > before.t ? lerp(before, after, t) : Imu{t, before.w, before.a};
    t_ = t;
    anc_.clear(), lms_.clear();
    keyframe(img, pyr, right);
    if ((int)lms_.size() < P_.init_min_feats) {
      anc_.clear(), lms_.clear();
      return false;
    }
    while (!imu_.empty() && imu_.front().t <= t)
      imu_.pop_front();
    prev_pyr_ = std::move(pyr);
    boot_ = Boot();
    init_ = true;
    init_mode_ = mode;
    t_init_ = t;
    return true;
  }

  // ---------- Propagación IMU (punto medio) y covarianza ----------
  void step(const Imu &a, const Imu &b) {
    const double dt = b.t - a.t;
    if (dt <= 0)
      return;
    const Vector3d w = 0.5 * (a.w + b.w) - bg_, acc = 0.5 * (a.a + b.a) - ba_;
    const Matrix3d dR = so3_exp(w * dt);
    const Matrix3d Rm = R_ * so3_exp(0.5 * w * dt);
    const Vector3d aw = Rm * acc - Vector3d(0, 0, P_.gravity);
    p_ += v_ * dt + 0.5 * aw * dt * dt;
    v_ += aw * dt;
    Eigen::Matrix<double, 15, 15> F = Eigen::Matrix<double, 15, 15>::Identity();
    F.block<3, 3>(0, 0) = dR.transpose();
    F.block<3, 3>(0, 9) = -Matrix3d::Identity() * dt;
    F.block<3, 3>(3, 0) = -0.5 * R_ * skew(acc) * dt * dt;
    F.block<3, 3>(3, 6) = Matrix3d::Identity() * dt;
    F.block<3, 3>(3, 12) = -0.5 * R_ * dt * dt;
    F.block<3, 3>(6, 0) = -R_ * skew(acc) * dt;
    F.block<3, 3>(6, 12) = -R_ * dt;
    R_ = R_ * dR;
    Phi_ = F * Phi_;
    const double m = P_.noise_mult * P_.noise_mult;
    Eigen::Matrix<double, 15, 1> q = Eigen::Matrix<double, 15, 1>::Zero();
    q.segment<3>(0).setConstant(m * P_.sigma_w * P_.sigma_w * dt);
    q.segment<3>(6).setConstant(m * P_.sigma_a * P_.sigma_a * dt);
    q.segment<3>(9).setConstant(m * P_.sigma_wb * P_.sigma_wb * dt);
    q.segment<3>(12).setConstant(m * P_.sigma_ab * P_.sigma_ab * dt);
    Q_ = F * Q_ * F.transpose();
    Q_.diagonal() += q;
  }
  Eigen::Matrix<double, 15, 15> Phi_, Q_;

  void propagate_to(double t) {
    Phi_.setIdentity(), Q_.setZero();
    while (!imu_.empty() && imu_.front().t <= t) {
      step(last_, imu_.front());
      last_ = imu_.front();
      imu_.pop_front();
    }
    if (t > last_.t) {
      const Imu end = imu_.empty() ? Imu{t, last_.w, last_.a} : lerp(last_, imu_.front(), t);
      step(last_, end);
      last_ = end;
    }
    t_ = t;
    // P_II <- Φ P_II Φᵀ + Q, P_IA <- Φ P_IA (las anclas no se mueven)
    const int n = dim();
    Cov_.topLeftCorner<15, 15>() = Phi_ * Cov_.topLeftCorner<15, 15>() * Phi_.transpose() + Q_;
    if (n > 15) {
      Cov_.topRightCorner(15, n - 15) = Phi_ * Cov_.topRightCorner(15, n - 15);
      Cov_.bottomLeftCorner(n - 15, 15) = Cov_.topRightCorner(15, n - 15).transpose();
    }
  }

  // ---------- Modelo de medida ----------
  // Punto del landmark en la cámara izquierda actual y Jacobianos.
  struct Meas {
    Vector2d r;
    Eigen::Matrix<double, 2, 6> Hc, Ha; // (θ, p) actual y del ancla
    Vector2d Hrho;
    Eigen::Matrix<double, 2, 2> Hbear;
    int ai;
    bool ok;
  };
  Meas measure(const Landmark &l, const Vector2d &z) const {
    Meas m;
    m.ok = false;
    m.ai = anchor_index(l.anchor);
    if (m.ai < 0 || l.rho <= 0)
      return m;
    const Anchor &a = anc_[m.ai];
    const Matrix3d &Rc = cam_[0].R_ItoC;
    const Vector3d &pc = cam_[0].p_IinC;
    const Vector3d fCa = Vector3d(l.bear.x(), l.bear.y(), 1) / l.rho;
    const Vector3d xIa = Rc.transpose() * (fCa - pc);
    const Vector3d pf = a.R * xIa + a.p;
    const Vector3d xI = R_.transpose() * (pf - p_);
    const Vector3d xC = Rc * xI + pc;
    if (xC.z() < 0.05)
      return m;
    Eigen::Matrix<double, 2, 3> J;
    J << 1 / xC.z(), 0, -xC.x() / (xC.z() * xC.z()), 0, 1 / xC.z(), -xC.y() / (xC.z() * xC.z());
    const Eigen::Matrix<double, 2, 3> JC = J * Rc;
    const Eigen::Matrix<double, 2, 3> JW = JC * R_.transpose();
    m.Hc.leftCols<3>() = JC * skew(xI);
    m.Hc.rightCols<3>() = -JW;
    m.Ha.leftCols<3>() = -JW * a.R * skew(xIa);
    m.Ha.rightCols<3>() = JW;
    const Eigen::Matrix<double, 2, 3> Jf = JW * a.R * Rc.transpose();
    m.Hrho = Jf * (-fCa / l.rho);
    m.Hbear = Jf.leftCols<2>() / l.rho;
    m.r = z - xC.head<2>() / xC.z();
    m.ok = true;
    return m;
  }

  cv::Point2f predict_px(const Landmark &l) const {
    Meas m = measure(l, Vector2d::Zero());
    if (!m.ok)
      return l.px;
    const Vector2d uv = cam_[0].distort(-m.r);
    return cv::Point2f((float)uv.x(), (float)uv.y());
  }

  bool usable(const cv::Point2f &q, const cv::Size &s, int border) const {
    if (q.x < border || q.y < border || q.x >= s.width - border || q.y >= s.height - border)
      return false;
    const cv::Mat &mk = cam_[0].mask;
    return mk.empty() || mk.at<uint8_t>((int)q.y, (int)q.x) <= 127;
  }

  // ---------- Seguimiento KLT de la cámara izquierda con predicción inercial ----------
  void track(const std::vector<cv::Mat> &pyr, const cv::Size &size) {
    if (lms_.empty() || prev_pyr_.empty())
      return;
    std::vector<cv::Point2f> a, b;
    a.reserve(lms_.size()), b.reserve(lms_.size());
    for (const auto &l : lms_) {
      a.push_back(l.px);
      b.push_back(P_.predict ? predict_px(l) : l.px);
    }
    std::vector<uchar> st;
    std::vector<float> err;
    cv::calcOpticalFlowPyrLK(prev_pyr_, pyr, a, b, st, err, cv::Size(P_.win, P_.win), P_.levels,
                             cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 20, 0.03), cv::OPTFLOW_USE_INITIAL_FLOW);
    std::vector<Landmark> keep;
    keep.reserve(lms_.size());
    for (size_t i = 0; i < lms_.size(); i++) {
      if (!st[i] || !usable(b[i], size, 2))
        continue;
      Landmark l = lms_[i];
      l.px = b[i];
      l.obs = cam_[0].undistort(Vector2d(b[i].x, b[i].y));
      keep.push_back(l);
    }
    lms_.swap(keep);
    stats.tracked += lms_.size();
  }

  // ---------- Actualización EKF con compresión QR ----------
  void update() {
    const int n = dim();
    const double sn = P_.px_sigma / cam_[0].f, sn2 = sn * sn;
    std::vector<int> idx;
    std::vector<Eigen::Matrix<double, 2, Eigen::Dynamic>> Hs;
    std::vector<Vector2d> rs;
    std::vector<Meas> ms(lms_.size());
    std::vector<char> keep(lms_.size(), 1);
    int tried = 0, gated = 0;
    for (size_t i = 0; i < lms_.size(); i++) {
      Landmark &l = lms_[i];
      if (anc_[anchor_index(l.anchor)].t >= t_)
        continue;
      Meas m = measure(l, l.obs);
      ms[i] = m;
      if (!m.ok) {
        keep[i] = 0;
        continue;
      }
      Eigen::Matrix<double, 2, Eigen::Dynamic> H = Eigen::Matrix<double, 2, Eigen::Dynamic>::Zero(2, n);
      H.leftCols<3>() = m.Hc.leftCols<3>();
      H.block<2, 3>(0, 3) = m.Hc.rightCols<3>();
      H.block<2, 6>(0, 15 + 6 * m.ai) = m.Ha;
      const Eigen::Matrix2d Rn = sn2 * Eigen::Matrix2d::Identity() + m.Hrho * l.var * m.Hrho.transpose() + sn2 * m.Hbear * m.Hbear.transpose();
      const Eigen::Matrix2d S = H * Cov_ * H.transpose() + Rn;
      const double chi = m.r.dot(S.ldlt().solve(m.r));
      const double wide = t_ - t_init_ < 1.0 ? 4.0 : 1.0;
      ++tried;
      if (chi > wide * P_.gate || m.r.norm() * cam_[0].f > wide * P_.max_px) {
        if (++l.fails >= 2)
          keep[i] = 0;
        ++stats.gated;
        ++gated;
        continue;
      }
      l.fails = 0;
      nis_sum_ += chi, ++nis_n_;
      // Blanqueo: L⁻¹ con Rn = L Lᵀ
      const Eigen::Matrix2d L = Rn.llt().matrixL();
      Hs.push_back(L.triangularView<Eigen::Lower>().solve(H));
      rs.push_back(L.triangularView<Eigen::Lower>().solve(m.r));
      idx.push_back((int)i);
    }
    support_ = (int)idx.size();
    // Pose dudosa: casi nada que medir o la mayoría de las medidas no cuadran con la predicción.
    const bool bad = t_ - t_init_ > 1.0 && (support_ < 3 || (tried >= 10 && gated > P_.bad_gated * tried));
    suspect_run_ = bad ? suspect_run_ + 1 : 0;
    stats.inliers += support_;
    if (support_ >= 3) {
      const int rows = 2 * support_;
      MatrixXd H(rows, n);
      VectorXd r(rows);
      for (int k = 0; k < support_; k++)
        H.middleRows<2>(2 * k) = Hs[k], r.segment<2>(2 * k) = rs[k];
      if (rows > n) { // compresión: H = Q [R1; 0]
        Eigen::HouseholderQR<MatrixXd> qr(H);
        r = (qr.householderQ().transpose() * r).head(n).eval();
        H = qr.matrixQR().topRows(n).triangularView<Eigen::Upper>();
      }
      const MatrixXd PHt = Cov_ * H.transpose();
      MatrixXd S = H * PHt;
      S.diagonal().array() += 1.0;
      const Eigen::LDLT<MatrixXd> ldlt(S);
      const MatrixXd K = ldlt.solve(PHt.transpose()).transpose();
      const VectorXd dx = K * r;
      Cov_ -= K * PHt.transpose();
      Cov_ = 0.5 * (Cov_ + Cov_.transpose()).eval();
      apply(dx);
    }
    // Refinado de profundidad (filtro escalar por landmark con las poses ya corregidas).
    if (P_.refine && support_ >= 3)
      for (int i : idx) {
        Landmark &l = lms_[i];
        const Meas m = measure(l, l.obs);
        if (!m.ok)
          continue;
        const double info = m.Hrho.squaredNorm() / (sn2 * P_.refine_inflate);
        const double var = 1.0 / (1.0 / l.var + info);
        const double rho = l.rho + var * m.Hrho.dot(m.r) / (sn2 * P_.refine_inflate);
        if (rho > 1.0 / P_.depth_max && rho < 1.0 / P_.depth_min)
          l.rho = rho, l.var = var;
      }
    std::vector<Landmark> out;
    out.reserve(lms_.size());
    for (size_t i = 0; i < lms_.size(); i++)
      if (keep[i])
        out.push_back(lms_[i]);
    lms_.swap(out);
  }

  void apply(const VectorXd &dx) {
    R_ = R_ * so3_exp(dx.segment<3>(0));
    p_ += dx.segment<3>(3), v_ += dx.segment<3>(6), bg_ += dx.segment<3>(9), ba_ += dx.segment<3>(12);
    for (size_t i = 0; i < anc_.size(); i++) {
      anc_[i].R = anc_[i].R * so3_exp(dx.segment<3>(15 + 6 * i));
      anc_[i].p += dx.segment<3>(18 + 6 * i);
    }
  }

  // ---------- Anclas ----------
  void add_anchor() {
    const int n = dim();
    MatrixXd C = MatrixXd::Zero(n + 6, n + 6);
    C.topLeftCorner(n, n) = Cov_;
    C.block(n, 0, 6, n) = Cov_.topRows(6);
    C.block(0, n, n, 6) = Cov_.leftCols(6);
    C.block<6, 6>(n, n) = Cov_.topLeftCorner<6, 6>();
    Cov_.swap(C);
    anc_.push_back({next_anchor_++, t_, R_, p_, 0});
  }
  void remove_anchor(int i) {
    const int n = dim(), s = 15 + 6 * i, tail = n - s - 6;
    MatrixXd C(n - 6, n - 6);
    C.topLeftCorner(s, s) = Cov_.topLeftCorner(s, s);
    C.topRightCorner(s, tail) = Cov_.topRightCorner(s, tail);
    C.bottomLeftCorner(tail, s) = Cov_.bottomLeftCorner(tail, s);
    C.bottomRightCorner(tail, tail) = Cov_.bottomRightCorner(tail, tail);
    Cov_.swap(C);
    anc_.erase(anc_.begin() + i);
  }
  // Un ancla sin landmarks no aporta: se marginaliza (borrar filas y columnas).
  void prune_anchors() {
    for (int i = (int)anc_.size() - 2; i >= 0; i--) {
      const long id = anc_[i].id;
      if (std::none_of(lms_.begin(), lms_.end(), [&](const Landmark &l) { return l.anchor == id; }))
        remove_anchor(i);
    }
  }
  bool needs_keyframe() const {
    if (anc_.empty())
      return true;
    int newest = 0;
    for (const auto &l : lms_)
      newest += l.anchor == anc_.back().id;
    return lms_.size() < P_.kf_ratio * P_.max_feats || newest < 0.5 * anc_.back().born;
  }

  // Pasa los landmarks del ancla `i` al ancla más nueva (la pose actual): rayo = observación actual.
  void reanchor(int i) {
    const long from = anc_[i].id, to = anc_.back().id;
    for (auto &l : lms_) {
      if (l.anchor != from)
        continue;
      const Vector3d fCa = Vector3d(l.bear.x(), l.bear.y(), 1) / l.rho;
      const Anchor &a = anc_[i];
      const Vector3d pf = a.R * (cam_[0].R_ItoC.transpose() * (fCa - cam_[0].p_IinC)) + a.p;
      const Vector3d xC = cam_[0].R_ItoC * (R_.transpose() * (pf - p_)) + cam_[0].p_IinC;
      const Vector3d fCk = Vector3d(l.bear.x(), l.bear.y(), 1) / (l.rho * 1.01);
      const Vector3d pk = a.R * (cam_[0].R_ItoC.transpose() * (fCk - cam_[0].p_IinC)) + a.p;
      const Vector3d xk = cam_[0].R_ItoC * (R_.transpose() * (pk - p_)) + cam_[0].p_IinC;
      if (xC.z() < 0.05 || xk.z() < 0.05) {
        l.rho = -1;
        continue;
      }
      const double rho0 = 1 / xC.z(), d = (1 / xk.z() - rho0) / (0.01 * l.rho);
      l.anchor = to;
      l.bear = l.obs;
      l.rho = rho0;
      l.var = d * d * l.var + std::pow(P_.reanchor_rel * rho0, 2);
    }
    lms_.erase(std::remove_if(lms_.begin(), lms_.end(), [](const Landmark &l) { return l.rho <= 0; }), lms_.end());
  }

  // ---------- Keyframe: nueva ancla, detección FAST en rejilla y triangulación estéreo ----------
  void keyframe(const cv::Mat &img, const std::vector<cv::Mat> &pyr, const cv::Mat &right_raw) {
    add_anchor();
    ++stats.keyframes;
    if ((int)anc_.size() > P_.max_anchors) {
      reanchor(0);
      remove_anchor(0);
    }
    const int need = P_.max_feats - (int)lms_.size();
    if (need <= 0)
      return;
    std::vector<cv::Point2f> have;
    for (const auto &l : lms_)
      have.push_back(l.px);
    const std::vector<cv::Point2f> cand = detect(img, have, need);
    if (cand.empty())
      return;
    // Profundidad inicial del estéreo: la mediana de los puntos vivos.
    double depth = 2.0;
    if (!lms_.empty()) {
      std::vector<double> d;
      for (const auto &l : lms_)
        d.push_back(1 / l.rho);
      std::nth_element(d.begin(), d.begin() + d.size() / 2, d.end());
      depth = d[d.size() / 2];
    }
    std::vector<cv::Point2f> px;
    std::vector<Vector3d> X;
    stereo(pyr, right_raw, cand, depth, px, X);
    for (size_t i = 0; i < X.size(); i++) {
      Landmark l;
      l.anchor = anc_.back().id;
      l.bear = X[i].head<2>() / X[i].z();
      l.rho = 1 / X[i].z();
      l.var = sig_rho_stereo_ * sig_rho_stereo_ + std::pow(0.01 * l.rho, 2);
      l.px = px[i];
      l.obs = l.bear;
      lms_.push_back(l);
    }
    // Los re-anclados también cuentan como nacidos en esta ancla.
    anc_.back().born = (int)std::count_if(lms_.begin(), lms_.end(), [&](const Landmark &l) { return l.anchor == anc_.back().id; });
    stats.born += (long)X.size();
  }

  // FAST en rejilla, lejos de los puntos `have` y fuera de la máscara.
  std::vector<cv::Point2f> detect(const cv::Mat &img, const std::vector<cv::Point2f> &have, int need) const {
    std::vector<cv::Point2f> cand;
    const cv::Size size = img.size();
    const int cw = std::max(1, P_.min_px);
    cv::Mat occ = cv::Mat::zeros(size.height / cw + 1, size.width / cw + 1, CV_8U);
    for (const auto &q : have)
      occ.at<uint8_t>((int)q.y / cw, (int)q.x / cw) = 1;
    std::vector<cv::KeyPoint> kps;
    cv::FAST(img, kps, P_.fast_th, true);
    if ((int)kps.size() < 2 * need) {
      kps.clear();
      cv::FAST(img, kps, P_.fast_th / 2, true);
    }
    std::sort(kps.begin(), kps.end(), [](const cv::KeyPoint &a, const cv::KeyPoint &b) { return a.response > b.response; });
    auto cell_of = [&](const cv::Point2f &q) {
      return std::min(P_.grid_y - 1, (int)(q.y * P_.grid_y / size.height)) * P_.grid_x + std::min(P_.grid_x - 1, (int)(q.x * P_.grid_x / size.width));
    };
    std::vector<int> cell(P_.grid_x * P_.grid_y, 0);
    for (const auto &q : have)
      ++cell[cell_of(q)];
    const int cap = std::max(1, (int)std::ceil(1.5 * P_.max_feats / (P_.grid_x * P_.grid_y)));
    for (const auto &k : kps) {
      if ((int)cand.size() >= need)
        break;
      if (!usable(k.pt, size, P_.win / 2 + 2))
        continue;
      uint8_t &o = occ.at<uint8_t>((int)k.pt.y / cw, (int)k.pt.x / cw);
      int &c = cell[cell_of(k.pt)];
      if (o || c >= cap)
        continue;
      o = 1, ++c;
      cand.push_back(k.pt);
    }
    return cand;
  }

  // Estéreo: KLT izquierda -> derecha partiendo de la profundidad `depth`, triangulación y comprobación epipolar.
  // Devuelve los puntos aceptados (píxel izquierdo y punto 3D en la cámara izquierda).
  void stereo(const std::vector<cv::Mat> &pyr, const cv::Mat &right_raw, const std::vector<cv::Point2f> &cand, double depth,
              std::vector<cv::Point2f> &px, std::vector<Vector3d> &X) const {
    px.clear(), X.clear();
    if (cand.empty())
      return;
    std::vector<cv::Point2f> guess;
    std::vector<Vector2d> nl;
    for (const auto &q : cand) {
      const Vector2d n = cam_[0].undistort(Vector2d(q.x, q.y));
      nl.push_back(n);
      const Vector3d xr = R_RL_ * (Vector3d(n.x(), n.y(), 1) * depth) + t_RL_;
      const Vector2d uv = xr.z() > 0.05 ? cam_[1].distort(xr.head<2>() / xr.z()) : Vector2d(q.x, q.y);
      guess.emplace_back((float)uv.x(), (float)uv.y());
    }
    cv::Mat right;
    if (P_.hist)
      cv::equalizeHist(right_raw, right);
    else
      right = right_raw;
    std::vector<cv::Mat> rpyr;
    cv::buildOpticalFlowPyramid(right, rpyr, cv::Size(P_.win, P_.win), P_.levels);
    std::vector<uchar> st;
    std::vector<float> err;
    cv::calcOpticalFlowPyrLK(pyr, rpyr, cand, guess, st, err, cv::Size(P_.win, P_.win), P_.levels,
                             cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 20, 0.03), cv::OPTFLOW_USE_INITIAL_FLOW);
    const double tol = 2.0 * P_.px_sigma / cam_[1].f;
    for (size_t i = 0; i < cand.size(); i++) {
      if (!st[i] || guess[i].x < 0 || guess[i].y < 0 || guess[i].x >= right.cols || guess[i].y >= right.rows)
        continue;
      const Vector2d nr = cam_[1].undistort(Vector2d(guess[i].x, guess[i].y));
      const Vector3d dl = R_RL_ * Vector3d(nl[i].x(), nl[i].y(), 1), dr(nr.x(), nr.y(), 1);
      Eigen::Matrix<double, 3, 2> A;
      A << dl, -dr;
      const Vector2d lam = (A.transpose() * A).ldlt().solve(-A.transpose() * t_RL_);
      if (!(lam(0) > P_.depth_min && lam(0) < P_.depth_max && lam(1) > 0))
        continue;
      const Vector3d xr = lam(0) * dl + t_RL_;
      if ((xr.head<2>() / xr.z() - nr).norm() > tol)
        continue;
      px.push_back(cand[i]);
      X.push_back(Vector3d(nl[i].x(), nl[i].y(), 1) * lam(0));
    }
  }
};

} // namespace lite
