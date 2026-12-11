// ANDA · fusion espacial IMU + Carina para el render (UNO Q).  Cabecera unica, C++17, sin dependencias.
//
// Problema (docs/ANDA_UNOQ_SPATIAL_FUSION.md): en la placa, la pose de get_gl_pose lleva correcciones del VIO que
// la IMU no mide: un diente de sierra de traslacion (la propagacion del SDK deriva decenas de mm/s y vuelve atras
// en cada fotograma) y saltos de rotacion, sobre todo de guinada, de 2-12 grados en una sola consulta.
//
// Solucion: dos filtros de Kalman en cascada alimentados con la IMU cruda a 1 kHz.
//   Rotacion (EKF de error, 6 estados [dtheta, b_g]):  R <- R Exp(R_bi (w - b_g) dt);  medida: Log(R_carina R^T).
//   Traslacion (KF, 9 estados [p, v, b_a]):           a = R R_bi (f - b_a) - g;  medida: posicion de Carina.
// En alta frecuencia mandan las medidas inerciales (sin retardo); en baja frecuencia manda Carina.  Las
// correcciones grandes de Carina se aplican enteras, repartidas con constante blend_tau_s, y la pose fusionada
// nunca se separa de Carina mas de max_dev_m / max_dev_deg.  Saltos enormes (reanclajes) se muestran tal cual.
// Sin seguimiento (status != 0) no hay salida valida: el llamador conserva todas sus protecciones.
//
// Referencia Python identica: tools/spatial_fusion/sf_estimators.py (clase Fusion).  Paridad:
// tools/spatial_fusion/sf_parity.py.  Coste medido: ver el informe (microsegundos por pose en el A53).
//
// Uso (dos hilos): push_imu() desde el callback IMU; update() desde el bucle de pose con el instante de la ultima
// IMU que propago la pose (el SDK propaga hasta la ultima IMU recibida, no hasta la llamada).  Mismo reloj en ambos.
#pragma once

#include <cmath>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <vector>

namespace anda_sf {

struct Params {
    // traslacion
    double sigma_acc = 0.3;        // m/s^2/sqrt(Hz)
    double sigma_ba = 0.01;        // m/s^2/sqrt(s)
    double sigma_pos = 0.015;      // m
    double ba_init = 0.25;         // m/s^2
    double vel_init = 0.5;         // m/s
    double reset_gate_m = 0.15;
    double soft_dev_m = 0.012;
    double max_dev_m = 0.060;
    // rotacion
    bool rotation = true;
    double sigma_gyr = 0.01;       // rad/s/sqrt(Hz)
    double sigma_bg = 0.0005;      // rad/s/sqrt(s)
    double sigma_rot_deg = 0.6;
    double bg_init = 0.02;         // rad/s
    double rot_gate_deg = 25.0;
    double soft_dev_deg = 0.8;
    double max_dev_deg = 10.0;
    double blend_tau_s = 0.30;
    // comunes
    double max_gap_s = 0.25;
    bool use_bias = true;
    double g = 9.80665;
    // IMU -> cuerpo del SDK (marco GL), filas.  tools/spatial_fusion/sf_calib.py
    double r_bi[9] = {-1, 0, 0, 0, 0, 1, 0, 1, 0};

    // Perfiles para comparar en las gafas: conservador (sigue mas a Carina), medio, firme (confia mas en la IMU)
    static Params profile(const char* name) {
        Params p;
        if (name && std::strcmp(name, "conservador") == 0) { p.sigma_pos = 0.010; p.sigma_rot_deg = 0.4; }
        else if (name && std::strcmp(name, "firme") == 0) { p.sigma_pos = 0.025; p.sigma_rot_deg = 1.0; }
        return p;
    }
};

enum Flags : int {
    kReset = 1,            // (re)inicio: la salida es la pose de Carina
    kTransJump = 2,        // salto de traslacion > reset_gate: mostrado de golpe
    kTransBlend = 4,       // correccion grande de traslacion repartida
    kRotJump = 8,          // salto de rotacion > rot_gate: mostrado de golpe
    kRotBlend = 16,        // correccion grande de rotacion repartida
    kRotClamp = 32,        // rotacion en la cota dura
    kTransClamp = 64,      // traslacion en la cota dura
};

struct Output {
    bool valid = false;
    int flags = 0;
    double pos[3] = {0, 0, 0};
    double vel[3] = {0, 0, 0};
    double quat[4] = {1, 0, 0, 0};   // w,x,y,z  (R_wb)
    double omega_b[3] = {0, 0, 0};   // rad/s, marco cuerpo
    double dev_m = 0.0;              // |fusion - Carina| tras la correccion
    double dev_deg = 0.0;
    double innov_m = 0.0;            // innovacion antes de la correccion
    double innov_deg = 0.0;
};

namespace detail {
using M3 = double[9];

inline void m3_id(double* a) { std::memset(a, 0, 9 * sizeof(double)); a[0] = a[4] = a[8] = 1.0; }
inline void m3_mul(const double* a, const double* b, double* c) {
    double t[9];
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            t[i * 3 + j] = a[i * 3] * b[j] + a[i * 3 + 1] * b[3 + j] + a[i * 3 + 2] * b[6 + j];
    std::memcpy(c, t, sizeof(t));
}
inline void m3_mul_bt(const double* a, const double* b, double* c) {   // a * b^T
    double t[9];
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            t[i * 3 + j] = a[i * 3] * b[j * 3] + a[i * 3 + 1] * b[j * 3 + 1] + a[i * 3 + 2] * b[j * 3 + 2];
    std::memcpy(c, t, sizeof(t));
}
inline void m3_vec(const double* a, const double* v, double* o) {
    double t0 = a[0] * v[0] + a[1] * v[1] + a[2] * v[2];
    double t1 = a[3] * v[0] + a[4] * v[1] + a[5] * v[2];
    double t2 = a[6] * v[0] + a[7] * v[1] + a[8] * v[2];
    o[0] = t0; o[1] = t1; o[2] = t2;
}
inline double norm3(const double* v) { return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

inline void quat_to_mat(const double* q_in, double* r) {
    double w = q_in[0], x = q_in[1], y = q_in[2], z = q_in[3];
    double n = std::sqrt(w * w + x * x + y * y + z * z);
    if (n <= 0) n = 1;
    w /= n; x /= n; y /= n; z /= n;
    r[0] = 1 - 2 * (y * y + z * z); r[1] = 2 * (x * y - z * w);     r[2] = 2 * (x * z + y * w);
    r[3] = 2 * (x * y + z * w);     r[4] = 1 - 2 * (x * x + z * z); r[5] = 2 * (y * z - x * w);
    r[6] = 2 * (x * z - y * w);     r[7] = 2 * (y * z + x * w);     r[8] = 1 - 2 * (x * x + y * y);
}
inline void mat_to_quat(const double* r, double* q) {
    double tr = r[0] + r[4] + r[8];
    if (tr > 0) {
        double s = std::sqrt(tr + 1.0) * 2;
        q[0] = 0.25 * s; q[1] = (r[7] - r[5]) / s; q[2] = (r[2] - r[6]) / s; q[3] = (r[3] - r[1]) / s;
    } else if (r[0] > r[4] && r[0] > r[8]) {
        double s = std::sqrt(1.0 + r[0] - r[4] - r[8]) * 2;
        q[0] = (r[7] - r[5]) / s; q[1] = 0.25 * s; q[2] = (r[1] + r[3]) / s; q[3] = (r[2] + r[6]) / s;
    } else if (r[4] > r[8]) {
        double s = std::sqrt(1.0 + r[4] - r[0] - r[8]) * 2;
        q[0] = (r[2] - r[6]) / s; q[1] = (r[1] + r[3]) / s; q[2] = 0.25 * s; q[3] = (r[5] + r[7]) / s;
    } else {
        double s = std::sqrt(1.0 + r[8] - r[0] - r[4]) * 2;
        q[0] = (r[3] - r[1]) / s; q[1] = (r[2] + r[6]) / s; q[2] = (r[5] + r[7]) / s; q[3] = 0.25 * s;
    }
    if (q[0] < 0) { q[0] = -q[0]; q[1] = -q[1]; q[2] = -q[2]; q[3] = -q[3]; }
}
inline void so3_exp(const double* w, double* r) {
    double a = norm3(w);
    double K[9] = {0, -w[2], w[1], w[2], 0, -w[0], -w[1], w[0], 0};
    m3_id(r);
    if (a < 1e-8) {
        for (int i = 0; i < 9; ++i) r[i] += K[i];
        return;
    }
    double s = std::sin(a) / a, c = (1 - std::cos(a)) / (a * a);
    double K2[9];
    m3_mul(K, K, K2);
    for (int i = 0; i < 9; ++i) r[i] += s * K[i] + c * K2[i];
}
inline void so3_log(const double* r, double* w) {
    double c = (r[0] + r[4] + r[8] - 1) * 0.5;
    c = c > 1 ? 1 : (c < -1 ? -1 : c);
    double a = std::acos(c);
    double v[3] = {r[7] - r[5], r[2] - r[6], r[3] - r[1]};
    double k = (a < 1e-6) ? 0.5 : a / (2 * std::sin(a));
    w[0] = v[0] * k; w[1] = v[1] * k; w[2] = v[2] * k;
}
// Gram-Schmidt por filas (la referencia usa SVD; para R casi ortonormal coinciden a 1e-12)
inline void orthonormalize(double* r) {
    double* a = r; double* b = r + 3; double* c = r + 6;
    double n = norm3(a); for (int i = 0; i < 3; ++i) a[i] /= n;
    double d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    for (int i = 0; i < 3; ++i) b[i] -= d * a[i];
    n = norm3(b); for (int i = 0; i < 3; ++i) b[i] /= n;
    c[0] = a[1] * b[2] - a[2] * b[1]; c[1] = a[2] * b[0] - a[0] * b[2]; c[2] = a[0] * b[1] - a[1] * b[0];
}
// matrices cuadradas pequenas, por filas
template <int N> struct Mat {
    double a[N * N];
    double& operator()(int i, int j) { return a[i * N + j]; }
    double operator()(int i, int j) const { return a[i * N + j]; }
    void zero() { std::memset(a, 0, sizeof(a)); }
    void eye() { zero(); for (int i = 0; i < N; ++i) a[i * N + i] = 1.0; }
};
template <int N> inline void mul(const Mat<N>& A, const Mat<N>& B, Mat<N>& C) {
    Mat<N> T;
    for (int i = 0; i < N; ++i)
        for (int j = 0; j < N; ++j) {
            double s = 0;
            for (int k = 0; k < N; ++k) s += A(i, k) * B(k, j);
            T(i, j) = s;
        }
    C = T;
}
template <int N> inline void mul_bt(const Mat<N>& A, const Mat<N>& B, Mat<N>& C) {   // A * B^T
    Mat<N> T;
    for (int i = 0; i < N; ++i)
        for (int j = 0; j < N; ++j) {
            double s = 0;
            for (int k = 0; k < N; ++k) s += A(i, k) * B(j, k);
            T(i, j) = s;
        }
    C = T;
}
inline bool inv3(const double* m, double* o) {
    double det = m[0] * (m[4] * m[8] - m[5] * m[7]) - m[1] * (m[3] * m[8] - m[5] * m[6]) + m[2] * (m[3] * m[7] - m[4] * m[6]);
    if (std::fabs(det) < 1e-30) return false;
    double id = 1.0 / det;
    o[0] = (m[4] * m[8] - m[5] * m[7]) * id; o[1] = (m[2] * m[7] - m[1] * m[8]) * id; o[2] = (m[1] * m[5] - m[2] * m[4]) * id;
    o[3] = (m[5] * m[6] - m[3] * m[8]) * id; o[4] = (m[0] * m[8] - m[2] * m[6]) * id; o[5] = (m[2] * m[3] - m[0] * m[5]) * id;
    o[6] = (m[3] * m[7] - m[4] * m[6]) * id; o[7] = (m[1] * m[6] - m[0] * m[7]) * id; o[8] = (m[0] * m[4] - m[1] * m[3]) * id;
    return true;
}
// Correccion de Kalman con H = [I3 0] (los 3 primeros estados se miden directamente). Forma de Joseph.
template <int N> inline void kf_update_first3(Mat<N>& P, double* x, const double* innov, double r_var) {
    double S[9], Si[9];
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) S[i * 3 + j] = P(i, j) + (i == j ? r_var : 0.0);
    if (!inv3(S, Si)) return;
    double K[N * 3];
    for (int i = 0; i < N; ++i)
        for (int j = 0; j < 3; ++j) K[i * 3 + j] = P(i, 0) * Si[j] + P(i, 1) * Si[3 + j] + P(i, 2) * Si[6 + j];
    for (int i = 0; i < N; ++i) x[i] += K[i * 3] * innov[0] + K[i * 3 + 1] * innov[1] + K[i * 3 + 2] * innov[2];
    Mat<N> IKH;
    IKH.eye();
    for (int i = 0; i < N; ++i)
        for (int j = 0; j < 3; ++j) IKH(i, j) -= K[i * 3 + j];
    Mat<N> T;
    mul(IKH, P, T);
    mul_bt(T, IKH, P);
    for (int i = 0; i < N; ++i)
        for (int j = 0; j < N; ++j)
            P(i, j) += r_var * (K[i * 3] * K[j * 3] + K[i * 3 + 1] * K[j * 3 + 1] + K[i * 3 + 2] * K[j * 3 + 2]);
}
}  // namespace detail

class Fusion {
public:
    explicit Fusion(const Params& p = Params()) : p_(p) {
        for (int i = 0; i < 3; ++i) {
            Pba_[i * 3 + i] = p_.ba_init * p_.ba_init;
            Pbg_[i * 3 + i] = p_.bg_init * p_.bg_init;
        }
        detail::m3_id(R_);
        imu_.reserve(4096);
    }
    const Params& params() const { return p_; }

    // Hilo del callback IMU.  acc m/s^2, gyr rad/s, marco IMU; t en el mismo reloj que update().
    void push_imu(double t, const float* acc, const float* gyr) {
        if (!std::isfinite(t)) return;
        for (int k = 0; k < 3; ++k)
            if (!std::isfinite(acc[k]) || !std::isfinite(gyr[k])) return;
        std::lock_guard<std::mutex> lk(m_);
        if (imu_.size() >= 8192) imu_.erase(imu_.begin(), imu_.begin() + 4096);   // sin consumidor: no crecer
        imu_.push_back({t, {acc[0], acc[1], acc[2]}, {gyr[0], gyr[1], gyr[2]}});
    }

    // Hilo de pose.  pos y quat (w,x,y,z) de get_gl_pose; t = instante de la ultima IMU usada por esa pose;
    // status 0 = seguimiento estable (tras las guardias del llamador); epoch cambia con cada reset del VIO.
    Output update(double t, const float* pos_f, const float* quat_wxyz, int status, uint64_t epoch) {
        Output o;
        double pos[3] = {pos_f[0], pos_f[1], pos_f[2]};
        double q[4] = {quat_wxyz[0], quat_wxyz[1], quat_wxyz[2], quat_wxyz[3]};
        double Rc[9];
        detail::quat_to_mat(q, Rc);
        take_imu(t);
        if (status != 0) {
            init_ = false;
            drop_until(t);
            fill_raw(o, pos, q);
            o.valid = false;
            return o;
        }
        if (!init_ || epoch != epoch_ || t <= t_ || (t - t_) > p_.max_gap_s) {
            drop_until(t);
            reset(t, pos, Rc, epoch);
            fill_raw(o, pos, q);
            o.valid = true;
            o.flags = kReset;
            body_rate(o.omega_b);
            return o;
        }
        const double dt_pose = t - t_;
        propagate(t);
        n_updates_++;

        // -- rotacion
        if (p_.rotation) {
            double RRt[9], e[3];
            detail::m3_mul_bt(Rc, R_, RRt);
            detail::so3_log(RRt, e);
            double n_e = rad2deg(detail::norm3(e));
            o.innov_deg = n_e;
            if (n_e > p_.rot_gate_deg) {
                o.flags |= kRotJump;
                n_rot_jump_++;
                keep_biases();
                reset_rot(Rc);
            } else {
                double r_var = deg2rad(p_.sigma_rot_deg);
                r_var *= r_var;
                double dx[6] = {0, 0, 0, 0, 0, 0};
                detail::kf_update_first3<6>(Pr_, dx, e, r_var);
                double dR[9];
                detail::so3_exp(dx, dR);
                detail::m3_mul(dR, R_, R_);
                for (int k = 0; k < 3; ++k) bg_[k] += dx[3 + k];
                detail::m3_mul_bt(Rc, R_, RRt);
                detail::so3_log(RRt, e);
                double n2 = rad2deg(detail::norm3(e));
                if (n2 > p_.soft_dev_deg) {
                    double k = 1.0 - std::exp(-dt_pose / p_.blend_tau_s);
                    double ek[3] = {e[0] * k, e[1] * k, e[2] * k};
                    detail::so3_exp(ek, dR);
                    detail::m3_mul(dR, R_, R_);
                    detail::m3_mul_bt(Rc, R_, RRt);
                    detail::so3_log(RRt, e);
                    n2 = rad2deg(detail::norm3(e));
                    o.flags |= kRotBlend;
                }
                if (n2 > p_.max_dev_deg) {
                    double s = -(p_.max_dev_deg / n2);
                    double es[3] = {e[0] * s, e[1] * s, e[2] * s};
                    detail::so3_exp(es, dR);
                    detail::m3_mul(dR, Rc, R_);
                    n2 = p_.max_dev_deg;
                    o.flags |= kRotClamp;
                }
                o.dev_deg = n2;
            }
        }

        // -- traslacion
        double innov[3] = {pos[0] - x_[0], pos[1] - x_[1], pos[2] - x_[2]};
        o.innov_m = detail::norm3(innov);
        if (o.innov_m > p_.reset_gate_m) {
            n_trans_jump_++;
            o.flags |= kTransJump;
            keep_biases();
            reset_trans(pos);
        } else {
            detail::kf_update_first3<9>(P_, x_, innov, p_.sigma_pos * p_.sigma_pos);
            double dev[3] = {x_[0] - pos[0], x_[1] - pos[1], x_[2] - pos[2]};
            double nd = detail::norm3(dev);
            if (nd > p_.soft_dev_m) {
                double k = 1.0 - std::exp(-dt_pose / p_.blend_tau_s);
                for (int i = 0; i < 3; ++i) { x_[i] -= dev[i] * k; dev[i] = x_[i] - pos[i]; }
                nd = detail::norm3(dev);
                o.flags |= kTransBlend;
            }
            if (nd > p_.max_dev_m) {
                for (int i = 0; i < 3; ++i) x_[i] = pos[i] + dev[i] * (p_.max_dev_m / nd);
                nd = p_.max_dev_m;
                o.flags |= kTransClamp;
            }
            o.dev_m = nd;
        }
        keep_biases();
        o.valid = true;
        for (int i = 0; i < 3; ++i) { o.pos[i] = x_[i]; o.vel[i] = x_[3 + i]; }
        if (p_.rotation) detail::mat_to_quat(R_, o.quat);
        else { std::memcpy(R_, Rc, sizeof(Rc)); std::memcpy(o.quat, q, sizeof(q)); normalize_q(o.quat); }
        body_rate(o.omega_b);
        return o;
    }

    // Pose para el render en t + h: [px,py,pz,qw,qx,qy,qz] (mismo formato que get_gl_pose).
    static void extrapolate(const Output& o, double h, float* pose7) {
        double R[9], dR[9], w[3] = {o.omega_b[0] * h, o.omega_b[1] * h, o.omega_b[2] * h}, q[4];
        detail::quat_to_mat(o.quat, R);
        detail::so3_exp(w, dR);
        detail::m3_mul(R, dR, R);
        detail::mat_to_quat(R, q);
        for (int i = 0; i < 3; ++i) pose7[i] = static_cast<float>(o.pos[i] + o.vel[i] * h);
        for (int i = 0; i < 4; ++i) pose7[3 + i] = static_cast<float>(q[i]);
    }

    // Diagnostico
    const double* accel_bias() const { return ba_; }
    const double* gyro_bias() const { return bg_; }
    uint64_t resets() const { return n_reset_; }
    uint64_t trans_jumps() const { return n_trans_jump_; }
    uint64_t rot_jumps() const { return n_rot_jump_; }
    uint64_t updates() const { return n_updates_; }

private:
    struct ImuS { double t; double f[3]; double w[3]; };
    static double deg2rad(double d) { return d * M_PI / 180.0; }
    static double rad2deg(double r) { return r * 180.0 / M_PI; }
    static void normalize_q(double* q) {
        double n = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
        if (n > 0) for (int i = 0; i < 4; ++i) q[i] /= n;
        if (q[0] < 0) for (int i = 0; i < 4; ++i) q[i] = -q[i];
    }
    void fill_raw(Output& o, const double* pos, const double* q) {
        for (int i = 0; i < 3; ++i) { o.pos[i] = pos[i]; o.vel[i] = 0; }
        std::memcpy(o.quat, q, 4 * sizeof(double));
        normalize_q(o.quat);
    }
    void body_rate(double* w_b) {
        double w[3] = {last_gyr_[0] - (p_.rotation ? bg_[0] : 0), last_gyr_[1] - (p_.rotation ? bg_[1] : 0),
                       last_gyr_[2] - (p_.rotation ? bg_[2] : 0)};
        detail::m3_vec(p_.r_bi, w, w_b);
    }
    // Mueve a work_ las IMU con marca <= t (en orden de llegada, como la referencia)
    void take_imu(double t) {
        std::lock_guard<std::mutex> lk(m_);
        size_t keep = 0;
        for (size_t i = 0; i < imu_.size(); ++i) {
            if (imu_[i].t <= t) work_.push_back(imu_[i]);
            else imu_[keep++] = imu_[i];
        }
        imu_.resize(keep);
    }
    void drop_until(double t) {
        size_t keep = 0;
        for (size_t i = 0; i < work_.size(); ++i)
            if (work_[i].t > t) work_[keep++] = work_[i];
        work_.resize(keep);
    }
    void reset_trans(const double* pos) {
        std::memset(x_, 0, sizeof(x_));
        for (int i = 0; i < 3; ++i) { x_[i] = pos[i]; x_[6 + i] = p_.use_bias ? ba_[i] : 0.0; }
        P_.zero();
        for (int i = 0; i < 3; ++i) {
            P_(i, i) = p_.sigma_pos * p_.sigma_pos;
            P_(3 + i, 3 + i) = p_.vel_init * p_.vel_init;
            if (p_.use_bias)
                for (int j = 0; j < 3; ++j) P_(6 + i, 6 + j) = Pba_[i * 3 + j];
        }
    }
    void reset_rot(const double* Rc) {
        std::memcpy(R_, Rc, sizeof(R_));
        Pr_.zero();
        double s = deg2rad(p_.sigma_rot_deg);
        for (int i = 0; i < 3; ++i) {
            Pr_(i, i) = s * s;
            for (int j = 0; j < 3; ++j) Pr_(3 + i, 3 + j) = Pbg_[i * 3 + j];
        }
    }
    void reset(double t, const double* pos, const double* Rc, uint64_t epoch) {
        reset_trans(pos);
        reset_rot(Rc);
        t_ = t;
        epoch_ = epoch;
        init_ = true;
        n_reset_++;
    }
    void keep_biases() {
        if (p_.use_bias) {
            for (int i = 0; i < 3; ++i) {
                ba_[i] = x_[6 + i];
                for (int j = 0; j < 3; ++j) Pba_[i * 3 + j] = P_(6 + i, 6 + j) + (i == j ? 1e-4 : 0.0);
            }
        }
        if (p_.rotation)
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j) Pbg_[i * 3 + j] = Pr_(3 + i, 3 + j) + (i == j ? 1e-6 : 0.0);
    }
    void propagate(double t1) {
        using namespace detail;
        const double t0 = t_;
        double pos[3] = {x_[0], x_[1], x_[2]}, vel[3] = {x_[3], x_[4], x_[5]}, ba[3] = {x_[6], x_[7], x_[8]};
        double A_p[9] = {0}, A_v[9] = {0}, F_tb[9] = {0};
        double tc = t0;
        size_t used = 0;
        size_t keep = 0;
        for (size_t s = 0; s < work_.size(); ++s) {
            const ImuS& m = work_[s];
            if (m.t > t1) { work_[keep++] = m; continue; }
            if (m.t <= t0) continue;
            double dt = m.t - tc;
            if (dt <= 0) continue;
            double Rw[9];
            if (p_.rotation) {
                double w[3] = {m.w[0] - bg_[0], m.w[1] - bg_[1], m.w[2] - bg_[2]}, wb[3], dR[9];
                m3_vec(p_.r_bi, w, wb);
                for (int k = 0; k < 3; ++k) wb[k] *= dt;
                so3_exp(wb, dR);
                m3_mul(R_, dR, R_);
                m3_mul(R_, p_.r_bi, Rw);
                for (int k = 0; k < 9; ++k) F_tb[k] -= dt * Rw[k];
            } else {
                m3_mul(R_, p_.r_bi, Rw);     // rotacion de Carina de la pose anterior (sin interpolar)
            }
            double f[3] = {m.f[0] - ba[0], m.f[1] - ba[1], m.f[2] - ba[2]}, a[3];
            m3_vec(Rw, f, a);
            a[1] -= p_.g;
            for (int k = 0; k < 3; ++k) {
                pos[k] += vel[k] * dt + 0.5 * a[k] * dt * dt;
                vel[k] += a[k] * dt;
            }
            for (int k = 0; k < 9; ++k) {
                A_p[k] += A_v[k] * dt - 0.5 * dt * dt * Rw[k];
                A_v[k] -= dt * Rw[k];
            }
            tc = m.t;
            last_gyr_[0] = m.w[0]; last_gyr_[1] = m.w[1]; last_gyr_[2] = m.w[2];
            ++used;
        }
        work_.resize(keep);
        double dt = t1 - tc;
        if (dt > 0) {
            for (int k = 0; k < 3; ++k) pos[k] += vel[k] * dt;
            for (int k = 0; k < 9; ++k) A_p[k] += A_v[k] * dt;
        }
        const double T = t1 - t0;
        // covarianza de traslacion: P = F P F^T + Q
        Mat<9> F;
        F.eye();
        for (int i = 0; i < 3; ++i) F(i, 3 + i) = T;
        if (p_.use_bias)
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j) { F(i, 6 + j) = A_p[i * 3 + j]; F(3 + i, 6 + j) = A_v[i * 3 + j]; }
        Mat<9> FP;
        mul(F, P_, FP);
        mul_bt(FP, F, P_);
        const double qa = p_.sigma_acc * p_.sigma_acc;
        for (int i = 0; i < 3; ++i) {
            P_(i, i) += qa * T * T * T / 3.0;
            P_(i, 3 + i) += qa * T * T / 2.0;
            P_(3 + i, i) += qa * T * T / 2.0;
            P_(3 + i, 3 + i) += qa * T;
            if (p_.use_bias) P_(6 + i, 6 + i) += p_.sigma_ba * p_.sigma_ba * T;
        }
        for (int k = 0; k < 3; ++k) { x_[k] = pos[k]; x_[3 + k] = vel[k]; }
        if (p_.rotation) {
            if (used > 200) orthonormalize(R_);
            Mat<6> Fr;
            Fr.eye();
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j) Fr(i, 3 + j) = F_tb[i * 3 + j];
            Mat<6> FPr;
            mul(Fr, Pr_, FPr);
            mul_bt(FPr, Fr, Pr_);
            for (int i = 0; i < 3; ++i) {
                Pr_(i, i) += p_.sigma_gyr * p_.sigma_gyr * T;
                Pr_(3 + i, 3 + i) += p_.sigma_bg * p_.sigma_bg * T;
            }
        }
        t_ = t1;
    }

    Params p_;
    std::mutex m_;
    std::vector<ImuS> imu_;      // compartido con el hilo IMU
    std::vector<ImuS> work_;     // solo hilo de pose
    bool init_ = false;
    double t_ = 0.0;
    uint64_t epoch_ = 0;
    double x_[9] = {0};
    detail::Mat<9> P_{};
    double ba_[3] = {0, 0, 0};
    double Pba_[9] = {0};
    double R_[9];
    double bg_[3] = {0, 0, 0};
    detail::Mat<6> Pr_{};
    double Pbg_[9] = {0};
    double last_gyr_[3] = {0, 0, 0};
    uint64_t n_reset_ = 0, n_trans_jump_ = 0, n_rot_jump_ = 0, n_updates_ = 0;
};

}  // namespace anda_sf
