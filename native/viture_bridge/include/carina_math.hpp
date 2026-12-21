#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace anda_viture {

constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct QuatXYZW {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double w = 1.0;
};

struct EulerDeg {
    double yaw = 0.0;
    double pitch = 0.0;
    double roll = 0.0;
};

inline QuatXYZW normalize_quat(QuatXYZW q) {
    const double n = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (n <= 1e-12 || !std::isfinite(n)) {
        return {0.0, 0.0, 0.0, 1.0};
    }
    return {q.x / n, q.y / n, q.z / n, q.w / n};
}

// Convierte vector OpenGL (+X derecha, +Y arriba, +Z atras)
// a ROS REP-103 (+X adelante, +Y izquierda, +Z arriba).
// Matriz de cambio de base C = [[0,0,-1],[-1,0,0],[0,1,0]], det(C)=+1.
inline Vec3 gl_vec_to_ros(double gx, double gy, double gz) {
    return {-gz, -gx, gy};
}

// Convierte cuaternion Carina OpenGL [qw, qx, qy, qz] a ROS REP-103 [x, y, z, w]
// mediante transformacion de similitud R_ros = C * R_gl * C^T.
inline QuatXYZW gl_quat_wxyz_to_ros_xyzw(double qw, double qx, double qy, double qz) {
    return normalize_quat({-qz, -qx, qy, qw});
}

// Extrae angulos Euler ZYX (yaw, pitch, roll en grados) desde cuaternion ROS (xyzw).
// +yaw: giro cabeza a la izquierda; +pitch: mirar hacia abajo; +roll: inclinar oreja derecha abajo.
inline EulerDeg ros_quat_to_ypr_deg(QuatXYZW q) {
    q = normalize_quat(q);
    const double sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z);
    const double cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
    const double roll = std::atan2(sinr_cosp, cosr_cosp);

    const double sinp = std::clamp(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0);
    const double pitch = std::asin(sinp);

    const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    const double yaw = std::atan2(siny_cosp, cosy_cosp);

    return {yaw * kRadToDeg, pitch * kRadToDeg, roll * kRadToDeg};
}

inline double wrap_deg(double deg) {
    while (deg > 180.0) deg -= 360.0;
    while (deg <= -180.0) deg += 360.0;
    return deg;
}

// Estimador separado de rumbo de marcha a partir del desplazamiento horizontal XY en ROS.
// Nunca confunde el yaw instantaneo de la cabeza con la direccion de desplazamiento.
class WalkingHeadingEstimator {
public:
    explicit WalkingHeadingEstimator(double min_step_m = 0.12)
        : min_step_m_(min_step_m) {}

    void update(double ros_x, double ros_y, double mono_sec, bool valid_6dof) {
        if (!valid_6dof || !std::isfinite(ros_x) || !std::isfinite(ros_y)) {
            moving_ = false;
            return;
        }
        if (!has_anchor_) {
            anchor_x_ = ros_x;
            anchor_y_ = ros_y;
            anchor_t_ = mono_sec;
            has_anchor_ = true;
            moving_ = false;
            return;
        }
        const double dx = ros_x - anchor_x_;
        const double dy = ros_y - anchor_y_;
        const double dist = std::hypot(dx, dy);
        if (dist >= min_step_m_) {
            const double raw_deg = std::atan2(dy, dx) * kRadToDeg;
            if (!has_heading_) {
                heading_deg_ = raw_deg;
                has_heading_ = true;
            } else {
                const double diff = wrap_deg(raw_deg - heading_deg_);
                heading_deg_ = wrap_deg(heading_deg_ + 0.35 * diff);
            }
            const double dt = mono_sec - anchor_t_;
            speed_mps_ = (dt > 1e-3) ? (dist / dt) : 0.0;
            anchor_x_ = ros_x;
            anchor_y_ = ros_y;
            anchor_t_ = mono_sec;
            last_move_t_ = mono_sec;
            moving_ = true;
        } else if (has_heading_ && (mono_sec - last_move_t_) > 1.2) {
            moving_ = false;
            speed_mps_ = 0.0;
        }
    }

    bool has_heading() const { return has_heading_; }
    bool is_moving() const { return moving_; }
    double heading_deg() const { return heading_deg_; }
    double speed_mps() const { return speed_mps_; }

private:
    double min_step_m_ = 0.12;
    bool has_anchor_ = false;
    bool has_heading_ = false;
    bool moving_ = false;
    double anchor_x_ = 0.0;
    double anchor_y_ = 0.0;
    double anchor_t_ = 0.0;
    double last_move_t_ = 0.0;
    double heading_deg_ = 0.0;
    double speed_mps_ = 0.0;
};

}  // namespace anda_viture
