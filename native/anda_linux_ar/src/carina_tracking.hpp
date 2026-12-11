#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <utility>

namespace carina_tracking {

using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

constexpr uint64_t max_pose_age_ns = 150'000'000;
constexpr uint64_t max_stereo_age_ns = 300'000'000;

inline bool fresh(uint64_t now, uint64_t arrival, uint64_t max_age) {
    return arrival != 0 && arrival <= now && now - arrival <= max_age;
}

// Use the host clock for delivery health. Carina may change the stereo
// timestamp offset when the first IMU arrives, even while frames keep flowing.
struct SensorArrival {
    uint64_t imu_ns = 0;
    uint64_t stereo_ns = 0;

    bool live(uint64_t now) const {
        return fresh(now, imu_ns, max_pose_age_ns) && fresh(now, stereo_ns, max_stereo_age_ns);
    }
};

struct Divergence {
    const char* reason;
    float step_m;
    double speed_mps;
    double speed_increase;
    double mean_accel_deviation;
};

class DivergenceGuard {
public:
    Divergence update(double t, const float pose[7], double accel_deviation, double gyro) {
        float step = 0.0f;
        if (!poses_.empty() && t - poses_.back().t <= 0.25) {
            const auto& prev = poses_.back();
            float dx = pose[0] - prev.x;
            float dy = pose[1] - prev.y;
            float dz = pose[2] - prev.z;
            step = std::sqrt(dx * dx + dy * dy + dz * dz);
        }
        poses_.push_back({t, pose[0], pose[1], pose[2], accel_deviation});
        while (poses_.size() > 2 && t - poses_.front().t > 0.28) poses_.pop_front();

        const auto& oldest = poses_.front();
        const double dt = t - oldest.t;
        double speed = 0.0;
        if (dt >= 0.14) {
            const double dx = static_cast<double>(pose[0]) - oldest.x;
            const double dy = static_cast<double>(pose[1]) - oldest.y;
            const double dz = static_cast<double>(pose[2]) - oldest.z;
            speed = std::sqrt(dx * dx + dy * dy + dz * dz) / dt;
        }
        double mean_accel_deviation = 0.0;
        for (const auto& p : poses_) mean_accel_deviation += p.accel_deviation;
        mean_accel_deviation /= static_cast<double>(poses_.size());

        speeds_.push_back({t, speed});
        while (speeds_.size() > 2 && t - speeds_.front().first > 0.85) speeds_.pop_front();
        const double increase = t - speeds_.front().first >= 0.55 ? speed - speeds_.front().second : 0.0;
        update_bucket(speed_bucket_, speed > 1.75);
        update_bucket(ramp_bucket_, speed > 1.35 && increase >= 0.65 && gyro < 1.0 &&
                                        mean_accel_deviation < 1.3);

        const char* reason = nullptr;
        if (step > 0.14f) reason = "jump";
        else if (speed_bucket_ >= 6) reason = "speed";
        else if (ramp_bucket_ >= 6) reason = "ramp";
        return {reason, step, speed, increase, mean_accel_deviation};
    }

    void clear() {
        poses_.clear();
        speeds_.clear();
        speed_bucket_ = ramp_bucket_ = 0;
    }

private:
    struct Sample { double t; float x, y, z; double accel_deviation; };

    static void update_bucket(int& bucket, bool exceeded) {
        if (exceeded && bucket < 20) ++bucket;
        if (!exceeded && bucket > 0) --bucket;
    }

    std::deque<Sample> poses_;
    std::deque<std::pair<double, double>> speeds_;
    int speed_bucket_ = 0;
    int ramp_bucket_ = 0;
};

class DivergenceHold {
public:
    bool active() const { return active_; }

    // Continue evaluating unfiltered poses in the dark. A new violation,
    // invalid pose, or transport gap restarts the stability interval.
    void update(Clock::time_point now, bool divergence, bool usable) {
        if (!active_ && divergence) {
            active_ = true;
            started_ = now;
        }
        if (!active_) return;
        if (!usable || divergence) {
            qualifying_ = false;
        } else if (!qualifying_ || now - last_qualified_ > 150ms) {
            qualifying_ = true;
            qualified_since_ = now;
        } else if (now - qualified_since_ >= 450ms) {
            clear();
        }
        last_qualified_ = now;
    }

    bool needs_reset(Clock::time_point now, bool sensors_live) const {
        return active_ && (!sensors_live || now - started_ >= 2s);
    }

    void clear() { active_ = qualifying_ = false; }

private:
    Clock::time_point started_{}, qualified_since_{}, last_qualified_{};
    bool active_ = false;
    bool qualifying_ = false;
};

inline bool acquiring(Clock::duration elapsed, bool acquired, bool sensors_live) {
    return !acquired && (elapsed < 3500ms || (sensors_live && elapsed < 12s));
}

inline bool first_loss_needs_reset(Clock::duration lost, bool sensors_live) {
    return lost >= (sensors_live ? 5s : 1s);
}


// Quietud de la cabeza a partir de la IMU (ventana de 1 s). En el UNO Q, Carina solo se
// reinicializa con la cabeza quieta: los reinicios L1/L2 mientras la persona camina no
// recuperan (S1/S2 2026-12-11) y alargan la recuperacion. Umbrales validados offline en
// S1-S3: separa marcha de reposo sin falsos positivos durante la marcha.
class Stillness {
public:
    static constexpr double window_s = 1.0;
    static constexpr double max_acc_std = 0.25;   // m/s^2, desviacion de |a|
    static constexpr double max_gyro = 0.35;      // rad/s, maximo del rms por vuelta

    // Devuelve cuantos segundos lleva quieta (0 si no lo esta).
    double update(double t, double acc_mag, double gyro) {
        win_.push_back({t, acc_mag, gyro});
        while (!win_.empty() && t - win_.front().t > window_s) win_.pop_front();
        bool still = false;
        if (win_.size() >= 10 && t - win_.front().t >= 0.9 * window_s) {
            double m = 0.0, g = 0.0;
            for (const auto& w : win_) { m += w.a; g = std::max(g, w.g); }
            m /= static_cast<double>(win_.size());
            double v = 0.0;
            for (const auto& w : win_) v += (w.a - m) * (w.a - m);
            v /= static_cast<double>(win_.size());
            still = std::sqrt(v) < max_acc_std && g < max_gyro;
        }
        if (!still) { since_ = -1.0; return 0.0; }
        if (since_ < 0.0) since_ = t;
        return t - since_;
    }

private:
    struct S { double t, a, g; };
    std::deque<S> win_;
    double since_ = -1.0;
};

// Politica de recuperacion con los sensores vivos: no reiniciar con la cabeza en movimiento.
// Con quietud sostenida: L1 a los min_lost_s; si sigue perdido, L2 tras l2_after_l1_s.
constexpr double still_needed_s = 0.8;

// Oclusion/ceguera: min(grad L, grad R) < 4.5 en 2 cuadros seguidos. En seguimiento normal
// S1-S3 el p0.1 fue 5.9-8.8; con la mano encima 2-3. Se mantiene 0.5 s tras el ultimo cuadro.
constexpr float low_texture_grad = 4.5f;
constexpr uint64_t low_texture_hold_ns = 500'000'000;

}  // namespace carina_tracking
