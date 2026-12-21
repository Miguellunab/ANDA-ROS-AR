// Sacudida (jerk) del acelerómetro sin la vibración del altavoz de las gafas.
//
// El metrónomo suena por las propias gafas y hace vibrar el acelerómetro en la nota que suena (Madera: 392 Hz). La marcha y
// el acomodo de las gafas con la mano viven por debajo de ~40 Hz. Butterworth de 2.º orden a 40 Hz: deja el tono en ~1/100 y
// retrasa ~6 ms. Solo se usa para medir la sacudida; el motor, la fusión y las grabaciones reciben siempre la IMU cruda.
#pragma once

#include <cmath>

namespace anda_vibration {

constexpr double kSampleHz = 1000.0;  // IMU de las VITURE: 1 muestra por ms en el reloj del sensor
constexpr double kCutoffHz = 40.0;
constexpr double kMaxGapS = 0.020;    // hueco mayor (o reloj hacia atrás): se empieza de nuevo, sin inventar una sacudida

class JerkLowpass {
public:
    JerkLowpass() {
        const double w = 2.0 * 3.14159265358979323846 * kCutoffHz / kSampleHz;
        const double alpha = std::sin(w) / std::sqrt(2.0), c = std::cos(w), a0 = 1.0 + alpha;
        b0_ = (1.0 - c) / 2.0 / a0;
        a1_ = -2.0 * c / a0;
        a2_ = (1.0 - alpha) / a0;
    }

    // ts_s: reloj del sensor (el de llegada tiene ráfagas y falsea la derivada). Devuelve m/s³; 0 si aún no hay anterior.
    double push(double ts_s, const float* acc) {
        const double dt = ts_s - prev_ts_;
        const bool restart = !primed_ || !(dt > 0.0) || dt > kMaxGapS;
        prev_ts_ = ts_s;
        primed_ = true;
        double sum = 0.0;
        for (int k = 0; k < 3; ++k) {
            const double x = acc[k];
            if (restart) {  // régimen permanente en x: sin transitorio de arranque
                s1_[k] = x * (1.0 - b0_);
                s2_[k] = x * (b0_ - a2_);
                prev_[k] = x;
                continue;
            }
            const double y = b0_ * x + s1_[k];
            s1_[k] = 2.0 * b0_ * x - a1_ * y + s2_[k];
            s2_[k] = b0_ * x - a2_ * y;
            sum += (y - prev_[k]) * (y - prev_[k]);
            prev_[k] = y;
        }
        return restart ? 0.0 : std::sqrt(sum) / dt;
    }

private:
    double b0_, a1_, a2_;
    double s1_[3] = {}, s2_[3] = {}, prev_[3] = {};
    double prev_ts_ = 0.0;
    bool primed_ = false;
};

}  // namespace anda_vibration
