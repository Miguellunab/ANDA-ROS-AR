// Filtro de vibración del altavoz en la sacudida del acelerómetro.
//   c++ -std=c++17 vibration_filter_test.cpp -o /tmp/vibration_filter_test && /tmp/vibration_filter_test
#undef NDEBUG
#include "../src/vibration_filter.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>

using anda_vibration::JerkLowpass;

// Sacudida máxima de un seno de amplitud `amp` (m/s²) y `hz`, sobre la gravedad, pasado el arranque.
static double peak(double hz, double amp) {
    JerkLowpass f;
    double m = 0.0;
    for (int i = 0; i < 2000; ++i) {
        const double t = 100.0 + i * 1e-3;
        const float a[3] = {0.0f, 9.72f, static_cast<float>(amp * std::sin(2.0 * M_PI * hz * i * 1e-3))};
        const double j = f.push(t, a);
        if (i > 200) m = std::max(m, j);
    }
    return m;
}

int main() {
    // El tono del metrónomo (392 Hz) se queda en <2 % de su sacudida cruda; la marcha (2 y 8 Hz) pasa entera.
    const double raw392 = 2.0 * std::sin(M_PI * 392.0 * 1e-3) * 1000.0;  // |x[n]-x[n-1]|/1 ms, amplitud 1
    assert(peak(392.0, 1.0) < 0.02 * raw392);
    for (double hz : {2.0, 8.0}) assert(std::fabs(peak(hz, 1.0) / (2.0 * M_PI * hz) - 1.0) < 0.02);

    // Gravedad constante: ni el arranque ni un hueco ni un reloj hacia atrás inventan una sacudida.
    JerkLowpass f;
    const float g[3] = {0.3f, 9.6f, 1.2f}, other[3] = {5.0f, 2.0f, -7.0f};
    for (int i = 0; i < 50; ++i) assert(f.push(1.0 + i * 1e-3, g) < 1e-6);
    assert(f.push(2.0, other) == 0.0);
    assert(f.push(1.5, g) == 0.0);
    assert(f.push(1.5, other) == 0.0);

    // Un golpe de verdad (escalón de 20 m/s²) sí se ve.
    JerkLowpass h;
    double m = 0.0;
    for (int i = 0; i < 100; ++i) {
        const float a[3] = {i < 50 ? 0.0f : 20.0f, 9.72f, 0.0f};
        m = std::max(m, h.push(3.0 + i * 1e-3, a));
    }
    assert(m > 1000.0);
    std::puts("vibration_filter_test OK");
}
