// Pasa la IMU cruda de una toma (sensores_1.bin) por el filtro de la app nativa. Salida: pares double (t sensor s, sacudida).
#include "../../native/anda_linux_ar/src/vibration_filter.hpp"
#include <cstdint>
#include <cstdio>
#include <vector>
int main(int argc, char** argv) {
    if (argc != 3) return 2;
    FILE* in = std::fopen(argv[1], "rb"); FILE* out = std::fopen(argv[2], "wb");
    if (!in || !out) return 1;
    struct { char k; char pad[3]; uint32_t n; int64_t t, s; } h;  // cabecera de 24 bytes (research/anda_vio/stream.h)
    std::vector<char> b; anda_vibration::JerkLowpass f;
    while (std::fread(&h, 24, 1, in) == 1) {
        b.resize(h.n);
        if (h.n && std::fread(b.data(), 1, h.n, in) != h.n) break;
        if (h.k != 'I' || h.n < 48) continue;
        const double* v = reinterpret_cast<const double*>(b.data());  // giróscopo xyz, acelerómetro xyz
        const float a[3] = {float(v[3]), float(v[4]), float(v[5])};
        const double r[2] = {h.t * 1e-9, f.push(h.t * 1e-9, a)};
        std::fwrite(r, sizeof r, 1, out);
    }
    std::fclose(in); std::fclose(out);
}
