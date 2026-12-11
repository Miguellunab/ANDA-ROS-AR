// Replay de la fusion espacial C++ sobre una secuencia de eventos exportada por tools/spatial_fusion/sf_parity.py.
// Sirve para (1) comprobar la paridad con la referencia Python y (2) medir el coste por muestra IMU y por pose,
// tambien en la UNO Q (sin gafas: solo CPU).
//
// Entrada (little-endian): registros de 1 byte de tipo + carga
//   'I': double t, float acc[3], float gyr[3]
//   'P': double t, float pose[7] (px,py,pz,qw,qx,qy,qz), int32 status, uint64 epoch
// Salida: por cada 'P', 1 registro: int32 valid, int32 flags, double pos[3], vel[3], quat[4], omega[3]
// Uso: sf_replay entrada.bin salida.bin [perfil] [repeticiones]
#include "anda_spatial_fusion.hpp"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#pragma pack(push, 1)
struct EvImu { double t; float acc[3]; float gyr[3]; };
struct EvPose { double t; float pose[7]; int32_t status; uint64_t epoch; };
struct OutRec { int32_t valid, flags; double pos[3], vel[3], quat[4], omega[3]; };
#pragma pack(pop)

int main(int argc, char** argv) {
    if (argc < 3) {
        std::fprintf(stderr, "uso: %s entrada.bin salida.bin [conservador|medio|firme|solo_traslacion] [reps]\n", argv[0]);
        return 2;
    }
    const char* prof = argc > 3 ? argv[3] : "medio";
    int reps = argc > 4 ? std::atoi(argv[4]) : 1;
    FILE* f = std::fopen(argv[1], "rb");
    if (!f) { std::perror("entrada"); return 1; }
    std::vector<char> types;
    std::vector<EvImu> imus;
    std::vector<EvPose> poses;
    int c;
    while ((c = std::fgetc(f)) != EOF) {
        if (c == 'I') { EvImu e; if (std::fread(&e, sizeof(e), 1, f) != 1) break; imus.push_back(e); types.push_back('I'); }
        else if (c == 'P') { EvPose e; if (std::fread(&e, sizeof(e), 1, f) != 1) break; poses.push_back(e); types.push_back('P'); }
        else { std::fprintf(stderr, "tipo desconocido %d\n", c); return 1; }
    }
    std::fclose(f);
    std::vector<OutRec> out(poses.size());
    double best_ns_pose = 1e18, best_ns_imu = 1e18;
    for (int r = 0; r < reps; ++r) {
        anda_sf::Params p = std::strcmp(prof, "solo_traslacion") == 0 ? anda_sf::Params() : anda_sf::Params::profile(prof);
        if (std::strcmp(prof, "solo_traslacion") == 0) p.rotation = false;
        anda_sf::Fusion fu(p);
        size_t ii = 0, pi = 0;
        double ns_pose = 0, ns_imu = 0;
        for (char t : types) {
            if (t == 'I') {
                const EvImu& e = imus[ii++];
                auto a = std::chrono::steady_clock::now();
                fu.push_imu(e.t, e.acc, e.gyr);
                ns_imu += std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - a).count();
            } else {
                const EvPose& e = poses[pi];
                auto a = std::chrono::steady_clock::now();
                anda_sf::Output o = fu.update(e.t, e.pose, e.pose + 3, e.status, e.epoch);
                ns_pose += std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - a).count();
                OutRec& w = out[pi++];
                w.valid = o.valid; w.flags = o.flags;
                for (int k = 0; k < 3; ++k) { w.pos[k] = o.pos[k]; w.vel[k] = o.vel[k]; w.omega[k] = o.omega_b[k]; }
                for (int k = 0; k < 4; ++k) w.quat[k] = o.quat[k];
            }
        }
        best_ns_pose = std::min(best_ns_pose, ns_pose / std::max<size_t>(1, poses.size()));
        best_ns_imu = std::min(best_ns_imu, ns_imu / std::max<size_t>(1, imus.size()));
    }
    FILE* g = std::fopen(argv[2], "wb");
    std::fwrite(out.data(), sizeof(OutRec), out.size(), g);
    std::fclose(g);
    // update() incluye la integracion de las ~16 IMU de su intervalo; push_imu() solo copia la muestra.
    std::printf("{\"poses\":%zu,\"imu\":%zu,\"us_per_pose\":%.3f,\"ns_per_imu_push\":%.1f,\"cpu_frac_60hz_1khz\":%.6f}\n",
                poses.size(), imus.size(), best_ns_pose / 1000.0, best_ns_imu,
                (best_ns_pose * 60.0 + best_ns_imu * 1000.0) * 1e-9);
    return 0;
}
