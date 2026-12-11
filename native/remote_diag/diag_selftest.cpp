// Emisor de prueba: usa anda_remote_diag.hpp tal cual lo usa el binario de la placa, con datos sinteticos
// (pose con una perdida de seguimiento, JPEG falso, estereo, IMU).  Sirve para verificar el protocolo contra
// tools/remote_diag sin gafas ni placa.   Uso: diag_selftest PUERTO SEGUNDOS [jpeg.jpg]
#include "../viture_bridge/include/anda_remote_diag.hpp"
#include <cmath>
#include <fstream>
using namespace anda_diag;
int main(int argc, char** argv) {
    Options o;
    o.port = argc > 1 ? std::atoi(argv[1]) : 50060;
    const double secs = argc > 2 ? std::atof(argv[2]) : 20;
    o.allowed = S_ALL;
    o.label = "selftest";
    o.preroll_mb = 8;
    o.burst_s = 1.0;
    std::vector<uint8_t> jpg;
    if (argc > 3) { std::ifstream f(argv[3], std::ios::binary); jpg.assign(std::istreambuf_iterator<char>(f), {}); }
    Streamer d;
    std::atomic<int> fusion{0};
    d.perf_extra = [] { return std::string("\"pose_ok\":1"); };
    d.on_command = [&](const std::string& c, double v) { if (c == "spatial_fusion") fusion = (int)v; };
    if (!d.start(o)) return 2;
    const int W = 640, H = 400;
    std::vector<char> L(W * H), R(W * H);
    uint64_t t0 = mono_ns(), n = 0;
    uint64_t stereo_n = 0;
    while ((mono_ns() - t0) * 1e-9 < secs) {
        uint64_t ns = mono_ns();
        double t = (ns - t0) * 1e-9;
        bool lost = (t > 6.0 && t < 7.5);
        PoseRec p{};
        p.t_done_ns = ns; p.t_req_ns = ns - 800000;
        p.rc = 0; p.status = lost ? 1 : 0; p.gen = 1;
        p.raw[0] = 0.5f * std::sin(t); p.raw[1] = 0; p.raw[2] = -0.3f * t; p.raw[3] = 1;
        for (int k = 0; k < 7; ++k) { p.fused[k] = p.raw[k]; p.rel[k] = p.raw[k]; p.render_rel[k] = p.raw[k]; p.pred[k] = p.raw[k]; }
        p.fused[0] += 0.002f;
        p.fus_mode = 1; p.fus_valid = !lost; p.dev_mm = 2.f; p.speed_mps = 0.9f; p.lines_visible = !lost;
        p.imu_count = n * 17; p.stereo_count = stereo_n;
        d.note_tracking(!lost, ns, "selftest");
        d.push_pose(p, ns);
        for (int i = 0; i < 17; ++i) { float v[6] = {0, 0, 9.8f, 0.1f, 0, 0}; d.push_imu(ns + i * 50000, t, v); }
        if (n % 3 == 0) {  // 20 Hz estereo
            for (int i = 0; i < W * H; ++i) { L[i] = (char)((i + n) & 255); R[i] = (char)((i * 3 + n) & 255); }
            ++stereo_n;
            d.push_stereo(ns, t, W, H, L.data(), R.data());
        }
        if (n % 4 == 0 && !jpg.empty()) d.push_rgb(ns, 1280, 720, (uint32_t)n, ns, jpg.data(), jpg.size());
        if (n % 6 == 0) {
            char sc[256];
            std::snprintf(sc, sizeof(sc), "{\"gen\":%llu,\"lines\":[[[0,0,-1],[1,0,-1]]],\"quads\":[],\"hfov\":44.5,\"eye_height\":2.15}", (unsigned long long)n);
            d.push_scene(ns, sc);
        }
        ++n;
        std::this_thread::sleep_for(std::chrono::milliseconds(16));
    }
    d.stop();
    std::printf("selftest listo: %llu poses, fusion=%d\n", (unsigned long long)n, fusion.load());
    return 0;
}
