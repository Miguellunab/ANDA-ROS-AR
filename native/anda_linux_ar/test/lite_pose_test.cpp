// Comprueba lite_pose.hpp con un motor falso: conversión de ejes (motor Z arriba / IMU -> OpenGL / cabeza) y que sin
// pose válida el estado sea 1 (pantalla negra). No necesita gafas ni SDK.
//   c++ -std=c++17 -pthread lite_pose_test.cpp -o /tmp/lite_pose_test && /tmp/lite_pose_test /tmp
#include <cassert>
#include <cstdlib>
#include <fstream>

#include "../src/lite_pose.hpp"

static void rotate(const float q[4], const double v[3], double out[3]) {
  const double w = q[0], x = q[1], y = q[2], z = q[3];
  const double R[3][3] = {{1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)},
                          {2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)},
                          {2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)}};
  for (int i = 0; i < 3; i++)
    out[i] = R[i][0] * v[0] + R[i][1] * v[1] + R[i][2] * v[2];
}

static bool near(const double a[3], double x, double y, double z) {
  return std::abs(a[0] - x) < 1e-5 && std::abs(a[1] - y) < 1e-5 && std::abs(a[2] - z) < 1e-5;
}

static void run(const std::string &dir, const char *quat, int valid, float out[7], int &status) {
  const std::string engine = dir + "/fake_engine.sh";
  std::ofstream(engine) << "#!/bin/sh\nprintf '{\"k\":\"p\",\"t\":1,\"p\":[1,2,3],\"q\":[" << quat
                        << "],\"s\":\"TRACKING\",\"valid\":" << valid << ",\"e\":0}\\n'\ncat >/dev/null\n";
  assert(std::system(("chmod +x " + engine).c_str()) == 0);
  anda_lite::PoseSource source;
  std::string error;
  assert(source.start(engine, "unused", "", error));
  for (int i = 0; i < 200; i++) {
    if (source.sample(out, status, nullptr, 0) == 0)
      break;
    usleep(5000);
  }
  float pred[7] = {};
  assert(source.sample(out, status, pred, 0) == 0);
  if (!status)
    assert(std::memcmp(out, pred, sizeof pred) == 0);
  float imu[6] = {};
  source.imu(imu, .25);
  int stale = 0;
  source.sample(out, stale, nullptr, 0);
  assert(stale == 1);
  source.stop();
}

// Dos lotes completos y uno parcial al cerrar. No se decima ni se altera el reloj del sensor.
static void batch_test() {
  FILE *f = std::tmpfile();
  assert(f);
  {
    VitureStream stream(fileno(f), 12.5, 1, 1, false, 5);
    for (int i = 0; i < 13; ++i) {
      float v[6] = {0, 0, 0, float(i), 0, 0};
      stream.imu(v, i * .001);
    }
    stream.close();
    assert(stream.ok() && !stream.imu_dropped);
  }
  std::rewind(f);
  for (int i = 0; i < 13; ++i) {
    Header h;
    double data[6];
    assert(std::fread(&h, sizeof h, 1, f) == 1 && h.type == 'I' && h.len == sizeof data);
    assert(std::abs(h.t_ns - i * 1000000LL) <= 1);
    assert(std::fread(data, sizeof data, 1, f) == 1 && data[0] == i);
  }
  assert(std::fgetc(f) == EOF);
  std::fclose(f);
}

// El registro del motor se escribe en su propio hilo (no en el lector de poses) y llega completo al cerrar; los
// argumentos extra llegan al motor.
static void log_and_args_test(const std::string &dir) {
  const std::string engine = dir + "/fake_engine_log.sh", log = dir + "/fake_motor.jsonl", argf = dir + "/fake_args.txt";
  std::ofstream(engine) << "#!/bin/sh\necho \"$@\" > " << argf
                        << "\ni=0; while [ $i -lt 500 ]; do printf '{\"k\":\"p\",\"t\":%d,\"p\":[0,0,0],\"q\":[1,0,0,0],"
                           "\"s\":\"TRACKING\",\"valid\":1,\"e\":0}\\n' $i; i=$((i+1)); done\ncat >/dev/null\n";
  assert(std::system(("chmod +x " + engine).c_str()) == 0);
  anda_lite::PoseSource source;
  std::string error;
  assert(source.start(engine, "cfg", log, error, true, 1, {"smooth_rot_ms=60"}));
  float out[7];
  int status = 1;
  for (int i = 0; i < 400 && source.sample(out, status, nullptr, 0) != 0; i++)
    usleep(5000);
  usleep(200000);
  source.stop();
  std::ifstream in(log);
  int lines = 0;
  for (std::string l; std::getline(in, l);)
    lines += l.rfind("{\"k\":\"p\"", 0) == 0;
  assert(lines == 500 && source.log_dropped() == 0);
  std::ifstream a(argf);
  std::string args;
  std::getline(a, args);
  assert(args.find("lite_noise=5 smooth_rot_ms=60") != std::string::npos);
}

int main(int argc, char **argv) {
  batch_test();
  const std::string dir = argc > 1 ? argv[1] : "/tmp";
  log_and_args_test(dir);
  const double forward[3] = {0, 0, -1}, up[3] = {0, 1, 0}, right[3] = {1, 0, 0};
  float p[7] = {};
  int status = 9;
  double v[3];

  // IMU alineada con el mundo: +X IMU es la izquierda de la cabeza, +Z arriba y -Y el frente.
  run(dir, "1,0,0,0", 1, p, status);
  assert(status == 0);
  assert(p[0] == 1 && p[1] == 3 && p[2] == -2); // (x, y, z) Z arriba -> (x, z, -y)
  rotate(p + 3, up, v), assert(near(v, 0, 1, 0));
  rotate(p + 3, forward, v), assert(near(v, 0, 0, 1)); // -Y del motor es +Z en OpenGL
  rotate(p + 3, right, v), assert(near(v, -1, 0, 0));

  // Girar 90° a la izquierda alrededor de la vertical debe girar 90° alrededor de +Y en OpenGL.
  run(dir, "0.7071067811865476,0,0,0.7071067811865476", 1, p, status);
  rotate(p + 3, forward, v), assert(near(v, 1, 0, 0));
  rotate(p + 3, up, v), assert(near(v, 0, 1, 0));

  run(dir, "1,0,0,0", 0, p, status);
  assert(status == 1); // sin seguimiento: nada que dibujar
  std::puts("lite_pose_test OK");
}
