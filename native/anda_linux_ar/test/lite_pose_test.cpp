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
    source.pose(out, status, 0);
    if (source.epoch() == 0)
      break;
    usleep(5000);
  }
  source.pose(out, status, 0);
  source.stop();
}

int main(int argc, char **argv) {
  const std::string dir = argc > 1 ? argv[1] : "/tmp";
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
