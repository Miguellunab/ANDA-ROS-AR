// anda_viture: RAW de las VITURE -> stream.h por stdout.
//   anda_viture --sdk /ruta/libglasses.so --pid 0x.... [--cache DIR] [--dof 1] [--seconds N] | anda_engine cfg ...
//   anda_viture --sdk ... --pid ... > sesion.stream      grabar
//   anda_viture --replay sesion.stream | anda_engine ... reproducir al ritmo original (sin decodificar PNG)
// Carga libglasses.so con dlopen: compila sin el SDK. Firmas tomadas de anda_ar_linux.cpp (unoq-v036).
// OJO: falta comprobar en la placa si el SDK sigue ejecutando Carina (hilo MsckfVio) aunque solo se pidan RAW.
#include <dlfcn.h>
#include <fcntl.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <string>

#include "viture_stream.h"

static std::atomic<bool> quit_requested{false};
static VitureStream *out;
static void on_signal(int) { quit_requested = true; }
static void state_cb(int id, int value) { fprintf(stderr, "[state] id=%d val=%d\n", id, value); }
static void imu_cb(float *imu, double ts) {
  if (imu && !quit_requested)
    out->imu(imu, ts);
}
static void stereo_cb(char *l0, char *r0, char *, char *, double ts, int w, int h) {
  if (!quit_requested)
    out->stereo(l0, r0, ts, w, h);
}

static int replay(const char *path) {
  FILE *f = fopen(path, "rb");
  if (!f) {
    perror(path);
    return 1;
  }
  Header h;
  std::vector<uint8_t> data;
  int64_t first = 0, wall = 0;
  while (!quit_requested && fread(&h, sizeof h, 1, f) == 1) {
    if (h.len > (64u << 20))
      return 1;
    data.resize(h.len);
    if (h.len && fread(data.data(), 1, h.len, f) != h.len)
      break;
    if (!wall)
      first = h.sent_ns, wall = clock_ns();
    // Ritmo del reloj del sensor relativo al primer paquete, con las imágenes 15 ms después (exposición + transporte).
    static int64_t t0 = h.t_ns;
    const int64_t due = wall + (h.t_ns - t0) + (h.type == 'F' ? 15000000 : 0);
    if (due > clock_ns()) {
      const timespec ts{due / 1000000000, due % 1000000000};
      clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr);
    }
    h.sent_ns = clock_ns();
    if (fwrite(&h, sizeof h, 1, stdout) != 1 || (h.len && fwrite(data.data(), 1, h.len, stdout) != h.len) || fflush(stdout))
      break;
  }
  fclose(f);
  return 0;
}

int main(int argc, char **argv) {
  std::string sdk = "libglasses.so", cache = "/tmp/anda-viture";
  int pid = 0, dof = 1, log_level = -1;
  double seconds = 0, fps = 20, acc_scale = 1, gyro_scale = 1;
  bool gyro_first = false;
  signal(SIGINT, on_signal), signal(SIGTERM, on_signal), signal(SIGPIPE, SIG_IGN);
  for (int i = 1; i + 1 < argc; i += 2) {
    const std::string k = argv[i], v = argv[i + 1];
    if (k == "--replay")
      return replay(v.c_str());
    else if (k == "--sdk")
      sdk = v;
    else if (k == "--pid")
      pid = std::strtol(v.c_str(), nullptr, 0);
    else if (k == "--cache")
      cache = v;
    else if (k == "--dof")
      dof = std::stoi(v);
    else if (k == "--log-level")
      log_level = std::stoi(v);
    else if (k == "--seconds")
      seconds = std::stod(v);
    else if (k == "--max-fps")
      fps = std::stod(v);
    else if (k == "--acc-scale")
      acc_scale = std::stod(v);
    else if (k == "--gyro-scale")
      gyro_scale = std::stod(v);
    else if (k == "--gyro-first")
      gyro_first = std::stoi(v) != 0;
    else
      pid = 0, i = argc;
  }
  if (!pid) {
    fprintf(stderr, "usage: anda_viture --sdk libglasses.so --pid 0xNNNN [--log-level 0..3 --cache DIR --dof 1 --seconds N --max-fps 20 --acc-scale 1 --gyro-scale 1 --gyro-first 0]\n"
                    "       anda_viture --replay sesion.stream\n");
    return 2;
  }
  if (isatty(1)) {
    fprintf(stderr, "stdout es binario: redirígelo\n");
    return 2;
  }
  void *lib = dlopen(sdk.c_str(), RTLD_NOW | RTLD_GLOBAL);
  if (!lib) {
    fprintf(stderr, "%s\n", dlerror());
    return 1;
  }
#define SDK(ret, name, ...)                                                                                                        \
  const auto name = reinterpret_cast<ret (*)(__VA_ARGS__)>(dlsym(lib, "xr_device_provider_" #name));                                \
  if (!name) {                                                                                                                     \
    fprintf(stderr, "falta xr_device_provider_" #name "\n");                                                                       \
    return 1;                                                                                                                      \
  }
  if (log_level >= 0)
    if (const auto set_log = reinterpret_cast<void (*)(int)>(dlsym(lib, "xr_device_provider_set_log_level")))
      set_log(log_level); // 0 nada, 1 errores, 2 info, 3 depuración
  SDK(void *, create, int)
  SDK(int, initialize, void *, const char *, const char *)
  SDK(int, set_dof_type_carina, void *, int)
  SDK(int, register_state_callback, void *, void (*)(int, int))
  SDK(int, register_callbacks_carina, void *, void *, void *, void (*)(float *, double),
      void (*)(char *, char *, char *, char *, double, int, int))
  SDK(int, start, void *)
  SDK(int, stop, void *)
  SDK(int, shutdown, void *)
  SDK(int, destroy, void *)

  // Los mensajes que el SDK escriba en stdout no deben mezclarse con el binario: stdout pasa a ser stderr.
  const int data_fd = dup(1);
  dup2(2, 1);
  VitureStream stream(data_fd, fps, acc_scale, gyro_scale, gyro_first);
  out = &stream;
  void *h = create(pid);
  if (!h) {
    fprintf(stderr, "no se pudo crear el proveedor\n");
    return 1;
  }
  set_dof_type_carina(h, dof);
  int rc = initialize(h, nullptr, cache.c_str());
  if (rc == 0) {
    register_state_callback(h, state_cb);
    register_callbacks_carina(h, nullptr, nullptr, imu_cb, stereo_cb);
    rc = start(h);
  }
  const int64_t t0 = clock_ns();
  while (rc == 0 && !quit_requested && stream.ok() && (seconds <= 0 || (clock_ns() - t0) * 1e-9 < seconds))
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  quit_requested = true;
  stop(h), shutdown(h), destroy(h);
  stream.close();
  fprintf(stderr, "rc=%d imu=%ld (perdidas %ld) estereo=%ld (descartadas %ld, fuera de reloj %ld)\n", rc, stream.imu_count,
          stream.imu_dropped, stream.frame_count, stream.frames_dropped, stream.frames_off_clock);
  return rc ? 1 : 0;
}
