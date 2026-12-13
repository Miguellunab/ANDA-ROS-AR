// libglasses falsa para probar anda_viture sin gafas: 1 kHz de IMU y 20 Hz de estéreo 640x480.
#include <atomic>
#include <chrono>
#include <thread>
#include <vector>
static void (*imu_fn)(float *, double);
static void (*cam_fn)(char *, char *, char *, char *, double, int, int);
static std::atomic<bool> on{false};
static std::thread th;
extern "C" {
void *xr_device_provider_create(int) { return (void *)1; }
int xr_device_provider_initialize(void *, const char *, const char *) { return 0; }
int xr_device_provider_set_dof_type_carina(void *, int) { return 0; }
int xr_device_provider_register_state_callback(void *, void (*)(int, int)) { return 0; }
int xr_device_provider_register_callbacks_carina(void *, void *, void *, void (*i)(float *, double),
                                                 void (*c)(char *, char *, char *, char *, double, int, int)) {
  imu_fn = i, cam_fn = c;
  return 0;
}
int xr_device_provider_start(void *) {
  on = true;
  th = std::thread([] {
    std::vector<char> img(640 * 480, 100);
    float imu[6] = {0, 0, 9.81f, 0, 0, 0};
    auto next = std::chrono::steady_clock::now();
    for (long n = 0; on; n++) {
      const double ts = 100 + n * 1e-3;
      imu_fn(imu, ts);
      if (n % 50 == 0)
        cam_fn(img.data(), img.data(), nullptr, nullptr, ts, 640, 480);
      std::this_thread::sleep_until(next += std::chrono::milliseconds(1));
    }
  });
  return 0;
}
int xr_device_provider_stop(void *) {
  on = false;
  if (th.joinable())
    th.join();
  return 0;
}
int xr_device_provider_shutdown(void *) { return 0; }
int xr_device_provider_destroy(void *) { return 0; }
}
