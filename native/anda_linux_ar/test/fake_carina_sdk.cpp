// Test double for the real owner executable. The harness supplies a mode file.
// No VITURE library, USB access, or display operations.
#include "viture_glasses_provider.h"
#include "viture_camera_provider.h"
#include "viture_device_carina.h"
#include "viture_protocol_public.h"
#include "viture_version.h"

#include <chrono>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <string>
#include <thread>

using namespace std::chrono_literals;

namespace {
struct Device {
    XRPoseCallback vio = nullptr;
    XRVSyncCallback vsync = nullptr;
    XRImuCallback imu = nullptr;
    XRCameraCallback stereo = nullptr;
    double last_imu = 0;
    int ticks = 0;
};

std::string mode() {
    std::ifstream in(std::getenv("ANDA_TEST_CARINA_INPUT"));
    std::string mode;
    in >> mode;
    return mode;
}

[[noreturn]] void hang() {
    for (;;) std::this_thread::sleep_for(1s);
}
}  // namespace

extern "C" {
const char* GetVersionString() { return "2.4.3-fake"; }
void xr_device_provider_set_log_hook(LogHook) {}
void xr_device_provider_set_log_level(int) {}
int xr_device_provider_is_product_id_valid(int) { return 1; }
XRDeviceProviderHandle xr_device_provider_create(int) {
    if (mode() == "init_hang") hang();
    return new Device;
}
int xr_device_provider_get_device_type(XRDeviceProviderHandle) { return XR_DEVICE_TYPE_VITURE_CARINA; }
int xr_device_provider_set_dof_type_carina(XRDeviceProviderHandle, int) { return 0; }
int xr_device_provider_initialize(XRDeviceProviderHandle, const char*, const char*) { return 0; }
int xr_device_provider_register_state_callback(XRDeviceProviderHandle, GlassStateCallback) { return 0; }
int xr_device_provider_register_callbacks_carina(XRDeviceProviderHandle h, XRPoseCallback vio,
                                                  XRVSyncCallback vsync, XRImuCallback imu, XRCameraCallback stereo) {
    auto& dev = *static_cast<Device*>(h);
    dev.vio = vio;
    dev.vsync = vsync;
    dev.imu = imu;
    dev.stereo = stereo;
    return 0;
}
int xr_device_provider_start(XRDeviceProviderHandle) { return 0; }
int xr_device_provider_stop(XRDeviceProviderHandle) {
    auto current = mode();
    if (current == "freeze_then_hang_stop" || current == "shutdown_hang") hang();
    return 0;
}
int xr_device_provider_shutdown(XRDeviceProviderHandle) { return 0; }
void xr_device_provider_destroy(XRDeviceProviderHandle h) { delete static_cast<Device*>(h); }
int xr_device_provider_reset_pose_carina(XRDeviceProviderHandle) {
    if (mode() == "reset_hang") hang();
    return 0;
}
int xr_device_provider_set_auto_exposure_carina(XRDeviceProviderHandle) { return 0; }
int xr_device_provider_set_brightness_level(XRDeviceProviderHandle, int) { return 0; }
int xr_device_provider_set_duty_cycle(XRDeviceProviderHandle, int) { return 0; }
int xr_device_provider_set_volume_level(XRDeviceProviderHandle, int) { return 0; }
int xr_device_provider_set_film_mode(XRDeviceProviderHandle, float) { return 0; }
int xr_device_provider_get_display_mode(XRDeviceProviderHandle) { return 0; }
int xr_device_provider_set_display_mode(XRDeviceProviderHandle, int) { return 0; }

int xr_device_provider_get_gl_pose_carina(XRDeviceProviderHandle h, float* pose, double prediction, int* status) {
    auto& dev = *static_cast<Device*>(h);
    const auto current = mode();
    if (current == "getter_hang") hang();
    if (current == "sdk_errors") return -3;
    if (prediction == 0) {
        const double ts = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        const bool frozen = current == "imu_duplicate" || current == "freeze_then_hang_stop";
        if (!frozen) dev.last_imu = ts;
        float imu[] = {0, 9.81f, 0, 0, 0, 0};
        if (dev.imu) dev.imu(imu, dev.last_imu);
        if (++dev.ticks % 2 == 0) {
            char image[32 * 32]{};
            if (dev.stereo && current != "stereo_frozen") dev.stereo(image, image, nullptr, nullptr, ts, 32, 32);
            float m[16]{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
            if (dev.vio && current != "vio_frozen") dev.vio(m, ts);
            if (dev.vsync) dev.vsync(ts);
        }
    }
    const float value[7]{0, 0, 0, current == "zero_quaternion" ? 0.f : 1.f, 0, 0, 0};
    std::memcpy(pose, value, sizeof(value));
    if (current == "nan_pose") pose[0] = std::numeric_limits<float>::quiet_NaN();
    *status = current == "slow_acquire" ? 1 : 0;
    return 0;
}

int xr_camera_provider_get_camera_vid(int) { return 0; }
int xr_camera_provider_get_camera_pid(int) { return 0; }
XRCameraProviderHandle xr_camera_provider_create(int, int) { return nullptr; }
int xr_camera_provider_start(XRCameraProviderHandle, XRCameraFrameCallback, void*) { return 0; }
int xr_camera_provider_stop(XRCameraProviderHandle) { return 0; }
void xr_camera_provider_destroy(XRCameraProviderHandle) {}
}
