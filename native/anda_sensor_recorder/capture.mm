#import <AVFoundation/AVFoundation.h>
#import <Cocoa/Cocoa.h>
#import <IOKit/IOKitLib.h>
#import <IOKit/usb/IOUSBLib.h>

#include "store.hpp"
#include "viture_camera_provider.h"
#include "viture_device_carina.h"
#include "viture_protocol_public.h"
#include "viture_result.h"
#include "viture_version.h"

#include <algorithm>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <limits>
#include <iomanip>
#include <sstream>
#include <sys/stat.h>
#include <time.h>

using namespace anda;
namespace fs = std::filesystem;
using namespace std::chrono;

static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);

static Store* recorder = nullptr;
static volatile std::sig_atomic_t interrupted = 0;
static int stereoPlanes = 15; // Assigned before starting the SDK callbacks.
static std::optional<uint32_t> lastRgbSequence; // SDK documents a dedicated RGB callback thread.
static uint64_t rgbGaps = 0, rgbSequenceRepeats = 0, rgbSequenceReversals = 0;

static uint64_t hostNs() { return clock_gettime_nsec_np(CLOCK_UPTIME_RAW); }

static std::optional<double> sdkTime(double seconds) {
    if (std::isfinite(seconds)) return seconds;
    return {};
}

static void pose(float* p, double stamp) {
    Event e(Vio, hostNs());
    e.sdkTime = sdkTime(stamp);
    recorder->capture(e, p != nullptr, {{{p, sizeof(float) * 7}}});
}

static void imu(float* p, double stamp) {
    Event e(Imu, hostNs());
    e.sdkTime = sdkTime(stamp);
    recorder->capture(e, p != nullptr, {{{p, sizeof(float) * 6}}});
}

static void vsync(double stamp) {
    Event e(VSync, hostNs());
    e.sdkTime = sdkTime(stamp);
    recorder->capture(e, e.sdkTime.has_value());
}

static void state(int id, int value) {
    Event e(DeviceState, hostNs());
    e.stateId = id;
    e.stateValue = value;
    recorder->capture(e, true);
}

static bool dimensions(int w, int h) {
    return w > 0 && w <= 8192 && h > 0 && h <= 8192;
}

static void stereo(char* l0, char* r0, char* l1, char* r1, double stamp, int w, int h) {
    Event e(Stereo, hostNs());
    e.sdkTime = sdkTime(stamp);
    e.width = w;
    e.height = h;
    if (!dimensions(w, h)) {
        recorder->capture(e, false);
        return;
    }
    size_t planeSize = static_cast<size_t>(w) * h;
    std::array<char*, 4> inputs{l0, r0, l1, r1};
    std::array<Bytes, 4> planes;
    int mask = 0;
    for (size_t i = 0; i < inputs.size(); ++i) {
        if (inputs[i] && (stereoPlanes & (1 << i))) {
            planes[i] = {inputs[i], planeSize};
            mask |= 1 << i;
        }
    }
    e.mask = mask;
    recorder->capture(e, mask != 0, planes);
}

static void rgb(const XRCameraFrame* frame, void*) {
    Event e(RGB, hostNs());
    if (!recorder->accepting()) return;
    if (frame) {
        e.sdkSequence = frame->sequence;
        if (lastRgbSequence) {
            uint32_t delta = frame->sequence - *lastRgbSequence;
            if (delta == 0) ++rgbSequenceRepeats;
            else if (delta < 0x80000000u) rgbGaps += delta - 1;
            else ++rgbSequenceReversals;
        }
        lastRgbSequence = frame->sequence;
    }
    if (!frame || !frame->data || !frame->size || frame->format != XR_CAMERA_FORMAT_MJPEG ||
        !dimensions(frame->width, frame->height)) {
        recorder->capture(e, false);
        return;
    }
    e.sdkNs = frame->timestamp;
    e.width = frame->width;
    e.height = frame->height;
    recorder->capture(e, true, {{{frame->data, frame->size}}});
}

static void queryPose(XRDeviceProviderHandle device, Stream stream, double prediction) {
    float p[7] = {};
    int status = -1;
    Event e(stream, hostNs());
    e.result = xr_device_provider_get_gl_pose_carina(device, p, prediction, &status);
    e.queryEndNs = hostNs();
    if (*e.result == VITURE_GLASSES_SUCCESS && status != -1) e.status = status;
    Bytes payload = *e.result == VITURE_GLASSES_SUCCESS ? Bytes{p, sizeof(p)} : Bytes{};
    recorder->capture(e, true, {{payload}});
}

static void requireSdk(int result, const char* operation) {
    if (result != VITURE_GLASSES_SUCCESS)
        throw std::runtime_error(std::string(operation) + " (SDK " + std::to_string(result) + ")");
}

static std::vector<int> usbProducts() {
    std::vector<int> pids;
    io_iterator_t iter = 0;
    if (IOServiceGetMatchingServices(kIOMainPortDefault, IOServiceMatching(kIOUSBDeviceClassName),
                                     &iter) != KERN_SUCCESS)
        throw std::runtime_error("No se pudo enumerar USB");
    while (io_service_t dev = IOIteratorNext(iter)) {
        int vid = 0, pid = 0;
        const auto read = [dev](CFStringRef key, int& value) {
            CFTypeRef ref = IORegistryEntryCreateCFProperty(dev, key, kCFAllocatorDefault, 0);
            if (!ref) return;
            if (CFGetTypeID(ref) == CFNumberGetTypeID())
                CFNumberGetValue(static_cast<CFNumberRef>(ref), kCFNumberIntType, &value);
            CFRelease(ref);
        };
        read(CFSTR("idVendor"), vid);
        read(CFSTR("idProduct"), pid);
        if (vid == 0x35CA && xr_device_provider_is_product_id_valid(pid) == 1) pids.push_back(pid);
        IOObjectRelease(dev);
    }
    IOObjectRelease(iter);
    return pids;
}

struct Device {
    XRDeviceProviderHandle handle = nullptr;
    bool initialized = false, started = false;
    ~Device() {
        if (!handle) return;
        if (started) xr_device_provider_stop(handle);
        if (initialized) xr_device_provider_shutdown(handle);
        xr_device_provider_destroy(handle);
    }
};

struct Camera {
    XRCameraProviderHandle handle = nullptr;
    bool started = false;
    ~Camera() {
        if (!handle) return;
        if (started) xr_camera_provider_stop(handle);
        xr_camera_provider_destroy(handle);
    }
};

static int selectDevice(Device& device) {
    int selected = 0;
    for (int pid : usbProducts()) {
        auto candidate = xr_device_provider_create(pid);
        if (!candidate) continue;
        if (xr_device_provider_get_device_type(candidate) == XR_DEVICE_TYPE_VITURE_CARINA) {
            if (device.handle) {
                xr_device_provider_destroy(candidate);
                throw std::runtime_error("Conecta un solo dispositivo VITURE Carina");
            }
            device.handle = candidate;
            selected = pid;
        } else {
            xr_device_provider_destroy(candidate);
        }
    }
    if (selected) return selected;
    throw std::runtime_error("No se encontró VITURE Luma Ultra (Carina)");
}

static void cameraPermission() {
    const auto type = AVMediaTypeVideo;
    if ([AVCaptureDevice authorizationStatusForMediaType:type] == AVAuthorizationStatusNotDetermined) {
        [NSApp setActivationPolicy:NSApplicationActivationPolicyRegular];
        [NSApp activateIgnoringOtherApps:YES];
        auto done = std::make_shared<std::atomic<bool>>(false);
        [AVCaptureDevice requestAccessForMediaType:type completionHandler:^(BOOL) { *done = true; }];
        const auto until = steady_clock::now() + seconds(45);
        while (!*done && !interrupted && steady_clock::now() < until) {
            @autoreleasepool {
                [[NSRunLoop currentRunLoop] runUntilDate:[NSDate dateWithTimeIntervalSinceNow:0.05]];
            }
        }
    }
    if ([AVCaptureDevice authorizationStatusForMediaType:type] != AVAuthorizationStatusAuthorized)
        throw std::runtime_error("Permite Cámara a ANDA Recorder o Terminal en Privacidad y seguridad de macOS");
}

static void eco(Store& store, XRDeviceProviderHandle handle) {
    const auto save = [&store](const char* key, int rc) {
        store.put(key, std::to_string(rc));
        if (rc != VITURE_GLASSES_SUCCESS)
            std::fprintf(stderr, "Ajuste ECO %s rechazado por SDK (%d)\n", key, rc);
    };
    save("eco_brightness_rc", xr_device_provider_set_brightness_level(handle, 1));
    save("eco_duty_rc", xr_device_provider_set_duty_cycle(handle, VITURE_DUTY_CYCLE_L));
    save("eco_volume_rc", xr_device_provider_set_volume_level(handle, 0));
    save("eco_film_rc", xr_device_provider_set_film_mode(handle, 0.0f));
    save("auto_exposure_rc", xr_device_provider_set_auto_exposure_carina(handle));
}

static NSImage* grayImage(const Event& e, size_t offset) {
    const auto w = *e.width;
    const auto h = *e.height;
    const auto size = static_cast<size_t>(w) * h;
    NSData* bytes = [NSData dataWithBytes:e.data.data() + offset length:size];
    CGDataProviderRef provider = CGDataProviderCreateWithCFData((__bridge CFDataRef)bytes);
    CGColorSpaceRef space = CGColorSpaceCreateDeviceGray();
    CGImageRef img = CGImageCreate(w, h, 8, 8, w, space, kCGImageAlphaNone,
                                   provider, nullptr, false, kCGRenderingIntentDefault);
    NSImage* result = img ? [[NSImage alloc] initWithCGImage:img size:NSZeroSize] : nil;
    if (img) CGImageRelease(img);
    CGDataProviderRelease(provider);
    CGColorSpaceRelease(space);
    return result;
}

class Preview {
public:
    Preview() {
        [NSApp setActivationPolicy:NSApplicationActivationPolicyRegular];
        window_ = [[NSWindow alloc] initWithContentRect:NSMakeRect(100, 160, 760, 480)
                            styleMask:NSWindowStyleMaskTitled | NSWindowStyleMaskClosable
                              backing:NSBackingStoreBuffered defer:NO];
        [window_ setReleasedWhenClosed:NO];
        [window_ setTitle:@"ANDA Recorder · RGB / izquierda / derecha"];
        const NSRect rects[] = {
            NSMakeRect(0, 180, 760, 300), NSMakeRect(0, 0, 380, 180), NSMakeRect(380, 0, 380, 180)
        };
        for (size_t i = 0; i < views_.size(); ++i) {
            views_[i] = [[NSImageView alloc] initWithFrame:rects[i]];
            [views_[i] setImageScaling:NSImageScaleProportionallyUpOrDown];
            [[window_ contentView] addSubview:views_[i]];
        }
        // The preview belongs on the Mac even when the glasses are an extended screen.
        if (NSScreen.screens.count > 0) {
            NSRect frame = NSScreen.screens[0].visibleFrame;
            [window_ setFrameOrigin:NSMakePoint(NSMinX(frame) + 40, NSMaxY(frame) - 530)];
        }
        [window_ makeKeyAndOrderFront:nil];
        [NSApp activateIgnoringOtherApps:YES];
    }

    void tick(Store& store) {
        @autoreleasepool {
            while (NSEvent* event = [NSApp nextEventMatchingMask:NSEventMaskAny
                                    untilDate:[NSDate distantPast] inMode:NSDefaultRunLoopMode dequeue:YES])
                [NSApp sendEvent:event];
            if (![window_ isVisible] || steady_clock::now() < next_) return;
            next_ = steady_clock::now() + milliseconds(125);
            auto front = store.latest(RGB);
            if (front && front->sequence != rgb_) {
                rgb_ = front->sequence;
                NSData* data = [NSData dataWithBytes:front->data.data() length:front->data.size()];
                [views_[0] setImage:[[NSImage alloc] initWithData:data]];
            }
            auto gray = store.latest(Stereo);
            if (gray && gray->sequence != stereo_) {
                stereo_ = gray->sequence;
                size_t size = static_cast<size_t>(*gray->width) * *gray->height;
                size_t offset = 0;
                for (int i = 0; i < 2; ++i) {
                    bool present = (*gray->mask & (1 << i)) != 0;
                    [views_[i + 1] setImage:present ? grayImage(*gray, offset) : nil];
                    if (present) offset += size;
                }
            }
        }
    }

private:
    NSWindow* window_;
    std::array<NSImageView*, 3> views_{};
    uint64_t rgb_ = 0, stereo_ = 0;
    steady_clock::time_point next_{};
};

static void anchor(Store& store, const std::string& prefix) {
    const auto before = hostNs();
    const auto utc = clock_gettime_nsec_np(CLOCK_REALTIME);
    const auto after = hostNs();
    store.put((prefix + "_monotonic_before_ns").c_str(), std::to_string(before));
    store.put((prefix + "_unix_ns").c_str(), std::to_string(utc));
    store.put((prefix + "_monotonic_after_ns").c_str(), std::to_string(after));
}

static void record(Store& store, const char* cache, double duration, double predictMs,
                   bool viewer, bool liveDb, const std::string& mode) {
    const bool rgbEnabled = mode == "rgb" || mode == "rig" || mode == "stereo_rgb";
    const bool carinaEnabled = mode != "rgb";
    const bool telemetry = mode == "rig";
    stereoPlanes = mode == "left0" ? 1 : mode == "right0" ? 2 : (mode == "stereo" || mode == "stereo_rgb") ? 3 : 15;
    recorder = &store;
    [NSApplication sharedApplication];
    if (rgbEnabled) cameraPermission();
    xr_device_provider_set_log_level(1);
    Device device;
    Camera camera;
    const int pid = selectDevice(device);
    store.put("usb_product_id", std::to_string(pid));
    if (carinaEnabled) {
        requireSdk(xr_device_provider_set_dof_type_carina(device.handle, 1), "Configurar Carina 6DoF");
        requireSdk(xr_device_provider_initialize(device.handle, nullptr, cache), "Inicializar Carina");
        device.initialized = true;
        if (telemetry)
            requireSdk(xr_device_provider_register_state_callback(device.handle, state),
                       "Registrar estados del dispositivo");
        requireSdk(xr_device_provider_register_callbacks_carina(device.handle, telemetry ? pose : nullptr,
                   telemetry ? vsync : nullptr, telemetry ? imu : nullptr, stereo), "Registrar estéreo Carina");
        requireSdk(xr_device_provider_start(device.handle), "Iniciar Carina");
        device.started = true;
        eco(store, device.handle);
    }
    if (liveDb && carinaEnabled) {
        std::array<uint8_t, 32> hash{};
        if (xr_device_provider_get_sn_hash(device.handle, hash.data()) == VITURE_GLASSES_SUCCESS &&
            std::any_of(hash.begin(), hash.end(), [](uint8_t value) { return value != 0; })) {
            std::ostringstream serial;
            serial << std::hex << std::setfill('0');
            for (auto byte : hash) serial << std::setw(2) << static_cast<int>(byte);
            store.put("device_sn_sha256", serial.str());
        }
    }
    if (rgbEnabled) {
        const int colorVid = xr_camera_provider_get_camera_vid(pid);
        const int colorPid = xr_camera_provider_get_camera_pid(pid);
        camera.handle = xr_camera_provider_create(colorVid, colorPid);
        if (!camera.handle) throw std::runtime_error("Crear cámara RGB VITURE");
        requireSdk(xr_camera_provider_start(camera.handle, rgb, nullptr), "Iniciar RGB");
        camera.started = true;
    }
    auto preview = viewer ? std::make_unique<Preview>() : nullptr;
    anchor(store, "start_anchor");
    std::fprintf(stderr, "Capturando %.3f s (%s). Ctrl-C finaliza y guarda.\n", duration, mode.c_str());
    const auto begin = hostNs();
    store.arm(begin);
    const auto start = steady_clock::now();
    const auto until = start + std::chrono::duration<double>(duration);
    const auto period = nanoseconds(1'000'000'000 / 60);
    auto nextPose = start;
    uint64_t skippedTicks = 0;
    while (!interrupted && !store.failed() && steady_clock::now() < until) {
        if (telemetry) {
            queryPose(device.handle, Current, 0.0);
            queryPose(device.handle, Predicted, predictMs / 1000.0);
        }
        if (preview) preview->tick(store);
        nextPose += period;
        const auto now = steady_clock::now();
        while (nextPose < now && nextPose < until) {
            nextPose += period;
            ++skippedTicks;
        }
        if (nextPose < until) std::this_thread::sleep_until(nextPose);
        else std::this_thread::sleep_until(until);
    }
    store.disarm();
    const auto end = hostNs();
    // Stop the producers before reading their stats or closing the writer.
    int rgbStop = 0, deviceStop = 0, shutdown = 0;
    if (camera.started) {
        rgbStop = xr_camera_provider_stop(camera.handle);
        camera.started = false;
        xr_camera_provider_destroy(camera.handle);
        camera.handle = nullptr;
    }
    if (device.started) {
        deviceStop = xr_device_provider_stop(device.handle);
        device.started = false;
        shutdown = xr_device_provider_shutdown(device.handle);
        device.initialized = false;
        xr_device_provider_destroy(device.handle);
        device.handle = nullptr;
    }
    store.drain();
    if (store.failed()) {
        const auto reason = store.stopReason();
        throw std::runtime_error(reason.empty() ? "Falló la escritura de la sesión"
                                                : "Falló la escritura de la sesión (" + reason + ")");
    }
    store.put("start_host_ns", std::to_string(begin));
    if (telemetry) store.put("pose_poll_skipped_ticks", std::to_string(skippedTicks));
    store.put("end_host_ns", std::to_string(end));
    anchor(store, "end_anchor");
    store.put("rgb_source_gaps", std::to_string(rgbGaps));
    store.put("rgb_source_repeats", std::to_string(rgbSequenceRepeats));
    store.put("rgb_source_reversals", std::to_string(rgbSequenceReversals));
    store.put("rgb_stop_rc", std::to_string(rgbStop));
    store.put("device_stop_rc", std::to_string(deviceStop));
    store.put("sdk_shutdown_rc", std::to_string(shutdown));
    if (!store.finish(interrupted ? "interrupted" : "complete"))
        throw std::runtime_error("No se pudo finalizar la sesión");
}

static LiveConfig parseLiveConfigFromEnv() {
    LiveConfig cfg;
    const char* raw = std::getenv("ANDA_LIVE_WAL_MODE");
    if (!raw || !*raw) return cfg;
    const std::string mode(raw);
    if (mode == "full_auto") {
        cfg.mode = LiveWalMode::FullAuto;
    } else if (mode == "normal_auto") {
        cfg.mode = LiveWalMode::NormalAuto;
    } else if (mode == "normal_auto_16384") {
        cfg.mode = LiveWalMode::NormalAuto;
        cfg.autocheckpointPages = 16384;
    } else if (mode == "normal_async") {
        cfg.mode = LiveWalMode::NormalAsyncCheckpoint;
    }
    return cfg;
}

int main(int argc, char** argv) {
    @autoreleasepool {
        std::signal(SIGINT, [](int) { interrupted = 1; });
        std::signal(SIGTERM, [](int) { interrupted = 1; });
        const bool liveDb = (argc == 8 || argc == 9) && std::string(argv[7]) == "--live-db";
        if (argc != 7 && !liveDb) {
            std::fprintf(stderr, "Usa scripts/anda-recorder record\n");
            return 2;
        }
        try {
            const fs::path root(argv[1]);
            const double duration = std::stod(argv[2]);
            const double predictMs = std::stod(argv[3]);
            const bool viewer = std::string(argv[4]) == "1";
            const fs::path calibration(argv[5]);
            const std::string revision(argv[6]);
            const std::string mode = argc == 9 ? argv[8] : "rig";
            if (mode != "rig" && mode != "rgb" && mode != "stereo" && mode != "stereo_rgb" && mode != "left0" && mode != "right0")
                throw std::runtime_error("Modo de captura inválido");
            if (!std::isfinite(duration) || duration <= 0 || !std::isfinite(predictMs) || predictMs <= 0)
                throw std::runtime_error("Duración y predicción deben ser positivas y finitas");
            if (!calibration.empty() && (!fs::is_regular_file(calibration) || fs::file_size(calibration) > (1 << 20)))
                throw std::runtime_error("El archivo de calibración debe existir y pesar hasta 1 MiB");
            if (!fs::create_directory(root)) throw std::runtime_error("Ya existe la sesión " + root.string());
            Store store(root / "session.sqlite3", viewer, 32 << 20, liveDb, parseLiveConfigFromEnv());
            store.put("profile", mode == "rgb" ? "RGB" : "ECO");
            if (liveDb) store.put("capture_mode", mode);
            store.put("source", "viture_carina");
            store.put("session_name", root.filename().string());
            store.put("recorder_commit", revision);
            store.put("sdk_header_version", VITURE_VERSION_STRING);
            const char* sdkVersion = GetVersionString();
            store.put("sdk_runtime_version", sdkVersion ? sdkVersion : "unknown");
            store.put("duration_requested_s", argv[2]);
            store.put("prediction_ms", argv[3]);
            store.put("pose_poll_target_hz", mode == "rig" ? "60" : "0");
            store.put("host_clock", "macOS CLOCK_UPTIME_RAW");
            store.put("calibration_sdk", "opaque_cache_if_available");
            if (!calibration.empty()) {
                fs::copy_file(calibration, root / "calibration.source");
                store.put("calibration_file", "calibration.source");
                store.put("calibration_source_name", calibration.filename().string());
            }
            const auto cache = root / "sdk-cache";
            if (::mkdir(cache.c_str(), 0700) != 0)
                throw std::runtime_error("Crear caché privada de calibración");
            try {
                record(store, cache.c_str(), duration, predictMs, viewer, liveDb, mode);
                if (fs::is_empty(cache)) fs::remove(cache);
            } catch (const std::exception& error) {
                store.drain();
                if (!store.failed()) {
                    try {
                        store.put("failure", error.what());
                        store.put("state", "failed");
                    } catch (...) {
                    }
                } else if (!store.stopReason().empty() && store.stopReason() != "sqlite_full") {
                    try {
                        store.put("wal_stop_reason", store.stopReason());
                        store.put("failure", error.what());
                        store.put("state", "failed");
                    } catch (...) {
                    }
                }
                throw;
            }
            return 0;
        } catch (const std::exception& error) {
            std::fprintf(stderr, "ANDA Recorder: %s\n", error.what());
            return 1;
        }
    }
}
