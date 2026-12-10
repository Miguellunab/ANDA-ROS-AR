#import <CoreFoundation/CoreFoundation.h>
#import <CoreGraphics/CoreGraphics.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <unistd.h>
#include <vector>

static std::vector<CGDirectDisplayID> get_online_displays() {
    uint32_t count = 0;
    if (CGGetOnlineDisplayList(0, nullptr, &count) != kCGErrorSuccess || count == 0) {
        return {};
    }
    std::vector<CGDirectDisplayID> ids(count);
    if (CGGetOnlineDisplayList(count, ids.data(), &count) != kCGErrorSuccess) {
        return {};
    }
    ids.resize(count);
    return ids;
}

static void print_modes_summary(CGDirectDisplayID d) {
    CFArrayRef modes = CGDisplayCopyAllDisplayModes(d, nullptr);
    if (!modes) return;
    CFIndex n = CFArrayGetCount(modes);
    printf("  Available 60Hz modes (1920px wide):\n");
    for (CFIndex i = 0; i < n; ++i) {
        CGDisplayModeRef m = (CGDisplayModeRef)CFArrayGetValueAtIndex(modes, i);
        size_t w = CGDisplayModeGetWidth(m);
        size_t h = CGDisplayModeGetHeight(m);
        size_t pw = CGDisplayModeGetPixelWidth(m);
        size_t ph = CGDisplayModeGetPixelHeight(m);
        double hz = CGDisplayModeGetRefreshRate(m);
        if (w == 1920 && hz >= 59.0 && hz <= 61.0) {
            printf("    - %zux%zu (pixels %zux%zu) @ %.2f Hz\n", w, h, pw, ph, hz);
        }
    }
    CFRelease(modes);
}

static int cmd_status() {
    auto ids = get_online_displays();
    printf("Online displays: %zu\n", ids.size());
    for (CGDirectDisplayID d : ids) {
        CGRect b = CGDisplayBounds(d);
        CGDisplayModeRef mode = CGDisplayCopyDisplayMode(d);
        size_t w = mode ? CGDisplayModeGetWidth(mode) : 0;
        size_t h = mode ? CGDisplayModeGetHeight(mode) : 0;
        size_t pw = mode ? CGDisplayModeGetPixelWidth(mode) : 0;
        size_t ph = mode ? CGDisplayModeGetPixelHeight(mode) : 0;
        double hz = mode ? CGDisplayModeGetRefreshRate(mode) : 0.0;
        if (mode) CFRelease(mode);

        printf("Display ID=%u | builtin=%d | main=%d | mirror=%d | mirrors=%u | bounds=(%.0f,%.0f %.0fx%.0f) | mode=%zux%zu (px %zux%zu) @ %.2f Hz\n",
               d,
               CGDisplayIsBuiltin(d) ? 1 : 0,
               CGDisplayIsMain(d) ? 1 : 0,
               CGDisplayIsInMirrorSet(d) ? 1 : 0,
               CGDisplayMirrorsDisplay(d),
               b.origin.x, b.origin.y, b.size.width, b.size.height,
               w, h, pw, ph, hz);
        if (!CGDisplayIsBuiltin(d)) {
            print_modes_summary(d);
        }
    }
    return 0;
}

static CGDisplayModeRef find_best_60hz_mode(CGDirectDisplayID d, size_t target_w, size_t target_h) {
    CFArrayRef modes = CGDisplayCopyAllDisplayModes(d, nullptr);
    if (!modes) return nullptr;
    CGDisplayModeRef best = nullptr;
    CFIndex n = CFArrayGetCount(modes);
    for (CFIndex i = 0; i < n; ++i) {
        CGDisplayModeRef m = (CGDisplayModeRef)CFArrayGetValueAtIndex(modes, i);
        size_t w = CGDisplayModeGetWidth(m);
        size_t h = CGDisplayModeGetHeight(m);
        size_t pw = CGDisplayModeGetPixelWidth(m);
        size_t ph = CGDisplayModeGetPixelHeight(m);
        double hz = CGDisplayModeGetRefreshRate(m);
        if (w == target_w && h == target_h && hz >= 59.0 && hz <= 61.0) {
            if (!best) {
                best = m;
            } else if (pw == target_w && ph == target_h &&
                       (CGDisplayModeGetPixelWidth(best) != target_w)) {
                best = m;
            }
        }
    }
    if (best) CFRetain(best);
    CFRelease(modes);
    return best;
}

static int cmd_extend_60hz() {
    auto ids = get_online_displays();
    CGDirectDisplayID builtin_id = kCGNullDirectDisplay;
    std::vector<CGDirectDisplayID> ext_ids;

    for (CGDirectDisplayID d : ids) {
        if (CGDisplayIsBuiltin(d)) {
            builtin_id = d;
        } else {
            ext_ids.push_back(d);
        }
    }

    if (ext_ids.empty()) {
        fprintf(stderr, "No external display found (VITURE display not active).\n");
        return 1;
    }

    CGDisplayConfigRef cfg = nullptr;
    CGError err = CGBeginDisplayConfiguration(&cfg);
    if (err != kCGErrorSuccess) {
        fprintf(stderr, "CGBeginDisplayConfiguration failed: %d\n", err);
        return 1;
    }

    // Disable mirroring on all displays
    for (CGDirectDisplayID d : ids) {
        CGConfigureDisplayMirrorOfDisplay(cfg, d, kCGNullDirectDisplay);
    }

    int32_t next_x = 0;
    if (builtin_id != kCGNullDirectDisplay) {
        CGConfigureDisplayOrigin(cfg, builtin_id, 0, 0);
        CGRect bb = CGDisplayBounds(builtin_id);
        next_x = static_cast<int32_t>(bb.size.width > 0 ? bb.size.width : 1920);
    }

    for (CGDirectDisplayID ext : ext_ids) {
        CGConfigureDisplayOrigin(cfg, ext, next_x, 0);
        CGRect eb = CGDisplayBounds(ext);
        next_x += static_cast<int32_t>(eb.size.width > 0 ? eb.size.width : 1920);
    }

    err = CGCompleteDisplayConfiguration(cfg, kCGConfigureForSession);
    if (err != kCGErrorSuccess) {
        fprintf(stderr, "CGCompleteDisplayConfiguration failed: %d\n", err);
        return 1;
    }

    // Give macOS WindowServer a brief moment to settle display layout before mode switch
    usleep(500000);

    // Apply 1920x1200@60Hz (or fallback 1920x1080@60Hz) on external display(s)
    for (CGDirectDisplayID ext : ext_ids) {
        CGDisplayModeRef mode60 = find_best_60hz_mode(ext, 1920, 1200);
        if (!mode60) mode60 = find_best_60hz_mode(ext, 1920, 1080);
        if (mode60) {
            CGError merr = CGDisplaySetDisplayMode(ext, mode60, nullptr);
            printf("Set display %u mode %zux%zu@%.2fHz -> err=%d\n",
                   ext,
                   CGDisplayModeGetWidth(mode60),
                   CGDisplayModeGetHeight(mode60),
                   CGDisplayModeGetRefreshRate(mode60),
                   merr);
            CFRelease(mode60);
        } else {
            fprintf(stderr, "Warning: no 60Hz 1920px mode found for display %u\n", ext);
        }
    }

    return cmd_status();
}

static int cmd_mirror() {
    auto ids = get_online_displays();
    CGDirectDisplayID builtin_id = kCGNullDirectDisplay;
    CGDirectDisplayID ext_id = kCGNullDirectDisplay;
    for (CGDirectDisplayID d : ids) {
        if (CGDisplayIsBuiltin(d)) builtin_id = d;
        else if (ext_id == kCGNullDirectDisplay) ext_id = d;
    }
    if (builtin_id == kCGNullDirectDisplay || ext_id == kCGNullDirectDisplay) {
        fprintf(stderr, "Need both built-in and external display to mirror.\n");
        return 1;
    }
    CGDisplayConfigRef cfg = nullptr;
    if (CGBeginDisplayConfiguration(&cfg) != kCGErrorSuccess) return 1;
    CGConfigureDisplayMirrorOfDisplay(cfg, ext_id, builtin_id);
    CGError err = CGCompleteDisplayConfiguration(cfg, kCGConfigureForSession);
    printf("Mirror external(%u) -> builtin(%u): err=%d\n", ext_id, builtin_id, err);
    return err == kCGErrorSuccess ? 0 : 1;
}

static int cmd_restore() {
    auto ids = get_online_displays();
    if (ids.empty()) {
        return 0;
    }
    CGDirectDisplayID builtin_id = kCGNullDirectDisplay;
    bool any_mirror = false;
    for (CGDirectDisplayID d : ids) {
        if (CGDisplayIsInMirrorSet(d)) any_mirror = true;
        if (CGDisplayIsBuiltin(d)) builtin_id = d;
    }
    CGDisplayConfigRef cfg = nullptr;
    if (CGBeginDisplayConfiguration(&cfg) == kCGErrorSuccess) {
        if (any_mirror) {
            for (CGDirectDisplayID d : ids) {
                CGConfigureDisplayMirrorOfDisplay(cfg, d, kCGNullDirectDisplay);
            }
        }
        if (builtin_id != kCGNullDirectDisplay) {
            CGConfigureDisplayOrigin(cfg, builtin_id, 0, 0);
        }
        CGCompleteDisplayConfiguration(cfg, kCGConfigureForSession);
    }
    return 0;
}

int main(int argc, const char* argv[]) {
    const char* cmd = (argc >= 2) ? argv[1] : "status";
    if (std::strcmp(cmd, "status") == 0) return cmd_status();
    if (std::strcmp(cmd, "extend-60hz") == 0) return cmd_extend_60hz();
    if (std::strcmp(cmd, "mirror") == 0) return cmd_mirror();
    if (std::strcmp(cmd, "restore") == 0) return cmd_restore();
    fprintf(stderr, "Usage: %s [status|extend-60hz|mirror|restore]\n", argv[0]);
    return 2;
}
