// Modo de vídeo que permite audio por DP en la UNO Q (1080p60, 148,5 MHz, 88/44/148). Se carga solo en la app de las gafas.
// Sustituye a ~/anda-oficina-audio/cta.so, que solo reconocía una señal. Las gafas anuncian otra (135,6 MHz) después de usar 3D:
// el ajuste no se aplicaba y, con audio abierto, la IMU se cortaba 0,12 s cada 11,9 s y el motor se reiniciaba (18-dic-2026).
// Aquí vale cualquier 1080p60 de las VITURE. No cambia el EDID ni el kernel.
#define _GNU_SOURCE
#include <drm/drm.h>
#include <dlfcn.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int viture(void) {
    unsigned char edid[128];
    FILE *f = fopen("/sys/class/drm/card0-DP-1/edid", "rb");
    if (!f) return 0;
    size_t n = fread(edid, 1, sizeof edid, f);
    fclose(f);
    return n == sizeof edid && memmem(edid, n, "VITURE", 6) != NULL;
}

static int es_1080p60(const struct drm_mode_modeinfo *m) {
    const double total = (double)m->htotal * m->vtotal;
    const double hz = total > 0 ? m->clock * 1000.0 / total : 0;
    return m->hdisplay == 1920 && m->vdisplay == 1080 && hz > 59 && hz < 61;
}

int drmIoctl(int fd, unsigned long req, void *arg) {
    static int (*next)(int, unsigned long, void *);
    if (!next) next = dlsym(RTLD_NEXT, "drmIoctl");
    if (!next) { errno = ENOSYS; return -1; }
    if (req != DRM_IOCTL_MODE_SETCRTC || !arg) return next(fd, req, arg);
    struct drm_mode_crtc c = *(struct drm_mode_crtc *)arg;
    struct drm_mode_modeinfo *m = &c.mode;
    if (!c.mode_valid || c.count_connectors != 1 || !es_1080p60(m) || !viture()) return next(fd, req, arg);
    const unsigned antes = m->clock;
    m->clock = 148500;
    m->hsync_start = 2008, m->hsync_end = 2052, m->htotal = 2200, m->hskew = 0;
    m->vsync_start = 1084, m->vsync_end = 1089, m->vtotal = 1125, m->vscan = 0;
    m->vrefresh = 60, m->flags = 0, m->type = 0;
    strcpy(m->name, "custom1920x1080");
    const int rc = next(fd, req, &c);
    if (rc) {   // antes sin sonido que sin imagen
        fprintf(stderr, "ANDA DP: modo con audio rechazado (%s)\n", strerror(errno));
        return next(fd, req, arg);
    }
    fprintf(stderr, "ANDA DP: 1080p60 88/44/148 (las gafas anunciaban %u kHz)\n", antes);   // lo busca nucleo.py
    return rc;
}

// El motor usa su propio cargador y libc: no heredar esta biblioteca en los procesos hijos.
__attribute__((constructor)) static void aislar(void) {
    const char *previo = getenv("ANDA_DP_PREVIOUS_PRELOAD");
    if (previo && *previo) setenv("LD_PRELOAD", previo, 1);
    else unsetenv("LD_PRELOAD");
    unsetenv("ANDA_DP_PREVIOUS_PRELOAD");
}
