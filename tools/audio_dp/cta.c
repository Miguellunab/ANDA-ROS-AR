// Solo para el proceso KMS de ANDA en UNO Q. No cambia el EDID ni el kernel.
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
    return n == sizeof edid && memmem(edid,n,"VITURE",6) != NULL;
}

int drmIoctl(int fd, unsigned long req, void *arg) {
    int (*next)(int,unsigned long,void *) = dlsym(RTLD_NEXT, "drmIoctl");
    if (!next) { errno = ENOSYS; return -1; }
    if (req != DRM_IOCTL_MODE_SETCRTC || !arg)
        return next(fd,req,arg);
    struct drm_mode_crtc c = *(struct drm_mode_crtc *)arg;
    struct drm_mode_modeinfo *m = &c.mode;
    if (c.mode_valid && c.count_connectors == 1 && m->clock == 148500 &&
        m->hdisplay == 1920 && m->hsync_start == 2152 && m->hsync_end == 2168 &&
        m->htotal == 2200 && m->vdisplay == 1080 && m->vsync_start == 1084 &&
        m->vsync_end == 1089 && m->vtotal == 1125 && viture()) {
        m->hsync_start = 2008;
        m->hsync_end = 2052;
        m->flags = 0;
        m->type = 0;
        strcpy(m->name,"custom1920x1080");
        fprintf(stderr,"ANDA DP: 1080p60 88/44/148\n");
        return next(fd,req,&c);
    }
    return next(fd,req,arg);
}

// El motor VIO utiliza su propio cargador y libc. No propagar la biblioteca
// del sistema al proceso hijo ni a las herramientas que ejecute el render.
__attribute__((constructor)) static void isolate_renderer(void) {
    const char *previous = getenv("ANDA_DP_PREVIOUS_PRELOAD");
    if (previous && *previous) setenv("LD_PRELOAD",previous,1);
    else unsetenv("LD_PRELOAD");
    unsetenv("ANDA_DP_PREVIOUS_PRELOAD");
}
