#include <filesystem>
#include <fstream>
#include "viture_protocol_public.h"
// Extensiones de la sesión de cambio de modo para el asistente.
#include <cstdio>
#include <chrono>
#include <unistd.h>
#include "viture_device_carina.h"

static void muestra(float* v, double) {
    using namespace std::chrono;
    static auto previo = steady_clock::now();
    auto t = steady_clock::now();
    if (!v || t-previo < milliseconds(9)) return;
    previo = t;
    printf("\n@I %.6f %.6f %.6f %.6f %.3f %.3f %.3f\n",
           duration<double>(t.time_since_epoch()).count(),v[3],v[4],v[5],v[0],v[1],v[2]);
    fflush(stdout);
}

static int inicio(XRDeviceProviderHandle h) {
    if (xr_device_provider_register_callbacks_carina(h,nullptr,nullptr,muestra,nullptr)) return -1;
    return xr_device_provider_start(h);
}
static int anterior = -1;
static int volumen(XRDeviceProviderHandle h, int n) {
    int nivel = xr_device_provider_get_volume_level(h);
    if (n==60 || nivel<0 || nivel>8) return nivel;
    if (anterior<0) anterior=nivel;
    if (xr_device_provider_set_volume_level(h,n-61)) return -1;
    usleep(300000);
    return xr_device_provider_get_volume_level(h);
}
static int fin(XRDeviceProviderHandle h) {
    if (anterior>=0) {
        int leido=volumen(h,61+anterior);
        fprintf(stderr,"Volumen al cerrar %d/8 (previo %d)\n",leido,anterior);
    }
    return xr_device_provider_stop(h);
}
int main() {
    int pid = 0;
    for (auto &dev : std::filesystem::directory_iterator("/sys/bus/usb/devices")) {
        int vid, id;
        if (std::ifstream(dev.path()/"idVendor") >> std::hex >> vid && vid == 0x35ca &&
            std::ifstream(dev.path()/"idProduct") >> std::hex >> id && xr_device_provider_is_product_id_valid(id)) pid = id;
    }
    if (!pid) return 2;
    auto h = xr_device_provider_create(pid);
    if (!h || xr_device_provider_set_dof_type_carina(h,1) || xr_device_provider_initialize(h,nullptr,".") ||
        inicio(h)) return 3;
    sleep(1);
    printf("\n@R 0 %d 0\n",xr_device_provider_get_display_mode(h)); fflush(stdout);
    int n;
    while (scanf("%d",&n)==1 && n) {
        auto t = std::chrono::steady_clock::now();
        int rc = n>=60 && n<=69 ? volumen(h,n) : n==1 ? xr_device_provider_get_display_mode(h) :
                 n==2 ? xr_device_provider_switch_dimension(h,0) : n==3 ? xr_device_provider_switch_dimension(h,1) :
                 (n==49||n==50||n==51) ? xr_device_provider_set_display_mode(h,n) : -1;
        printf("\n@R %d %d %d\n",n,rc,(int)std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now()-t).count());
        fflush(stdout);
    }
    fin(h); xr_device_provider_shutdown(h); xr_device_provider_destroy(h);
}
