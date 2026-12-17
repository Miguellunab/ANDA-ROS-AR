// Una sola sesión USB con las gafas durante toda la prueba. Lee códigos de modo y responde "@R código rc ms".
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <unistd.h>
#include "viture_device_carina.h"
#include "viture_glasses_provider.h"
#include "viture_protocol_public.h"
int main() {
    int pid = 0;
    for (auto &dev : std::filesystem::directory_iterator("/sys/bus/usb/devices")) {
        int vid, id;
        if (std::ifstream(dev.path()/"idVendor") >> std::hex >> vid && vid == 0x35ca &&
            std::ifstream(dev.path()/"idProduct") >> std::hex >> id && xr_device_provider_is_product_id_valid(id)) pid = id;
    }
    if (!pid) return 2;
    auto h = xr_device_provider_create(pid);
    if (!h || xr_device_provider_set_dof_type_carina(h,0) || xr_device_provider_initialize(h,nullptr,".") ||
        xr_device_provider_start(h)) return 3;
    sleep(1);
    printf("\n@R 0 %d 0\n",xr_device_provider_get_display_mode(h)); fflush(stdout);
    int n;
    while (scanf("%d",&n)==1 && n) {
        auto t = std::chrono::steady_clock::now();
        int rc = n==1 ? xr_device_provider_get_display_mode(h) :
                 n==2 ? xr_device_provider_switch_dimension(h,0) : n==3 ? xr_device_provider_switch_dimension(h,1) :
                 (n==49||n==50||n==51) ? xr_device_provider_set_display_mode(h,n) : -1;
        printf("\n@R %d %d %d\n",n,rc,(int)std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now()-t).count());
        fflush(stdout);
    }
    xr_device_provider_stop(h); xr_device_provider_shutdown(h); xr_device_provider_destroy(h);
}
