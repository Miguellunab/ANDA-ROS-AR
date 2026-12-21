// El proceso corto aísla el ciclo de vida de Carina del propietario de DRM.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <unistd.h>
#include "viture_device_carina.h"
#include "viture_glasses_provider.h"
#include "viture_protocol_public.h"

int main(int argc, char **argv) {
#ifdef __APPLE__
    alarm(20);
    int pid = 0x1104;
#else
    int pid = 0;
    for (auto &dev : std::filesystem::directory_iterator("/sys/bus/usb/devices")) {
        int vid, id;
        if (std::ifstream(dev.path()/"idVendor") >> std::hex >> vid && vid == 0x35ca &&
            std::ifstream(dev.path()/"idProduct") >> std::hex >> id &&
            xr_device_provider_is_product_id_valid(id)) {
            if (pid && pid != id) return 2;
            pid = id;
        }
    }
    if (!pid) { fprintf(stderr,"Sin VITURE USB\n"); return 2; }
#endif
    auto h = xr_device_provider_create(pid);
    if (!h) return 3;
    int rc = xr_device_provider_set_dof_type_carina(h, 0);
    if (!rc) rc = xr_device_provider_initialize(h, nullptr, ".");
    bool initialized = !rc;
    if (!rc) rc = xr_device_provider_start(h);
    if (!rc) {
        int native = xr_device_provider_is_product_support_native_dof(pid)
            ? xr_device_provider_native_get_mode(h) : 0;
        if (native != 0) {
            fprintf(stderr,"Modo nativo o desconocido (%d), se cancela\n",native);
            rc = -1;
        } else {
            sleep(1);
            int before = xr_device_provider_get_display_mode(h);
            printf("SDK %d\n",before);
            fflush(stdout);
            if (argc == 2) {
                int target = atoi(argv[1]);
                if (target == 49 || target == 50 || target == 65 || target == 66 ||
                    target == 51 || target == 52 || target == 67 || target == 68) {
                    rc = xr_device_provider_set_display_mode(h,target);
                    if (rc && target==49) rc=xr_device_provider_switch_dimension(h,0);
                    fprintf(stderr,"Carina 0x%x -> 0x%x rc=%d\n",before,target,rc);
                    sleep(2);
                } else rc = -1;
            } else if (before < 0) rc = before;
        }
        xr_device_provider_stop(h);
    }
    if (initialized) xr_device_provider_shutdown(h);
    xr_device_provider_destroy(h);
    if (rc) fprintf(stderr,"Error SDK %d\n",rc);
    return rc ? 4 : 0;
}
