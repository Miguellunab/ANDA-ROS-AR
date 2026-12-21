// Mantener una sola sesión USB durante todas las pruebas de señal.
#include <cstdio>
#include <unistd.h>
#include "viture_glasses_provider.h"
#include "viture_device_carina.h"
#include "viture_protocol_public.h"

int main() {
    auto h = xr_device_provider_create(0x1104);
    if (!h) return 1;
    if (xr_device_provider_set_dof_type_carina(h,0) ||
        xr_device_provider_initialize(h,nullptr,".") ||
        xr_device_provider_start(h)) return 2;
    sleep(1);
    auto query = [&](){
        int m = xr_device_provider_get_display_mode(h);
        fprintf(stderr,"@ modo 0x%x\n",m);
        return m;
    };
    int initial = query();
    if (initial!=0x31) return 3;
    int n;
    while (scanf("%d",&n)==1 && n) {
        if (n==50 || n==66 || n==49 || n==51 || n==65 || n==1) {
            int rc = n==1 ? xr_device_provider_switch_dimension(h,1) :
                            xr_device_provider_set_display_mode(h,n);
            fprintf(stderr,"@ orden %d rc=%d\n",n,rc);
            sleep(3);
        }
        query();
    }
    int rc = xr_device_provider_set_display_mode(h,initial);
    fprintf(stderr,"@ restaurar rc=%d\n",rc);
    sleep(3);
    query();
    xr_device_provider_stop(h);
    xr_device_provider_shutdown(h);
    xr_device_provider_destroy(h);
}
