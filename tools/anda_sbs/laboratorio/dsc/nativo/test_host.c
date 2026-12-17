/* Simulate only the host glue. Register encodings come from msm's own XML. */
#include <stdint.h>
#include <assert.h>
#include <stdbool.h>
#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include "dsi.xml.h"

typedef uint32_t u32;
#define MIPI_DSI_COMPRESSED_PIXEL_STREAM 0x0b
#define DRM_MODE_FLAG_PHSYNC 1
#define DRM_MODE_FLAG_PVSYNC 4
#define MIPI_DSI_FMT_RGB888 0
#define MIPI_DSI_MODE_VIDEO 1
#define READ_ONCE(v) (v)
#define WRITE_ONCE(v,x) ((v)=(x))
#define DEFINE_MUTEX(n) int n
#define mutex_lock(n) ((void)(n))
#define mutex_unlock(n) ((void)(n))
#define dev_err(...) ((void)0)
#define HZ 100
#define time_before(x,y) ((long)((x)-(y)) < 0)
#define MODULE_PARM_DESC(...)
#define module_param_cb(...)
#define module_param_named(...)
struct kernel_param;
struct kernel_param_ops {int (*set)(const char *,const struct kernel_param *);};
struct drm_display_mode {int hdisplay,hsync_start,hsync_end,htotal,vdisplay,vsync_start,vsync_end,vtotal,clock,flags;};
struct msm_dsi_host {
    int id,channel,lanes,format,mode_flags;
    bool cphy_mode,dsc;
    struct drm_display_mode *mode;
    u32 anda_saved,anda_expected,reg;
};
static unsigned long jiffies;
static int imola=1;
static int of_machine_is_compatible(const char *n){return imola&&!strcmp(n,"arduino,imola");}
static int kstrtouint(const char *s,int base,unsigned *v){
    char *end;
    *v=strtoul(s,&end,base);
    return *end ? -EINVAL:0;
}
static u32 dsi_read(struct msm_dsi_host *h,u32 r){assert(r==0x29c);return h->reg;}
static void dsi_write(struct msm_dsi_host *h,u32 r,u32 v){assert(r==0x29c);h->reg=v;}
#include "anda_host.h"

int main(void){
    struct drm_display_mode a={1280,1302,1306,1334,1080,1089,1094,1130,90445,5};
    struct drm_display_mode b={1920,1952,1957,2000,1080,1089,1094,1130,135601,5};
    struct msm_dsi_host h={.lanes=4,.mode_flags=1,.mode=&a,.reg=0xb00};
    assert(anda_ops.set("33",NULL)==-EINVAL);
    imola=0;
    assert(anda_arm("32",NULL)==-ENODEV);
    imola=1;
    anda_prepare(&h,false);
    assert(h.reg==0xb00);
    const char *requests[]={"32","31","22","21"};
    u32 expected[]={0x07800b41,0x0f000b01,0x0b400b41,0x16800b01};
    for(int i=0;i<4;i++){
        h.mode=i<2?&a:&b;
        assert(!anda_arm(requests[i],NULL));
        anda_prepare(&h,false);
        assert(h.reg==expected[i]);
        assert(!anda_verify(&h) && anda_readback==expected[i]);
        assert(anda_arm("31",NULL)==-EBUSY);
        printf("%s 0x%08x\n",requests[i],h.reg);
        anda_restore(&h);
        assert(h.reg==0xb00 && !anda_readback);
        anda_prepare(&h,false);
        assert(h.reg==0xb00);
    }
    b.clock=135600;
    assert(!anda_arm("22",NULL));
    anda_prepare(&h,false);
    assert(h.reg==0xb00);
    h.mode=&a;
    for(int i=0;i<10;i++){
        struct msm_dsi_host bad=h;
        struct drm_display_mode m=a;
        bad.mode=&m;
        assert(!anda_arm("32",NULL));
        switch(i){
            case 0: jiffies+=500; break;
            case 1: bad.dsc=true; break;
            case 2: bad.lanes=2; break;
            case 3: bad.format=2; break;
            case 4: bad.mode_flags=0; break;
            case 5: m.vtotal++; break;
            case 6: m.flags|=16; break;
            case 7: break;
            case 8: assert(!anda_arm("0",NULL));break;
            case 9: bad.cphy_mode=true;break;
        }
        anda_prepare(&bad,i==7);
        assert(bad.reg==0xb00 && !bad.anda_expected && !anda_pending);
    }
    assert(!anda_arm("32",NULL));
    anda_prepare(&h,false);
    h.reg^=1;
    assert(anda_verify(&h)==-EIO);
    anda_restore(&h);
    assert(h.reg==0xb00 && !anda_readback);
    puts("OK");
}
