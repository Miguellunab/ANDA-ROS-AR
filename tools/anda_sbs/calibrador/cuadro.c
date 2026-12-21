/* Fotogramas sucesivos del calibrador: sólo se recodifican los cortes que cambian. */
#include "dscr.h"
#include <pthread.h>
#include <stdatomic.h>
#include <string.h>
#define AN 3840
#define AL 1080
void crc_rgb(const uint8_t*,int,uint16_t*);
static uint8_t antes[AN*AL*4],sal[AN*AL],rec[AN*AL*3];
static dscr*cod[4];
static const uint8_t*img;
static atomic_int turno,cambios;
static int listo;
static void*hilo(void*x){
  dscr*s=*(dscr**)x;int i;
  while((i=atomic_fetch_add(&turno,1))<270){
    const int f=i/2*8,o=i%2*1920;int v,igual=listo;
    const uint8_t*p=img+(f*AN+o)*4;uint8_t*q=antes+(f*AN+o)*4,*r=rec+(f*AN+o)*3;
    for(v=0;v<8&&igual;v++)igual=!memcmp(p+v*AN*4,q+v*AN*4,1920*4);
    if(igual)continue;
    for(v=0;v<8;v++)memcpy(q+v*AN*4,p+v*AN*4,1920*4);
    if(dscr_slice(s,p,AN*4,sal+f*AN+o,AN))dscr_recon(s,r,AN*3);
    else for(v=0;v<8;v++)memset(r+v*AN*3,0,1920*3);
    atomic_fetch_add(&cambios,1);
  }
  return 0;
}
/* xrgb: 3840x1080x4. Devuelve los cortes recodificados. */
int cal_cuadro(const uint8_t*xrgb){
  pthread_t h[4];img=xrgb;turno=cambios=0;
  for(int i=0;i<4;i++){if(!cod[i])cod[i]=dscr_new();pthread_create(h+i,0,hilo,cod+i);}
  for(int i=0;i<4;i++)pthread_join(h[i],0);
  listo=1;return cambios;
}
/* El flujo viaja como 1280x1080 RGB888 en un framebuffer XRGB. */
void cal_fb(uint8_t*fb,int paso){
  for(int y=0;y<AL;y++){
    const uint8_t*p=sal+y*AN;uint32_t*q=(uint32_t*)(fb+y*paso);
    for(int x=0;x<1280;x++,p+=3)q[x]=p[0]<<16|p[1]<<8|p[2];
  }
}
void cal_crc(uint16_t c[3]){crc_rgb(rec,AN*AL,c);}
const uint8_t*cal_datos(void){return sal;}
