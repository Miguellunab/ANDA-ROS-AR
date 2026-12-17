/* Fotograma completo en cuatro hilos, con el CRC que deben devolver las gafas. Para usar desde Python. */
#include "dscr.h"
#include <pthread.h>
#include <stdatomic.h>
#include <string.h>
#include <stdlib.h>
typedef struct { const uint8_t*img;uint8_t*sal,*rec;atomic_int i; } tarea;
static void*hilo(void*x){
  tarea*t=x;dscr*s=dscr_new();int i;
  while((i=atomic_fetch_add(&t->i,1))<270){
    const int f=i/2*8,o=i&1;uint8_t*r=t->rec+(f*3840+o*1920)*3;
    if(dscr_slice(s,t->img+(f*3840+o*1920)*4,3840*4,t->sal+f*3840+o*1920,3840))dscr_recon(s,r,3840*3);
    else for(int v=0;v<8;v++)memset(r+v*3840*3,0,1920*3);
  }
  dscr_free(s);return 0;
}
void crc_rgb(const uint8_t*p,int n,uint16_t r[3]){
  uint16_t T[256];r[0]=r[1]=r[2]=0;
  for(int i=0;i<256;i++){uint16_t q=i<<8;for(int j=0;j<8;j++)q=q&0x8000?(q<<1)^0x8005:q<<1;T[i]=q;}
  for(;n--;p+=3)for(int k=0;k<3;k++){r[k]=(r[k]<<8)^T[(r[k]>>8)^p[k]];r[k]=(r[k]<<8)^T[r[k]>>8];}
}
/* xrgb: 3840x1080x4. sal: 3840x1080 bytes DSC. */
void dscr_imagen(const uint8_t*xrgb,uint8_t*sal,uint16_t crc[3]){
  tarea t={xrgb,sal,malloc(3840*1080*3),0};pthread_t h[4];
  for(int i=0;i<4;i++)pthread_create(h+i,0,hilo,&t);
  for(int i=0;i<4;i++)pthread_join(h[i],0);
  crc_rgb(t.rec,3840*1080,crc);free(t.rec);
}
