/* banco imagen.ppm salida.dsc [recon.ppm] [repeticiones] [hilos]: codifica, compara y mide. */
#include "dscr.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <pthread.h>
#include <stdatomic.h>
static uint8_t*img,*out;static atomic_int sig;
static double ahora(void){struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);return t.tv_sec+t.tv_nsec*1e-9;}
static void*hilo(void*x){dscr*s=dscr_new();int i;(void)x;
  while((i=atomic_fetch_add(&sig,1))<270)
    dscr_slice(s,img+(i/2)*8*3840*4+(i&1)*1920*4,3840*4,out+(i/2)*8*3840+(i&1)*1920,3840);
  dscr_free(s);return 0;}
int main(int c,char**v){
  int w,h,m;FILE*f=fopen(v[1],"rb");if(!f||fscanf(f,"P6 %d %d %d",&w,&h,&m)!=3||w!=3840||h!=1080)return 1;fgetc(f);
  uint8_t*rgb=malloc(w*h*3);if(fread(rgb,3,w*h,f)!=(size_t)w*h)return 1;fclose(f);
  img=malloc(w*h*4);out=calloc(1,w*h);
  for(int i=0;i<w*h;i++){img[4*i]=rgb[3*i+2];img[4*i+1]=rgb[3*i+1];img[4*i+2]=rgb[3*i];img[4*i+3]=0;}
  int rep=c>4?atoi(v[4]):1,nh=c>5?atoi(v[5]):1;
  for(int r=0;r<rep;r++){pthread_t t[8];atomic_store(&sig,0);double a=ahora();
    for(int i=0;i<nh;i++)pthread_create(t+i,0,hilo,0);
    for(int i=0;i<nh;i++)pthread_join(t[i],0);
    printf("%.2f ms\n",(ahora()-a)*1e3);}
  f=fopen(v[2],"wb");fwrite("DSCF",1,4,f);fwrite(dscr_pps,1,128,f);fwrite(out,1,w*h,f);fclose(f);
  if(c>3&&v[3][0]!='-'){dscr*s=dscr_new();static uint8_t tmp[1920*8];
    for(int i=0;i<270;i++){uint8_t*d=rgb+(i/2)*8*3840*3+(i&1)*1920*3;
      if(!dscr_slice(s,img+(i/2)*8*3840*4+(i&1)*1920*4,3840*4,tmp,1920)){for(int v=0;v<8;v++)memset(d+v*3840*3,0,1920*3);continue;}
      dscr_recon(s,rgb+(i/2)*8*3840*3+(i&1)*1920*3,3840*3);}
    f=fopen(v[3],"wb");fprintf(f,"P6\n%d %d\n255\n",w,h);fwrite(rgb,3,w*h,f);fclose(f);}
}
