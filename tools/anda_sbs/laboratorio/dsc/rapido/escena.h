/* Escena de prueba: líneas transversales verdes con suavizado que avanzan y cabecean, una vista por ojo. */
#pragma once
#include <stdint.h>
#include <string.h>
#include <math.h>
typedef struct { int y0,y1; } banda;   /* filas tocadas, [y0,y1) */
static banda escena(uint8_t*img,int paso,int ojo,float t,int dx,banda antes){
  banda b={1080,0};
  for(int y=antes.y0;y<antes.y1;y++)memset(img+y*paso+ojo*7680,0,7680);
  const float roll=0.03f*sinf(t*1.3f),cab=25*sinf(t*2.1f),fase=fmodf(t*0.5f,1.f);
  for(int i=0;i<6;i++){
    float z=1.2f+(i+1-fase)*0.75f,yc=430+780/z+cab,w=780/z*1.3f,g=26/z;
    if(yc>1120)continue;
    int x0=(int)fmaxf(0,960+dx/z-w),x1=(int)fminf(1920,960+dx/z+w);
    float m=roll,ya=yc+m*(x0-960),yb=yc+m*(x1-960);
    int r0=(int)floorf(fminf(ya,yb)-g)-1,r1=(int)ceilf(fmaxf(ya,yb)+g)+2;
    if(r0<0)r0=0;
    if(r1>1080)r1=1080;
    for(int y=r0;y<r1;y++){
      uint32_t*p=(uint32_t*)(img+y*paso)+ojo*1920;
      float s=y+.5f-yc+m*960;                    /* distancia vertical al eje: s-m*x */
      for(int x=x0;x<x1;x++){
        float a=g+.5f-fabsf(s-m*x);
        if(a<=0)continue;
        int v=a>=1?255:(int)(a*255);
        p[x]=(uint32_t)(v*70/255)|(uint32_t)v<<8;
      }
    }
    if(r0<b.y0)b.y0=r0;
    if(r1>b.y1)b.y1=r1;
  }
  if(b.y1<b.y0)b.y0=b.y1=0;
  return b;
}
