/* CRC DisplayPort de un PPM (P6, 8 bits): poli 0x8005, 16 bits por píxel (valor<<8), inicio 0.
 * Uso: crcimg imagen.ppm [x ancho]   → R G B */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
int main(int c,char**v){
 int w,h,m;FILE*f=fopen(v[1],"rb");
 if(!f||fscanf(f,"P6 %d %d %d",&w,&h,&m)!=3||m!=255)return 1;
 fgetc(f);
 int x0=c>2?atoi(v[2]):0,n=c>3?atoi(v[3]):w-x0;
 if(x0<0||n<1||x0+n>w)return 1;
 uint8_t*l=malloc(3*w);uint16_t T[256],r[3]={0,0,0};
 for(int i=0;i<256;i++){uint16_t q=i<<8;for(int j=0;j<8;j++)q=q&0x8000?(q<<1)^0x8005:q<<1;T[i]=q;}
 for(int y=0;y<h;y++){if(fread(l,3,w,f)!=(size_t)w)return 1;
  for(int x=x0;x<x0+n;x++)for(int k=0;k<3;k++){r[k]=(r[k]<<8)^T[(r[k]>>8)^l[3*x+k]];r[k]=(r[k]<<8)^T[r[k]>>8];}}
 printf("%d %d %d\n",r[0],r[1],r[2]);
}
