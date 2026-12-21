/* anim [fotogramas] [hilos]: animación completa, codificando sólo los slices que cambian. Mide, sin tocar el vídeo. */
#include "dscr.h"
#include "escena.h"
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <pthread.h>
#include <stdatomic.h>
#ifdef __APPLE__   /* sólo para comprobar bits en el Mac, un hilo */
typedef int pthread_barrier_t;
#define pthread_barrier_init(a,b,c)
#define pthread_barrier_wait(a)
#endif
static uint8_t*img,*out;static atomic_int sig;static uint8_t activo[135][2];static int NH;static pthread_barrier_t b0,b1;static int fin;
static double ms(clockid_t c){struct timespec t;clock_gettime(c,&t);return t.tv_sec*1e3+t.tv_nsec*1e-6;}
static void trabajo(dscr*s){int i;
  while((i=atomic_fetch_add(&sig,1))<270){int f=i/2,o=i&1;uint8_t*d=out+f*8*3840+o*1920;
    if(activo[f][o])dscr_slice(s,img+f*8*3840*4+o*7680,3840*4,d,3840);}}
static void*hilo(void*x){dscr*s=dscr_new();(void)x;for(;;){pthread_barrier_wait(&b0);if(fin)break;trabajo(s);pthread_barrier_wait(&b1);}dscr_free(s);return 0;}
static int cmpd(const void*a,const void*b){double x=*(double*)a-*(double*)b;return x<0?-1:x>0;}
int main(int c,char**v){
  int n=c>1?atoi(v[1]):120;NH=c>2?atoi(v[2]):1;
  img=calloc(3840*4,1080);out=calloc(3840,1080);dscr*s=dscr_new();pthread_t t;double*d=malloc(n*8),dib=0,cpu=0;int act=0;
  pthread_barrier_init(&b0,0,NH);pthread_barrier_init(&b1,0,NH);
  for(int i=1;i<NH;i++)pthread_create(&t,0,hilo,0);
  for(int i=0;i<270;i++)dscr_slice(s,img,3840*4,out+(i/2)*8*3840+(i&1)*1920,3840);
  banda p[2]={{0,0},{0,0}};
  for(int f=0;f<n;f++){double a=ms(CLOCK_MONOTONIC);
    for(int o=0;o<2;o++){banda q=escena(img,3840*4,o,f/60.f,o?-18:18,p[o]);
      for(int k=0;k<135;k++)activo[k][o]=(8*k<q.y1&&8*k+8>q.y0)||(8*k<p[o].y1&&8*k+8>p[o].y0);
      p[o]=q;}
    for(int k=0;k<270;k++)act+=activo[k/2][k&1];
    double e=ms(CLOCK_MONOTONIC),pc=ms(CLOCK_PROCESS_CPUTIME_ID);dib+=e-a;
    atomic_store(&sig,0);if(NH>1)pthread_barrier_wait(&b0);trabajo(s);if(NH>1)pthread_barrier_wait(&b1);
    d[f]=ms(CLOCK_MONOTONIC)-e;cpu+=ms(CLOCK_PROCESS_CPUTIME_ID)-pc;}
  fin=1;if(NH>1)pthread_barrier_wait(&b0);
  double m=0;for(int i=0;i<n;i++)m+=d[i];
  qsort(d,n,8,cmpd);
  printf("%d hilos: DSC media %.2f ms, p50 %.2f, p95 %.2f, max %.2f | CPU %.2f ms/fotograma | %.0f slices | dibujo de prueba %.2f ms\n",NH,m/n,d[n/2],d[n*95/100],d[n-1],cpu/n,(double)act/n,dib/n);
  if(c>3){FILE*g=fopen(v[3],"wb");fwrite("DSCF",1,4,g);fwrite(dscr_pps,1,128,g);fwrite(out,3840,1080,g);fclose(g);
    g=fopen(v[4],"wb");fprintf(g,"P6\n3840 1080\n255\n");for(int i=0;i<3840*1080;i++){fputc(img[4*i+2],g);fputc(img[4*i+1],g);fputc(img[4*i],g);}fclose(g);}
}
