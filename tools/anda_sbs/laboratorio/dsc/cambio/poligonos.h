/* Memoria compartida entre la app de ANDA (pantalla_falsa.c) y quien dibuja en las gafas (presentador.c). */
#pragma once
#include <stdatomic.h>
#include <stdint.h>
#include <unistd.h>
#include <time.h>
#include <sys/syscall.h>
#include <linux/futex.h>
enum { MAX_POL=160, MAX_VER=16 };
typedef struct { int32_t n; float c[4]; float xy[2*MAX_VER]; } poligono;       /* NDC, color con opacidad */
typedef struct { uint64_t t_ns; int32_t n; poligono p[MAX_POL]; } cuadro;       /* t_ns: instante de la pose */
typedef struct { atomic_uint seq, pedido; cuadro c[3]; } compartida;            /* vigente: c[seq%3] */
static inline uint64_t ahora_ns(void){struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);return t.tv_sec*1000000000ull+t.tv_nsec;}
/* Espera a que *a deje de valer v. Devuelve 0 si vence el plazo. */
static inline int esperar(atomic_uint*a,unsigned v,int ms){
  const uint64_t fin=ahora_ns()+ms*1000000ull;
  while(atomic_load(a)==v){
    const uint64_t h=ahora_ns();if(h>=fin)return 0;
    struct timespec t={(fin-h)/1000000000ull,(fin-h)%1000000000ull};
    syscall(SYS_futex,a,FUTEX_WAIT,v,&t,0,0);
  }
  return 1;
}
static inline void avisar(atomic_uint*a){atomic_fetch_add(a,1);syscall(SYS_futex,a,FUTEX_WAKE,1,0,0,0);}
