/* Dibuja en las gafas los polígonos de ANDA: 1080p corriente (2D) o una vista por ojo con su perfil, comprimida en DSC (3D).
 * Sólo se redibujan y codifican las franjas que cambian. */
#include "poligonos.h"
#include "rapido/dscr.h"
#include <errno.h>
#include <math.h>
#include <poll.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#ifdef __ARM_NEON
#include <arm_neon.h>
#endif
int drmModePageFlip(int,uint32_t,uint32_t,uint32_t,void*);
enum { AN=3840, AL=1080, OJO=1920, FR=135 };
typedef struct { int ver; float a,b,x,y; } vista;        /* ver, escala·cos, escala·sen, desplazamiento */
typedef struct { int16_t x0,x1; } tramo;                 /* x0<x1 si la franja tiene algo */
typedef struct { double fotogramas,codificar_ms,latencia_ms,latencia_max_ms,periodo_ms,error,franjas,tarde; } medidas;
static compartida*m;static uint32_t*img;static uint8_t*dsc;
static tramo act[2][FR],ant[2][FR];static uint8_t sucia[2][FR];static int ntar;static atomic_int turno;
static vista vis[2];static pthread_mutex_t cer=PTHREAD_MUTEX_INITIALIZER;static int nuevo_perfil;
static struct { int fd;uint32_t crtc,fb[2];uint8_t*mem[2];int paso[2];int n,tres,hilos,min_ms; } g;
#define REFRESCO 16743000ull                              /* ns, señal por ojo */
static atomic_int cada=1;static uint64_t t_listo;       /* 1 = cada refresco (60 Hz), 2 = uno sí y otro no (30 Hz) */
static medidas md;static atomic_int fin,salir,quieto;static pthread_t hp,hs[4];static pthread_barrier_t b0,b1;static dscr*cod[4];

static void poli(const poligono*p,const vista*v,int o){
  float x[MAX_VER],y[MAX_VER],lo=1e9,hi=-1e9;int n=p->n;
  for(int i=0;i<n;i++){
    const float u=p->xy[2*i]*960,w=-p->xy[2*i+1]*540;
    x[i]=960+v->x+v->a*u-v->b*w;y[i]=540+v->y+v->b*u+v->a*w;
  }
  if(n==2){                                             /* línea de 1,5 px como un rectángulo */
    float dx=x[1]-x[0],dy=y[1]-y[0],l=hypotf(dx,dy);if(l<.01f)return;
    dx*=.75f/l;dy*=.75f/l;
    const float X[2]={x[0],x[1]},Y[2]={y[0],y[1]};
    x[0]=X[0]-dy;y[0]=Y[0]+dx;x[1]=X[1]-dy;y[1]=Y[1]+dx;x[2]=X[1]+dy;y[2]=Y[1]-dx;x[3]=X[0]+dy;y[3]=Y[0]-dx;n=4;
  }
  for(int i=0;i<n;i++){
    if(!isfinite(x[i])||!isfinite(y[i]))return;
    if(y[i]<lo)lo=y[i];
    if(y[i]>hi)hi=y[i];
  }
  if(hi<=0||lo>=AL)return;
  const int r0=lo<=0?0:(int)ceilf(lo-.5f),r1=hi>=AL?AL:(int)ceilf(hi-.5f);
  const float k=p->c[3]<0?0:p->c[3]>1?1:p->c[3];const int q=(int)(k*256+.5f);
  const int R=(int)(p->c[0]*k*255+.5f),G=(int)(p->c[1]*k*255+.5f),B=(int)(p->c[2]*k*255+.5f);
  const uint32_t c=R<<16|G<<8|B;
  for(int f=r0;f<r1;f++){
    const float yc=f+.5f;float iz=1e9,de=-1e9;
    for(int i=0,j=n-1;i<n;j=i++)if((y[i]<=yc)!=(y[j]<=yc)){
      const float t=x[i]+(yc-y[i])*(x[j]-x[i])/(y[j]-y[i]);
      if(t<iz)iz=t;
      if(t>de)de=t;
    }
    if(de<=0||iz>=OJO)continue;
    const int a=iz<=0?0:(int)ceilf(iz-.5f),b=de>=OJO?OJO:(int)ceilf(de-.5f);
    if(a>=b)continue;
    uint32_t*d=img+f*AN+o*OJO;
    for(int i=a;i<b;i++){
      const uint32_t e=d[i];
      d[i]=!e?c:c+((((e&0xff00ff)*(256-q))>>8&0xff00ff)|(((e&0xff00)*(256-q))>>8&0xff00));
    }
    tramo*t=&act[o][f/8];
    if(t->x0>=t->x1)*t=(tramo){a,b};
    else{if(a<t->x0)t->x0=a;if(b>t->x1)t->x1=b;}
  }
}
static uint16_t lista[270];
static void trabajo(int h){
  int i;while((i=atomic_fetch_add(&turno,1))<ntar){
    const int f=lista[i]/2*8,o=lista[i]%2*OJO;
    dscr_slice(cod[h],(const uint8_t*)(img+f*AN+o),AN*4,dsc+f*AN+o,AN);
  }
}
static void*obrero(void*x){
  const int h=(int)(intptr_t)x;
  for(;;){pthread_barrier_wait(&b0);if(atomic_load(&salir))return 0;trabajo(h);pthread_barrier_wait(&b1);}
}
static void copiar(int f,uint8_t*fb,int paso){           /* una franja al búfer oculto */
  for(int y=f*8;y<f*8+8;y++){
    uint32_t*q=(uint32_t*)(fb+y*paso);
    if(!g.tres){memcpy(q,img+y*AN,OJO*4);continue;}
    const uint8_t*p=dsc+y*AN;int x=0;
#ifdef __ARM_NEON
    for(;x<1280;x+=16,p+=48){uint8x16x3_t t=vld3q_u8(p);vst4q_u8((uint8_t*)(q+x),((uint8x16x4_t){{t.val[2],t.val[1],t.val[0],vdupq_n_u8(0)}}));}
#endif
    for(;x<1280;x++,p+=3)q[x]=p[0]<<16|p[1]<<8|p[2];
  }
}
/* Dibuja c (o negro si es nulo) y deja listas las franjas sucias. Devuelve cuántas cambian. */
static int dibujar(const cuadro*c,int todo){
  vista v[2];pthread_mutex_lock(&cer);memcpy(v,vis,sizeof v);nuevo_perfil=0;pthread_mutex_unlock(&cer);
  if(!g.tres){v[0]=(vista){1,1,0,0,0};v[1].ver=0;}
  for(int o=0;o<2;o++)for(int f=0;f<FR;f++){
    const tramo t=act[o][f];
    if(t.x0<t.x1)for(int y=f*8;y<f*8+8;y++)memset(img+y*AN+o*OJO+t.x0,0,(t.x1-t.x0)*4);
    ant[o][f]=t;act[o][f]=(tramo){0,0};
  }
  if(c)for(int o=0;o<2;o++)if(v[o].ver)for(int i=0;i<c->n;i++)poli(&c->p[i],&v[o],o);
  ntar=0;
  for(int f=0;f<FR;f++)for(int o=0;o<2;o++)
    if(todo||act[o][f].x0<act[o][f].x1||ant[o][f].x0<ant[o][f].x1){lista[ntar++]=2*f+o;sucia[0][f]=sucia[1][f]=1;}
  atomic_store(&turno,0);
  if(g.tres&&ntar){if(g.hilos>1)pthread_barrier_wait(&b0);trabajo(0);if(g.hilos>1)pthread_barrier_wait(&b1);}
  return ntar;
}
static int mostrar(void){
  const int k=g.n^1;
  for(int f=0;f<FR;f++)if(sucia[k][f]){copiar(f,g.mem[k],g.paso[k]);sucia[k][f]=0;}
  t_listo=ahora_ns();
  if(g.fd<0){const uint64_t T=REFRESCO;usleep((T-ahora_ns()%T)/1000);g.n=k;return 0;}    /* ensayo sin vídeo: vsync simulado */
  for(int i=0;drmModePageFlip(g.fd,g.crtc,g.fb[k],1,0);i++){if(errno!=EBUSY||i>60)return errno?errno:EIO;usleep(1000);}
  struct pollfd p={g.fd,POLLIN,0};char e[512];
  if(poll(&p,1,200)<=0||read(g.fd,e,sizeof e)<=0)return ETIMEDOUT;
  g.n=k;return 0;
}
static void*principal(void*x){
  (void)x;unsigned visto=atomic_load(&m->seq)-1;uint64_t ult=ahora_ns(),previo=0,coste=0;int lleno=0,r=0;static cuadro c;
  if(dibujar(0,1))r=mostrar();
  while(!r&&!atomic_load(&fin)){
    if(atomic_load(&quieto)){usleep(5000);ult=ahora_ns();continue;}
    /* Sólo vale lo calculado después de pedirlo; lo anterior, únicamente si no llega nada más (p. ej. el último negro). */
    const unsigned base=atomic_load(&m->seq);const uint64_t tp=ahora_ns();avisar(&m->pedido);
    const int hay=esperar(&m->seq,base,50)||atomic_load(&m->seq)!=visto;int n;
    const uint64_t t0=ahora_ns();
    if(hay){
      unsigned s;do{s=atomic_load(&m->seq);c=m->c[s%3];}while(atomic_load(&m->seq)-s>1);
      visto=s;ult=t0;
      /* Una imagen vieja (menú, pausa) no se enseña nunca: sólo lo recién calculado. */
      const int vieja=(int64_t)(t0-c.t_ns)>200000000ll;
      n=dibujar(vieja?0:&c,0);lleno=!vieja&&c.n>0;
    }else if(lleno&&t0-ult>250000000ull){n=dibujar(0,0);lleno=0;}   /* ANDA no responde: negro */
    else if(lleno&&nuevo_perfil)n=dibujar(&c,0);
    else continue;
    const uint64_t t1=ahora_ns();
    if(!n){usleep(15000);continue;}
    if((r=mostrar()))break;
    const uint64_t t2=ahora_ns();
    if(hay&&lleno){
      pthread_mutex_lock(&cer);const double l=(t2-c.t_ns)*1e-6;
      md.fotogramas++;md.codificar_ms+=(t1-t0)*1e-6;md.latencia_ms+=l;if(l>md.latencia_max_ms)md.latencia_max_ms=l;
      if(previo){md.periodo_ms+=(t2-previo)*1e-6;md.tarde+=t2-previo>atomic_load(&cada)*REFRESCO+REFRESCO/2;}
      md.franjas+=n;pthread_mutex_unlock(&cer);previo=t2;
    }else previo=0;
    const int cd=atomic_load(&cada);
    if(cd>1&&hay){                                       /* pedir la pose lo más tarde posible: menos CPU sin sumar retardo */
      const uint64_t w=t_listo-tp;coste=w>coste?w:(coste*19+w)/20;
      const uint64_t q=t2+cd*REFRESCO,r=coste+5000000ull,h=ahora_ns();
      if(q>r+h)usleep((q-r-h)/1000);
    }
    if(g.min_ms){const uint64_t h=ahora_ns(),q=t0+g.min_ms*1000000ull;if(h<q)usleep((q-h)/1000);}
  }
  if(!r&&dibujar(0,0))r=mostrar();                       /* se entrega en negro */
  md.error=r;return 0;
}
void pres_perfil(int o,int ver,double x,double y,double e,double giro){
  const double r=giro*M_PI/180;pthread_mutex_lock(&cer);
  vis[o]=(vista){ver,(float)(e*cos(r)),(float)(e*sin(r)),(float)x,(float)y};nuevo_perfil=1;pthread_mutex_unlock(&cer);
}
int pres_iniciar(void*comp,int fd,uint32_t crtc,uint32_t fa,uint32_t fb,void*ma,void*mb,int pa,int pb,int visible,int tres,int hilos,int min_ms){
  m=comp;g.fd=fd;g.crtc=crtc;g.fb[0]=fa;g.fb[1]=fb;g.mem[0]=ma;g.mem[1]=mb;g.paso[0]=pa;g.paso[1]=pb;g.n=visible;g.tres=tres;g.hilos=hilos;g.min_ms=min_ms;
  if(!img)img=malloc(AN*AL*4),dsc=malloc(AN*AL);
  memset(img,0,AN*AL*4);memset(act,0,sizeof act);memset(&md,0,sizeof md);fin=salir=0;
  for(int i=0;i<4;i++)if(!cod[i])cod[i]=dscr_new();
  if(hilos>1){pthread_barrier_init(&b0,0,hilos);pthread_barrier_init(&b1,0,hilos);for(int i=1;i<hilos;i++)pthread_create(&hs[i],0,obrero,(void*)(intptr_t)i);}
  return pthread_create(&hp,0,principal,0);
}
void pres_cada(int n){atomic_store(&cada,n<1?1:n);}
/* Devuelve el búfer que queda visible. */
int pres_parar(void){
  fin=1;pthread_join(hp,0);
  if(g.hilos>1){salir=1;pthread_barrier_wait(&b0);for(int i=1;i<g.hilos;i++)pthread_join(hs[i],0);pthread_barrier_destroy(&b0);pthread_barrier_destroy(&b1);}
  return g.n;
}
void pres_medidas(medidas*d,int cero){pthread_mutex_lock(&cer);*d=md;if(cero){const double e=md.error;memset(&md,0,sizeof md);md.error=e;}pthread_mutex_unlock(&cer);}
const void*pres_img(void){return img;}
const void*pres_dsc(void){return dsc;}

/* Marcha simulada para las pruebas: líneas cada 33 cm, caminando y moviendo la cabeza. Hace el papel de la app. */
static atomic_int sim;static compartida*real;static pthread_t hsim;
static void*simular(void*x){
  compartida*k=x;unsigned visto=0;const uint64_t t0=ahora_ns();
  while(atomic_load(&sim)){
    cuadro*q=&k->c[(atomic_load(&k->seq)+1)%3];q->n=0;q->t_ns=ahora_ns();
    const float t=(q->t_ns-t0)*1e-9f,cab=.55f+.05f*sinf(t*6),lad=.04f*sinf(t*3),fase=fmodf(t*.5f,.33f),f=960/tanf(23*M_PI/180);
    for(int i=1;i<9;i++){
      const float z=.33f*i+.2f-fase;poligono*p=&q->p[q->n];int bien=1;
      const float X[4]={-.3f,.3f,.3f,-.3f},Z[4]={z,z,z+.04f,z+.04f};
      for(int j=0;j<4;j++){
        const float pz=Z[j]*cosf(cab)+1.5f*sinf(cab),py=Z[j]*sinf(cab)-1.5f*cosf(cab);   /* ojos a 1,5 m */
        const float px=X[j]+lad,g=.02f*sinf(t*3);
        if(pz<.15f)bien=0;
        p->xy[2*j]=(f*(px-g*py)/pz)/960;p->xy[2*j+1]=(f*(py+g*px)/pz)/540;
      }
      if(!bien)continue;
      p->n=4;p->c[0]=0;p->c[1]=.9f;p->c[2]=.25f;p->c[3]=.9f;q->n++;
    }
    avisar(&k->seq);esperar(&k->pedido,visto,50);visto=atomic_load(&k->pedido);
    if(real)avisar(&real->pedido);                        /* la app de verdad trabaja al mismo ritmo, al lado */
  }
  return 0;
}
void pres_junto(void*k){real=k;}
void pres_simular(void*k,int on){if(on){sim=1;pthread_create(&hsim,0,simular,k);}else{sim=0;pthread_join(hsim,0);}}
void pres_congelar(int on){quieto=on;}     /* sólo para comparar en las pruebas */
int pres_visible(void){return g.n;}
