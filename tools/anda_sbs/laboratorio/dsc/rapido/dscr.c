#include "dscr.h"
#include <arm_neon.h>
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#define LIKELY(x) __builtin_expect(!!(x),1)
#define UNLIKELY(x) __builtin_expect(!!(x),0)
enum { G=DSCR_W/3, NG=G*DSCR_H, P=DSCR_PAD, S=1984, HB=S-40, RCM=8192 };

const uint8_t dscr_pps[128]={
0x11,0x00,0x00,0x89,0x10,0x80,0x04,0x38,0x0f,0x00,0x00,0x08,0x07,0x80,0x07,0x80,
0x02,0x00,0x04,0xc0,0x00,0x20,0x01,0x1e,0x00,0x1a,0x00,0x0c,0x0d,0xb7,0x03,0x94,
0x18,0x00,0x10,0xf0,0x03,0x0c,0x20,0x00,0x06,0x0b,0x0b,0x33,0x0e,0x1c,0x2a,0x38,
0x46,0x54,0x62,0x69,0x70,0x77,0x79,0x7b,0x7d,0x7e,0x01,0x02,0x01,0x00,0x09,0x40,
0x09,0xbe,0x19,0xfc,0x19,0xfa,0x19,0xf8,0x1a,0x38,0x1a,0x78,0x1a,0xb6,0x2a,0xf6,
0x2b,0x34,0x2b,0x74,0x3b,0x74,0x6b,0xf4};

static inline int iabs(int x){return x<0?-x:x;}
static inline int imin(int a,int b){return a<b?a:b;}
static inline int imax(int a,int b){return a>b?a:b;}
static const int8_t QL[2][16]={{0,0,0,1,1,2,2,3,3,4,4,5,5,5,6,7},{0,1,2,2,3,3,4,4,5,5,6,6,7,8,8,8}};
static const int TH[14]={896,1792,2688,3584,4480,5376,6272,6720,7168,7616,7744,7872,8000,8064};
static const int8_t QMIN[15]={0,0,1,1,3,3,3,3,3,3,5,5,5,7,13};
static const int8_t QMAX[15]={4,4,5,6,7,7,7,8,9,10,11,12,13,13,15};
static const int8_t BOF[15]={2,0,0,-2,-4,-6,-8,-8,-8,-10,-10,-12,-12,-12,-12};

/* Parte del control de tasa que no depende de la imagen, por grupo. */
typedef struct { int16_t thr; uint8_t scale,rem,force; int8_t bpg; } rcs;
static rcs RC[NG];
/* Constantes de cuantización por qp, un carril por componente. */
typedef struct { int16_t ql[4],nql[4],off[4],hq[4]; } qps;
static qps QP[16] __attribute__((aligned(32)));
static uint8_t RNG[RCM+1];   /* rango según lleno del modelo + 8192 */
enum { MM=16, NMEMO=4096, CAP=416 };
/* Ventanas de MM grupos en las que el control de tasa es uniforme: límites para comprobarlo. */
typedef struct { int16_t tmin,tmax; uint8_t smin,smax,uni; } ven;   /* uni: grupos seguidos con las mismas constantes */
static ven VE[NG];
/* Resultado de codificar MM grupos planos a partir de un estado: es función sólo de la clave. */
typedef struct {
  uint32_t k[4];
  uint32_t s[3]; int16_t dfull,dmin,dmax; uint8_t nb[3];  /* estado final y bits por flujo */
  uint8_t cum[3][MM];                           /* bits acumulados antes de cada grupo */
  uint64_t b[3][4];                             /* bits alineados a la izquierda */
  uint8_t emp;
} memo;
struct dscr {
  /* Todo con el mismo paso S entre componentes: un solo puntero base por plano. */
  uint16_t org[DSCR_H][3][S] __attribute__((aligned(64)));
  uint16_t rec[DSCR_H][3][S] __attribute__((aligned(64)));
  uint16_t hist[3][S];
  uint8_t on[DSCR_H][DSCR_W/16+2],rn[DSCR_H][DSCR_W/16+2];  /* bloques de 16 px que ahora contienen negro en org y rec */
  uint8_t sub[3][DSCR_BYTES*3+64];   /* margen: el caso peor de un componente */
  uint8_t ord[4096];
  memo mm[NMEMO];
  unsigned turno;
};
dscr *dscr_new(void){void*p=0;return posix_memalign(&p,64,sizeof(dscr))?0:memset(p,0,sizeof(dscr));}
void dscr_free(dscr*s){free(s);}

static void __attribute__((constructor)) tablas(void){
  int scale=0,cnt=0,inc_on=0,frac=0,x=6144,clampon=0,pc=0,prevpc=0,chunk=0,cpt=0;
  for(int g=0;g<NG;g++){
    int v=g/G,inc;
    RC[g].force= chunk+24+8>DSCR_CHUNK*8 ? 2 : pc>=512 ? 1 : 0;
    if(!g){scale=32;cnt=1;}
    else if(!v&&scale>8){if(++cnt>=26){cnt=0;scale--;}}
    else if(inc_on){if(++cnt>=286){cnt=0;scale++;}}
    RC[g].bpg=v?-(3511>>11):12;
    inc=v?3511:-(12<<11);
    if(pc<512){int n=pc?pc-prevpc:3;if(n>512-pc)n=512-pc;inc-=(128*n)<<7;}
    else if(!inc_on&&v&&x>0){scale=9;cnt=0;inc_on=1;}
    prevpc=pc;
    inc+=916;frac+=inc;x+=frac>>11;frac&=2047;
    if(x<4336)clampon=1;
    if(clampon&&x>4336)x=4336;
    RC[g].scale=scale;RC[g].thr=x-RCM;
    int rem=0;
    for(int i=0;i<3;i++)if(++pc>=512){rem+=8;chunk+=8;if(++cpt>=DSCR_W){cpt=0;chunk=0;}}
    RC[g].rem=rem;
  }
  for(int q=0;q<16;q++)for(int c=0;c<4;c++){
    int l=QL[c>0][q];QP[q].ql[c]=l;QP[q].nql[c]=-l;QP[q].off[c]=l?(1<<(l-1))-1:0;QP[q].hq[c]=(1<<l)>>1;}
  for(int g=0;g<NG;g++){
    const rcs*k0=&RC[g];
    ven*w=&VE[g];w->tmin=w->tmax=k0->thr;w->smin=w->smax=k0->scale;w->uni=0;
    int mismo=1;
    for(int i=0;i<MM&&g+i<NG;i++){const rcs*k=&RC[g+i];
      w->tmin=imin(w->tmin,k->thr);w->tmax=imax(w->tmax,k->thr);
      w->smin=imin(w->smin,k->scale);w->smax=imax(w->smax,k->scale);
      if(k->force!=k0->force||k->rem!=24||k->bpg!=k0->bpg)mismo=0;
      w->uni+=mismo;}
  }
  for(int m=-RCM;m<=0;m++){int i=14;for(;i>0;i--)if(m>TH[i-1]-RCM)break;RNG[m+RCM]=i;}
}

typedef struct { uint64_t acc; int n; uint8_t*p; } bw;
static inline __attribute__((always_inline)) void bw_put(bw*b,uint64_t v,int n){
  uint64_t a=(b->acc<<n)|v; int c=b->n+n;
  if(LIKELY(c)){uint64_t o=__builtin_bswap64(a<<(64-c));memcpy(b->p,&o,8);}
  b->p+=c>>3;b->n=c&7;b->acc=a&0xff;
}

static inline int clampi(int x,int lo,int hi){return x<lo?lo:x>hi?hi:x;}
static inline int lg(int v){return v?32-__builtin_clz(v):0;}
static inline int quant(int e,int q,int off){return e>0?(e+off)>>q:-((off-e)>>q);}

/* 0 no plano, 1 algo plano, 2 muy plano. x es la posición de referencia del modelo. */
static inline int flat1(const uint16_t*o,int x,int ty,int tc){
  const uint16x4_t lim=vset_lane_u16(ty,vdup_n_u16(tc),0),dos=vdup_n_u16(2);
  uint16x4_t a=vld1_u16(o+0*S+x),b=vld1_u16(o+1*S+x),c=vld1_u16(o+2*S+x);
  for(int i=0;;i++){
    uint16x4_t mx=vpmax_u16(vpmax_u16(a,b),vpmax_u16(c,c)),mn=vpmin_u16(vpmin_u16(a,b),vpmin_u16(c,c));
    uint16x4_t d=vsub_u16(mx,mn);
    uint64_t m=vget_lane_u64(vreinterpret_u64_u16(vcgt_u16(d,dos)),0);
    if(!m)return 2;
    if(!vget_lane_u64(vreinterpret_u64_u16(vcgt_u16(d,lim)),0))return 1;
    if(i)return 0;
    /* segunda ventana: x+1..x+6, plegada a cuatro carriles en máximo y mínimo */
    uint16x4_t a0=vld1_u16(o+0*S+x+1),a1=vld1_u16(o+0*S+x+3),b0=vld1_u16(o+1*S+x+1),b1=vld1_u16(o+1*S+x+3),c0=vld1_u16(o+2*S+x+1),c1=vld1_u16(o+2*S+x+3);
    mx=vpmax_u16(vpmax_u16(vmax_u16(a0,a1),vmax_u16(b0,b1)),vpmax_u16(vmax_u16(c0,c1),c1));
    mn=vpmin_u16(vpmin_u16(vmin_u16(a0,a1),vmin_u16(b0,b1)),vpmin_u16(vmin_u16(c0,c1),c1));
    mx=vset_lane_u16(0,mx,3);mn=vset_lane_u16(0,mn,3);
    d=vsub_u16(mx,mn);
    if(!vget_lane_u64(vreinterpret_u64_u16(vcgt_u16(d,dos)),0))return 2;
    return !vget_lane_u64(vreinterpret_u64_u16(vcgt_u16(d,lim)),0);
  }
}

static inline void negro16(uint16_t*d){
  for(int c=0;c<3;c++){uint16x8_t k=vdupq_n_u16(c?256:0);vst1q_u16(d+c*S,k);vst1q_u16(d+c*S+8,k);}
}
static void entrada(dscr*s,const uint8_t*src,int paso){
  for(int v=0;v<DSCR_H;v++,src+=paso){
    uint16_t*Y=s->org[v][0]+P,*Co=s->org[v][1]+P,*Cg=s->org[v][2]+P;
    for(int x=0;x<DSCR_W;x+=16){
      uint32x4x4_t z=vld1q_u32_x4((const uint32_t*)(src+4*x));
      uint32x4_t zz=vshlq_n_u32(vorrq_u32(vorrq_u32(z.val[0],z.val[1]),vorrq_u32(z.val[2],z.val[3])),8);
      uint64x2_t zd=vreinterpretq_u64_u32(zz);
      if(!(vgetq_lane_u64(zd,0)|vgetq_lane_u64(zd,1))){
        if(!s->on[v][x>>4]){s->on[v][x>>4]=1;negro16(Y+x);}
        continue;
      }
      s->on[v][x>>4]=0;
      uint8x16x4_t p=vld4q_u8(src+4*x);
      for(int h=0;h<2;h++){
        uint8x8_t B=h?vget_high_u8(p.val[0]):vget_low_u8(p.val[0]);
        uint8x8_t Gr=h?vget_high_u8(p.val[1]):vget_low_u8(p.val[1]);
        uint8x8_t R=h?vget_high_u8(p.val[2]):vget_low_u8(p.val[2]);
        int16x8_t b=vreinterpretq_s16_u16(vmovl_u8(B));
        int16x8_t co=vreinterpretq_s16_u16(vsubl_u8(R,B));
        int16x8_t t=vsraq_n_s16(b,co,1);
        int16x8_t cg=vsubq_s16(vreinterpretq_s16_u16(vmovl_u8(Gr)),t);
        int16x8_t y=vsraq_n_s16(t,cg,1);
        vst1q_u16(Y+x+8*h,vreinterpretq_u16_s16(y));
        vst1q_u16(Co+x+8*h,vreinterpretq_u16_s16(vaddq_s16(co,vdupq_n_s16(256))));
        vst1q_u16(Cg+x+8*h,vreinterpretq_u16_s16(vaddq_s16(cg,vdupq_n_s16(256))));
      }
    }
    for(int c=0;c<3;c++){uint16_t*o=s->org[v][c]+P;vst1q_u16(o+DSCR_W,vdupq_n_u16(o[DSCR_W-1]));}
  }
}

/* Mejor entrada ICH para un píxel; -1 si ninguna está dentro del error. */
static inline int ich1(const uint16x8_t h[3][4],int y,int co,int cg,int ey,int ec){
  uint16x8_t Yv=vdupq_n_u16(y),O=vdupq_n_u16(co),Q=vdupq_n_u16(cg),EY=vdupq_n_u16(ey),EC=vdupq_n_u16(ec);
  uint16x8_t sad[4],in=vdupq_n_u16(0),mn=vdupq_n_u16(0xffff);
  for(int i=0;i<4;i++){
    uint16x8_t a=vabdq_u16(h[0][i],Yv),b=vabdq_u16(h[1][i],O),c=vabdq_u16(h[2][i],Q);
    in=vorrq_u16(in,vandq_u16(vcleq_u16(a,EY),vcleq_u16(vmaxq_u16(b,c),EC)));
    sad[i]=vaddq_u16(vaddq_u16(b,c),vshlq_n_u16(a,1));
    mn=vminq_u16(mn,sad[i]);
  }
  if(!vmaxvq_u16(in))return -1;
  uint16x8_t m=vdupq_n_u16(vminvq_u16(mn));
  uint64_t z=vget_lane_u64(vreinterpret_u64_u8(vshrn_n_u16(vreinterpretq_u16_u8(vuzp1q_u8(vreinterpretq_u8_u16(vceqq_u16(sad[0],m)),vreinterpretq_u8_u16(vceqq_u16(sad[1],m)))),4)),0);
  if(z)return __builtin_ctzll(z)>>2;
  z=vget_lane_u64(vreinterpret_u64_u8(vshrn_n_u16(vreinterpretq_u16_u8(vuzp1q_u8(vreinterpretq_u8_u16(vceqq_u16(sad[2],m)),vreinterpretq_u8_u16(vceqq_u16(sad[3],m)))),4)),0);
  return 16+(__builtin_ctzll(z)>>2);
}

typedef struct {
  int full,stQp,prevQp,prevPQ,range,rcPrev;   /* control de tasa */
  int pred[3],left[3];
  int firstFlat,flatType,pFirstFlat,pFlatType;
  int ichSel;
  int shf[3];                                  /* bits en el registro del multiplexor */
  bw b[3];
  uint8_t*ord;
} est;

static inline __attribute__((always_inline)) void tasa(est*e,const rcs*k,int qp,int bits,int rc){
  e->full+=bits-k->rem;
  e->prevPQ=qp;
  const int lin=e->full+k->thr,mf=(k->scale*lin)>>3,sel=e->range;
  e->range=mf>0?14:mf<-RCM?0:RNG[mf+RCM];
  const int tgt=imax(0,24+BOF[sel]+k->bpg),lo=imax(0,tgt-3),hi=tgt+3;
  const int mn=QMIN[sel],pq=e->stQp,p2=e->prevQp;
  int st=pq;
  if(rc==3)st=imax(mn>>1,pq-1);
  else if(bits<lo&&rc<lo)st=imax(mn,pq-1);
  else if(e->full>=64&&bits>hi){
    const int cq=imax(pq,mn),up=imin(QMAX[sel],cq+((bits-tgt)>>1)),ed=rc*2<e->rcPrev*6;
    if(p2==cq)st=ed?up:cq;
    else if(p2<cq)st=ed&&cq<11?up:cq;
    else st=cq<11?up:cq;
  }
  if(lin>-172)st=15;
  e->rcPrev=rc;e->stQp=st;e->prevQp=pq;
}
/* Decisiones de zona plana del grupo g4 que empieza en x. */
static inline __attribute__((always_inline)) void planos(est*e,const uint16_t*o,int x,int g4,int qp){
  if(g4==3){
    e->pFirstFlat=-1;
    if(qp>=3&&qp<=12){
      int prev=e->firstFlat>=0,qf=imax(qp-4,0),ty=imax(2,1<<QL[0][qf]),tc=imax(2,1<<QL[1][qf]);
      for(int i=0;i<4;i++){
        int X=x+2+3*(i+1),t=X+1>=DSCR_W?0:flat1(o,X,ty,tc);
        if(!prev&&t){e->pFirstFlat=i;e->pFlatType=t-1;break;}
        prev=t;
      }
    }
  }else if(!g4){e->firstFlat=e->pFirstFlat;e->flatType=e->pFlatType;}
  if(e->firstFlat==g4&&qp<15)e->stQp=(!e->flatType||qp<7)?imax(e->stQp-4,0):1;
}
/* Píxeles desde x en los que el original vale K y la línea superior, hasta tres más allá, es constante (K2).
 * Con eso la predicción MAP da exactamente K. Múltiplo de 3. */
static inline int tramo(const dscr*s,const uint16_t*o,const uint16_t*p,int v,int x,const int K[3],const int K2[3]){
  uint16x8_t k[3],k2[3];for(int c=0;c<3;c++){k[c]=vdupq_n_u16(K[c]);k2[c]=vdupq_n_u16(K2[c]);}
  const int neg=K[0]==0&&K[1]==256&&K[2]==256&&(!v||(K2[0]==0&&K2[1]==256&&K2[2]==256));
  int i=x;
  for(;i<DSCR_W;i+=8){
    if(neg&&!(i&8)&&(i&15)<=(v?4:0)){    /* saltar bloques negros completos */
      const uint8_t*a=s->on[v],*b=s->rn[v?v-1:0];int j=i>>4,j0=j;
      while(j<DSCR_W/16&&a[j]&&(!v||b[j]))j++;
      if(j==DSCR_W/16){i=DSCR_W;break;}
      if(j>j0+1)i=16*j-(v?8:0);
    }
    uint16x8_t d=vdupq_n_u16(0);
    for(int c=0;c<3;c++){
      d=vorrq_u16(d,veorq_u16(vld1q_u16(o+c*S+i),k[c]));
      if(v)d=vorrq_u16(d,veorq_u16(vld1q_u16(p+c*S+i+3),k2[c]));
    }
    uint64_t m=vget_lane_u64(vreinterpret_u64_u8(vshrn_n_u16(vtstq_u16(d,d),4)),0);
    if(m){i+=__builtin_ctzll(m)>>3;break;}
  }
  i=imin(i,DSCR_W)-x;
  return i-i%3;
}
/* Codifica `nx` píxeles constantes: sin predicción ni búsqueda, el resultado es el mismo que el camino general. */
static int __attribute__((noinline)) plano_paso(est*E,uint8_t*tam,int*osc,const uint16_t*o,int g,int x,int nx,int primero,const int K[3]){
  est e=*E;int emp=0;
  static const int DEP[3]={8,9,9};
  for(const int ini=x,fin=x+nx;x<fin;x+=3,g++){
    const rcs*k=&RC[g];
    const int g4=g&3,qp=e.prevQp,q0=QL[0][qp],q1=QL[1][qp],qb0=QL[0][e.prevPQ],qb1=QL[1][e.prevPQ];
    if((x>ini||!primero)&&!e.ichSel)emp+=3;   /* la historia del grupo inicial ya está al día */
    planos(&e,o,x,g4,qp);
    uint64_t w0=0,w1,w2;int n0=0,n1,n2,rc;
    const int mpp=k->force&&e.full-(k->force==2?8:0)<21;
    if(g4==3&&qp>=3&&qp<=12){w0=e.pFirstFlat>=0;n0=1;}
    if(!g4&&e.firstFlat>=0){
      if(qp>=7){w0=e.flatType;n0=1;}else e.flatType=0;
      w0=w0<<2|e.firstFlat;n0+=2;
    }
    const int pi=e.ichSel;e.ichSel=0;
    const int a0=clampi(e.pred[0]+qb0-q0,0,7-q0),a1=clampi(e.pred[1]+qb1-q1,0,8-q1),a2=clampi(e.pred[2]+qb1-q1,0,8-q1);
    if(UNLIKELY(mpp)){
      uint64_t w[3]={w0,0,0};int n[3]={n0,0,0};const int a[3]={a0,a1,a2};
      for(int c=0;c<3;c++){
        const int ql=c?q1:q0,m=DEP[c]-ql,mp=m+!c-a[c],pf=m-a[c]+(c?0:pi);
        const uint32_t ma=(1u<<m)-1;
        const uint32_t t=((K[c]-(1<<(DEP[c]-1))-(K[c]&((1<<ql)-1)))>>ql)&ma;
        if(pf==mp){w[c]<<=mp;n[c]+=mp;}else{w[c]=w[c]<<(pf+1)|1;n[c]+=pf+1;}
        w[c]=((w[c]<<m|t)<<m|t)<<m|t;n[c]+=3*m;
        e.pred[c]=(2+4*m)>>2;
      }
      w0=w[0];w1=w[1];w2=w[2];n0=n[0];n1=n[1];n2=n[2];
      rc=3*(8-q0)+6*(9-q1)+3;
    }else{
      const int bp=3+3*(a0+a1+a2)-0+pi,bi=15+(pi?1:9-q0-a0);
      if(bi<bp){
        e.ichSel=1;rc=16;
        if(pi){w0=w0<<1|1;n0++;}else{int z=9-q0-a0;w0<<=z;n0+=z;}
        w0<<=5;n0+=5;w1=w2=0;n1=n2=5;
      }else{
        w0=(w0<<(1+pi)|1)<<(3*a0);n0+=1+pi+3*a0;
        w1=1ull<<(3*a1);n1=1+3*a1;w2=1ull<<(3*a2);n2=1+3*a2;
        e.pred[0]=e.pred[1]=e.pred[2]=0;rc=3;
      }
    }
    if(tam){tam[0]=n0;tam[1]=n1;tam[2]=n2;tam+=3;}
    bw_put(&e.b[0],w0,n0);bw_put(&e.b[1],w1,n1);bw_put(&e.b[2],w2,n2);
    if(e.shf[0]<36){*e.ord++=0;e.shf[0]+=48;}
    if(e.shf[1]<36){*e.ord++=1;e.shf[1]+=48;}
    if(e.shf[2]<36){*e.ord++=2;e.shf[2]+=48;}
    e.shf[0]-=n0;e.shf[1]-=n1;e.shf[2]-=n2;
    tasa(&e,k,qp,n0+n1+n2,rc);
    if(osc){int d=e.full-E->full;osc[0]=imin(osc[0],d);osc[1]=imax(osc[1],d);osc[2]|=e.range^E->range;}
  }
  *E=e;
  return emp;
}


static inline int rango(int scale,int lin){int m=(scale*lin)>>3;return m>0?14:m<-RCM?0:RNG[m+RCM];}
static int plano(dscr*s,est*e,const uint16_t*o,int g,int x,int nx,const int K[3]){
  int emp=0,primero=1;
  const int borde=x+nx==DSCR_W;
  while(nx){
    const ven*w=&VE[g];
    const int R=e->range;
    /* El aviso de zona plana mira 7 grupos adelante: hasta ahí debe seguir siendo constante o acabarse la línea. */
    const int n=imin(imin(borde?nx/3:nx/3-7,MM),w->uni),fin=borde?imin(nx/3,24):24;
    #define PASO(N) do{const int z=N;emp+=plano_paso(e,0,0,o,g,x,3*z,primero,K);x+=3*z;nx-=3*z;g+=z;goto sigue;}while(0)
    if(n<1)PASO(w->uni?nx/3:imin(nx/3,MM));
    /* Restos sin efecto: fuera de la clave. */
    if(e->firstFlat<0)e->flatType=0;
    if(e->pFirstFlat<0)e->pFlatType=0;
    const int fc=imin(e->full,CAP);
    const uint32_t k0=fc|e->stQp<<10|e->prevQp<<14|e->prevPQ<<18|R<<22|e->ichSel<<26|(g&3)<<27|primero<<29|RC[g].force<<30;
    const uint32_t k1=e->rcPrev|e->pred[0]<<8|e->pred[1]<<12|e->pred[2]<<16|(e->firstFlat+1)<<20|(e->pFirstFlat+1)<<23|e->flatType<<26|e->pFlatType<<27;
    const uint32_t k2=K[0]|K[1]<<8|K[2]<<17;
    const uint32_t k3=n|fin<<8|(RC[g].bpg>0)<<16;
    const uint32_t hh=(k0*2654435761u)^(k1*2246822519u)^(k2*3266489917u)^(k3*668265263u);
    const uint32x4_t kk={k0,k1,k2,k3};
    memo*m=&s->mm[(hh>>11^hh>>21)&(NMEMO-2)];
    #define IGUAL(m) ({uint64x2_t q_=vreinterpretq_u64_u32(veorq_u32(vld1q_u32((m)->k),kk));!(vgetq_lane_u64(q_,0)|vgetq_lane_u64(q_,1));})
    if(!IGUAL(m)){memo*m2=m+1;if(IGUAL(m2))m=m2;else{m+=s->turno&1;s->turno++;m->k[3]=0;}}   /* dos vías */
    if(UNLIKELY(!m->k[3])){
      /* Se codifica aparte y se guarda. */
      int osc[3]={1<<14,-(1<<14),0};uint8_t buf[3][MM*5+16],ordt[MM*3+8],tam[MM*3];memset(buf,0,sizeof buf);
      est t=*e;t.ord=ordt;
      for(int c=0;c<3;c++)t.b[c]=(bw){0,0,buf[c]};
      m->emp=plano_paso(&t,tam,osc,o,g,x,3*n,primero,K);
      m->dfull=t.full-e->full;
      m->s[0]=t.stQp|t.prevQp<<4|t.prevPQ<<8|t.ichSel<<12|t.range<<16;
      m->s[1]=t.rcPrev|t.pred[0]<<8|t.pred[1]<<12|t.pred[2]<<16;
      m->s[2]=(t.firstFlat+1)|(t.pFirstFlat+1)<<4|t.flatType<<8|t.pFlatType<<9;
      int grande=osc[2];m->dmin=osc[0];m->dmax=osc[1];
      for(int c=0;c<3;c++){
        int t=0;memset(m->cum[c],255,MM);for(int i=0;i<n;i++){m->cum[c][i]=imin(t,255);t+=tam[3*i+c];}
        if(t>224)grande=1;
        m->nb[c]=t;
        for(int i=0;i<4;i++){uint64_t q;memcpy(&q,buf[c]+7*i,8);m->b[c][i]=__builtin_bswap64(q)>>8;}  /* de 56 en 56 */
      }
      if(grande)PASO(n);
      m->k[0]=k0;m->k[1]=k1;m->k[2]=k2;m->k[3]=k3;
    }
    if(e->full+m->dmax+w->tmax>=-172||rango(w->smax,e->full+m->dmin+w->tmin)!=R||rango(w->smin,e->full+m->dmax+w->tmax)!=R)PASO(n);
    /* multiplexor: instante de cada petición de 48 bits */
    int ev[16],ne=0;
    for(int c=0;c<3;c++){
      int t=e->shf[c]-36;const int nb=m->nb[c],fin=m->cum[c][n-1];
      const uint8x16_t cu=vld1q_u8(m->cum[c]);
      for(;t<fin;t+=48){   /* primer grupo que deja el registro por debajo de 36 bits */
        uint64_t z=t<0?1:vget_lane_u64(vreinterpret_u64_u8(vshrn_n_u16(vreinterpretq_u16_u8(vcgtq_u8(cu,vdupq_n_u8(t))),4)),0);
        ev[ne++]=(__builtin_ctzll(z)&0x3c)|c;
      }
      e->shf[c]=t+36-nb;
      int q=nb,j=0;bw*b=&e->b[c];
      for(;q>56;q-=56)bw_put(b,m->b[c][j++],56);
      bw_put(b,m->b[c][j]>>(56-q),q);
    }
    for(int i=1;i<ne;i++){int q=ev[i],j=i;for(;j&&ev[j-1]>q;j--)ev[j]=ev[j-1];ev[j]=q;}
    for(int i=0;i<ne;i++)*e->ord++=ev[i]&3;
    const uint32_t s0=m->s[0],s1=m->s[1],s2=m->s[2];
    e->full+=m->dfull;e->stQp=s0&15;e->prevQp=s0>>4&15;e->prevPQ=s0>>8&15;e->ichSel=s0>>12&1;e->range=s0>>16;
    e->rcPrev=s1&255;e->pred[0]=s1>>8&15;e->pred[1]=s1>>12&15;e->pred[2]=s1>>16;
    e->firstFlat=(int)(s2&15)-1;e->pFirstFlat=(int)(s2>>4&15)-1;e->flatType=s2>>8&1;e->pFlatType=s2>>9&1;
    emp+=m->emp;x+=3*n;nx-=3*n;g+=n;
    sigue:
    primero=0;
  }
  return emp;
}
/* Tres filas (componentes) de cuatro muestras -> cuatro vectores por posición, y la inversa. */
static inline __attribute__((always_inline)) void trans(int16x4_t a,int16x4_t b,int16x4_t c,int16x4_t t[4]){
  int32x2_t u=vreinterpret_s32_s16(vtrn1_s16(a,b)),w=vreinterpret_s32_s16(vtrn2_s16(a,b));
  int32x2_t y=vreinterpret_s32_s16(c),z=vreinterpret_s32_s16(vtrn2_s16(c,c));
  t[0]=vreinterpret_s16_s32(vzip1_s32(u,y));t[1]=vreinterpret_s16_s32(vzip1_s32(w,z));
  t[2]=vreinterpret_s16_s32(vzip2_s32(u,y));t[3]=vreinterpret_s16_s32(vzip2_s32(w,z));
}
static inline int igual3(const uint16_t*r,int x,const int a[3]){
  int d=0;for(int c=0;c<3;c++)d|=(r[c*S+x]^a[c])|(r[c*S+x+1]^a[c])|(r[c*S+x+2]^a[c]);return !d;
}
/* Actualiza la historia tras un grupo ICH. `id` son las posiciones elegidas, que ya son la primera coincidencia;
 * cada inserción desplaza a las demás. Las de la línea superior (>=res) entran como nuevas. */
static inline uint16_t*mover(uint16_t*h,const int id[3],int res,const uint16_t*q){
  int j[3]={id[0],id[1],id[2]};
  for(int i=0;i<3;i++){
    const uint16_t y=q[i],co=q[S+i],cg=q[2*S+i];int k=j[i];
    if(h[0]==y&&h[S]==co&&h[2*S]==cg)continue;       /* ya es la más reciente */
    if(k>=res){h--;}
    else for(int c=0;c<3;c++)for(int t=k;t>0;t-=8)vst1q_u16(h+c*S+t-7,vld1q_u16(h+c*S+t-8));
    h[0]=y;h[S]=co;h[2*S]=cg;
    for(int m=i+1;m<3;m++){
      if(q[m]==y&&q[S+m]==co&&q[2*S+m]==cg){j[m]=0;continue;}
      if(j[m]>=res)continue;
      if(k>=res){if(++j[m]>=res)j[m]=99;}   /* expulsada */
      else if(j[m]<k)j[m]++;
    }
  }
  return h;
}
/* Estados intermedios del slice negro: permiten empezar a codificar justo antes del primer píxel encendido. */
typedef struct { est e; uint16_t g; uint16_t nord,nsub[3]; } marca;
static struct { marca m[NG/MM+16]; int n; uint8_t sub[3][DSCR_BYTES],ord[4096]; } NEGRO;
static uint8_t SAL_NEGRO[DSCR_BYTES];
static void __attribute__((noinline)) reanudar(dscr*s,const marca*m,est*e){
  *e=m->e;
  for(int c=0;c<3;c++){memcpy(s->sub[c],NEGRO.sub[c],m->nsub[c]);e->b[c].p=s->sub[c]+m->nsub[c];}
  memcpy(s->ord,NEGRO.ord,m->nord);e->ord=s->ord+m->nord;
  for(int v=0;v<=m->g/G;v++){
    uint16_t*r=s->rec[v][0]+P;
    for(int b=0;b<DSCR_W/16;b++)if(!s->rn[v][b]){s->rn[v][b]=1;negro16(r+16*b);}
    negro16(r-16);negro16(r+DSCR_W);
  }
}
/* Codifica un slice ya cargado en s->org, cuyos `negros` primeros grupos son negros. */
static void nucleo(dscr*s,uint8_t*sal,int paso_sal,int negros,int grabar){
  est e;memset(&e,0,sizeof e);
  e.firstFlat=e.pFirstFlat=-1;e.ord=s->ord;
  for(int c=0;c<3;c++)e.b[c].p=s->sub[c];
  int gini=0;
  if(negros>=MM+8&&NEGRO.n){
    int i=imin((negros-8)/MM,NEGRO.n-1);
    while(i>0&&NEGRO.m[i].g>negros-8)i--;
    if(NEGRO.m[i].g){reanudar(s,&NEGRO.m[i],&e);gini=NEGRO.m[i].g;}
  }
  static const int DEP[3]={8,9,9};
  /* tamaños pendientes: el multiplexor va 82 grupos por detrás, pero el orden sólo depende de los tamaños */
  int g=gini,id[3]={0,0,0};
  for(int v=gini/G;v<DSCR_H;v++){
    const uint16_t*const o=s->org[v][0]+P;uint16_t*const r=s->rec[v][0]+P;const uint16_t*const p=v?r-3*S:r;
    uint16_t*h=s->hist[0]+HB;
    const int x0=gini?3*(gini%G):0;gini=0;
    for(int c=0;c<3;c++)for(int i=0;i<32;i+=8)vst1q_u16(h+c*S+i,vdupq_n_u16(x0?c?256:0:0x3000));
    int a[3]={x0?0:128,256,256};int16x4_t av=vcreate_s16(x0?0x0100010001000000ull:0x0100010001000080ull);
    for(int x=x0;x<DSCR_W;x+=3,g++){
      if(UNLIKELY(grabar)&&g%MM==1){
        marca*m=&NEGRO.m[NEGRO.n++];m->e=e;m->g=g;m->nord=e.ord-s->ord;
        for(int c=0;c<3;c++)m->nsub[c]=e.b[c].p-s->sub[c];
      }
      /* 1. Historia: los tres píxeles del grupo anterior */
      if(x){
        if(!e.ichSel){
          h-=3;
          for(int c=0;c<3;c++){
            uint16x4_t q=vrev64_u16(vld1_u16(r+c*S+x-4));          /* x-1,x-2,x-3,(x-4) */
            vst1_lane_u32((uint32_t*)(h+c*S),vreinterpret_u32_u16(q),0);
            h[c*S+2]=r[c*S+x-3];
          }
        }else h=mover(h,id,v?25:32,r+x-3);
      }
      int K2[3]={0,0,0};
      if(v)for(int c=0;c<3;c++)K2[c]=p[c*S+x];
      if(x&&o[0*S+x]==a[0]&&o[1*S+x]==a[1]&&o[2*S+x]==a[2]&&igual3(r,x-3,a)&&
         (!v||(igual3(p,x,K2)&&igual3(p,x-3,K2)))){
        int nx=tramo(s,o,p,v,x,a,K2);
        if(UNLIKELY(grabar))nx=imin(nx,3*(MM+1-(g%MM?g%MM:MM)));
        if(nx>=6||(nx&&grabar)){
          const int em=imin(plano(s,&e,o,g,x,nx,a),32);
          h-=em;id[0]=id[1]=id[2]=0;
          const int neg=a[0]==0&&a[1]==256&&a[2]==256,fin=x+nx;
          uint8_t*rn=s->rn[v];
          const uint16x8_t k0=vdupq_n_u16(a[0]),k1=vdupq_n_u16(a[1]),k2=vdupq_n_u16(a[2]);
          for(int i=x;i<fin;){
            if(!(i&15)&&i+16<=fin){
              if(!neg){rn[i>>4]=0;}else if(rn[i>>4]){i+=16;continue;}else rn[i>>4]=1;
              vst1q_u16(r+i,k0);vst1q_u16(r+i+8,k0);vst1q_u16(r+S+i,k1);vst1q_u16(r+S+i+8,k1);vst1q_u16(r+2*S+i,k2);vst1q_u16(r+2*S+i+8,k2);
              i+=16;
            }else{
              const int m=imin(8,imin(fin-i,16-(i&15)));
              rn[i>>4]=0;rn[(i+7)>>4]=0;
              vst1q_u16(r+i,k0);vst1q_u16(r+S+i,k1);vst1q_u16(r+2*S+i,k2);
              i+=m;
            }
          }
          for(int c=0;c<3;c++)for(int i=0;i<em;i++)h[c*S+i]=a[c];
          x+=nx-3;g+=nx/3-1;
          continue;
        }
      }
      const rcs*k=&RC[g];
      const int g4=g&3,qp=e.prevQp;
      const int q[3]={QL[0][qp],QL[1][qp],QL[1][qp]};
      /* 2. Predicción y residuos */
      s->rn[v][x>>4]=s->rn[v][(x+3)>>4]=0;
      int16_t eq[3][4],sz[3][4],ms[4],err[4];        /* [píxel][componente] */
      {
        const int16x4_t ql=vld1_s16(QP[qp].ql),nql=vld1_s16(QP[qp].nql),off=vld1_s16(QP[qp].off),hq=vld1_s16(QP[qp].hq),nhq=vneg_s16(hq);
        const int16x4_t mx=vcreate_s16(0x01ff01ff01ff00ffull),cero=vdup_n_s16(0),A=av;
        int16x4_t O[4],B=cero,C=cero,Dv=cero,E=cero;
        trans(vld1_s16((int16_t*)o+0*S+x),vld1_s16((int16_t*)o+1*S+x),vld1_s16((int16_t*)o+2*S+x),O);
        if(v){
          int16x4_t bl[3],T[4];
          for(int c=0;c<3;c++){
            int16x8_t L=vld1q_s16((int16_t*)p+c*S+x-2);
            int16x4_t l0=vget_low_s16(L),hi=vget_high_s16(L),l1=vext_s16(l0,hi,1),l2=vext_s16(l0,hi,2);
            int16x4_t f=vrshr_n_s16(vadd_s16(vadd_s16(l0,l2),vshl_n_s16(l1,1)),2),H=vdup_n_s16(QP[qp].hq[c]);
            bl[c]=vadd_s16(l1,vmax_s16(vmin_s16(vsub_s16(f,l1),H),vneg_s16(H)));
          }
          trans(bl[0],bl[1],bl[2],T);
          C=x?T[0]:A;B=T[1];Dv=T[2];E=T[3];
        }
        (void)nhq;
        const int16x4_t d=vsub_s16(A,C);
        int16x4_t lo=cero,hi=mx,e[3],r_[3],ac=cero;
        if(v){lo=vmin_s16(A,B);hi=vmax_s16(A,B);}
        const int16x4_t W[3]={B,Dv,E};
        for(int i=0;i<3;i++){
          if(v&&i){lo=vmin_s16(lo,W[i]);hi=vmax_s16(hi,W[i]);}
          int16x4_t P0=vmin_s16(vmax_s16(vadd_s16(vadd_s16(d,W[i]),ac),lo),hi);
          int16x4_t er=vsub_s16(O[i],P0),sg=vshr_n_s16(er,15);
          int16x4_t m=vshl_s16(vadd_s16(vabs_s16(er),off),nql);
          e[i]=vsub_s16(veor_s16(m,sg),sg);
          int16x4_t dq=vshl_s16(e[i],ql);
          ac=vadd_s16(ac,dq);
          r_[i]=vmin_s16(vmax_s16(vadd_s16(P0,dq),cero),mx);
        }
        int16x4_t er=vmax_s16(vmax_s16(vabd_s16(O[0],r_[0]),vabd_s16(O[1],r_[1])),vabd_s16(O[2],r_[2]));
        int16x4_t mm=cero;const int16x4_t d16=vdup_n_s16(16);
        for(int i=0;i<3;i++){
          int16x4_t z=vand_s16(vsub_s16(d16,vcls_s16(e[i])),vreinterpret_s16_u16(vtst_s16(e[i],e[i])));
          mm=vmax_s16(mm,z);vst1_s16(sz[i],z);vst1_s16(eq[i],e[i]);
        }
        vst1_s16(ms,mm);vst1_s16(err,er);
        int16x4_t Z[4];trans(r_[0],r_[1],r_[2],Z);
        for(int c=0;c<3;c++)vst1_s16((int16_t*)r+c*S+x,Z[c]);
      }
      /* 3. Zonas planas */
      const int sent=qp>=3&&qp<=12;
      planos(&e,o,x,g4,qp);
      /* 4. Códigos de longitud variable */
      uint64_t w[3]={0,0,0};int n[3]={0,0,0};
      int mpp=0;
      if(k->force)mpp=e.full-(k->force==2?8:0)<21;
      if(g4==3&&sent){w[0]=e.pFirstFlat>=0;n[0]=1;}
      if(!g4&&e.firstFlat>=0){
        if(qp>=7){w[0]=e.flatType;n[0]=1;}else e.flatType=0;
        w[0]=w[0]<<2|e.firstFlat;n[0]+=2;
      }
      const int prevIch=e.ichSel;e.ichSel=0;
      int adj[3],mr[3];
      for(int c=0;c<3;c++){
        mr[c]=DEP[c]-q[c];
        adj[c]=clampi(e.pred[c]+QL[c>0][e.prevPQ]-q[c],0,mr[c]-1);
      }
      int mid[3][3],mrec[3][3],um[3]={0,0,0};
      #define MEDIO(c) do{const int ql=q[c],off=ql?(1<<(ql-1))-1:0,mx=(1<<DEP[c])-1,hs=1<<(mr[c]-1); \
        const int mp=(1<<(DEP[c]-1))+(e.left[c]&((1<<ql)-1));int me=0; \
        for(int i=0;i<3;i++){int t=clampi(quant(o[c*S+x+i]-mp,ql,off),-hs,hs-1);mid[c][i]=t; \
          mrec[c][i]=clampi(mp+t*(1<<ql),0,mx);me=imax(me,iabs(o[c*S+x+i]-mrec[c][i]));} \
        um[c]=1+me;}while(0)
      for(int c=0;c<3;c++)if(mpp||ms[c]>=mr[c])MEDIO(c);
      int rc=0,ich=0;
      if(!mpp&&(x|v)){
        int lp=0,bp=0;
        for(int c=0;c<3;c++){
          int m=imin(ms[c],mr[c]);
          lp+=lg(um[c]?um[c]-1:err[c]);if(!c)lp*=2;
          if(m<adj[c])bp+=1+3*adj[c];
          else bp+=(c&&m==mr[c]?0:1)+m-adj[c]+3*m;
        }
        if(ms[0]<mr[0]&&prevIch)bp++;
        const int bi=15+(prevIch?1:9-q[0]-adj[0]),cp=bp+4*lp;
        if(bi<cp){
          /* sólo aquí merece la pena buscar en la historia */
          const int mq=imin(15,qp+2),ey=(1<<QL[0][mq])>>1,ec=(1<<QL[1][mq])>>1;
          uint16x8_t H[3][4];
          const int hc=clampi(x+1,3,DSCR_W-4);
          for(int c=0;c<3;c++){
            H[c][0]=vld1q_u16(h+c*S);H[c][1]=vld1q_u16(h+c*S+8);H[c][2]=vld1q_u16(h+c*S+16);
            H[c][3]=v?vsetq_lane_u16(h[c*S+24],vld1q_u16(p+c*S+hc-4),0):vld1q_u16(h+c*S+24);
          }
          int er[3]={0,0,0},ok=1,px[3][3];
          for(int i=0;i<3&&ok;i++){
            int j=ich1(H,o[0*S+x+i],o[1*S+x+i],o[2*S+x+i],ey,ec);
            if(j<0){ok=0;break;}
            id[i]=j;
            for(int c=0;c<3;c++){
              px[c][i]=v&&j>=25?p[c*S+hc+j-28]:h[c*S+j];
              er[c]=imax(er[c],iabs(px[c][i]-o[c*S+x+i]));
            }
          }
          if(ok){
            int li=2*lg(er[0])+lg(er[1])+lg(er[2]);
            if(li<=lp&&bi+4*li<cp){
              ich=1;e.ichSel=1;
              if(prevIch){w[0]=w[0]<<1|1;n[0]++;}
              else{int z=9-q[0]-adj[0];w[0]<<=z;n[0]+=z;}
              w[0]=w[0]<<5|id[0];n[0]+=5;
              w[1]=id[1];n[1]=5;w[2]=id[2];n[2]=5;
              for(int c=0;c<3;c++)for(int i=0;i<3;i++)r[c*S+x+i]=px[c][i];
              rc=16;
            }
          }
        }
      }
      if(!ich)for(int c=0;c<3;c++){
        const int full=um[c]!=0,m=full?mr[c]:ms[c];
        int V0=eq[0][c],V1=eq[1][c],V2=eq[2][c];
        if(full){
          V0=mid[c][0];V1=mid[c][1];V2=mid[c][2];sz[0][c]=sz[1][c]=sz[2][c]=m;
          for(int i=0;i<3;i++)r[c*S+x+i]=mrec[c][i];
        }
        int pf=0,size=adj[c];
        if(size<m){pf=m-size;size=m;}
        if(!c)pf+=prevIch;
        const int mp=mr[c]+(!c)-adj[c];
        uint64_t W=w[c];
        if(pf==mp){W<<=mp;n[c]+=mp;}else{W=W<<(pf+1)|1;n[c]+=pf+1;}
        const uint32_t ma=(1u<<size)-1;
        W=((W<<size|(V0&ma))<<size|(V1&ma))<<size|(V2&ma);
        n[c]+=3*size;w[c]=W;
        rc+=m*3+1;
        e.pred[c]=(2+sz[0][c]+sz[1][c]+2*sz[2][c])>>2;
      }
      /* 5. Multiplexado de los tres flujos */
      int bits=0;
      for(int c=0;c<3;c++){
        bw_put(&e.b[c],w[c],n[c]);
        if(e.shf[c]<36){*e.ord++=c;e.shf[c]+=48;}
        e.shf[c]-=n[c];bits+=n[c];
        a[c]=e.left[c]=r[c*S+x+2];
      }
      av=vset_lane_s16(a[2],vset_lane_s16(a[1],vdup_n_s16(a[0]),1),2);
      tasa(&e,k,qp,bits,rc);
    }
    for(int c=0;c<3;c++){           /* bordes replicados para la línea siguiente */
      vst1q_u16(r+c*S-8,vdupq_n_u16(r[c*S+0]));
      vst1q_u16(r+c*S+DSCR_W,vdupq_n_u16(r[c*S+DSCR_W-1]));
    }
  }
  /* Ensamblado: palabras de 48 bits en el orden que pide el decodificador */
  uint8_t tmp[DSCR_BYTES+64]__attribute__((aligned(64)));
  const uint8_t*w[3];
  for(int c=0;c<3;c++){w[c]=s->sub[c];memset(e.b[c].p+(e.b[c].n>0),0,64);}
  int nw=e.ord-s->ord;uint8_t*t=tmp;
  for(int i=0;i<nw;i++){int c=s->ord[i];uint64_t q;memcpy(&q,w[c],8);memcpy(t,&q,8);w[c]+=6;t+=6;}
  if(t<tmp+DSCR_BYTES)memset(t,0,tmp+DSCR_BYTES-t);
  for(int i=0;i<DSCR_H;i++)memcpy(sal+i*paso_sal,tmp+i*DSCR_CHUNK,DSCR_CHUNK);
}

static int cargar(dscr*s,const uint8_t*xrgb,int paso){
  entrada(s,xrgb,paso);
  for(int v=0;v<DSCR_H;v++)for(int b=0;b<DSCR_W/16;b++)if(!s->on[v][b])return v*G+16*b/3;
  return NG;
}
static pthread_once_t UNA=PTHREAD_ONCE_INIT;
static void preparar_negro(void){
  dscr*s=dscr_new();uint8_t*z=calloc(1,DSCR_W*4*DSCR_H);
  cargar(s,z,DSCR_W*4);
  nucleo(s,SAL_NEGRO,DSCR_CHUNK,0,1);
  for(int c=0;c<3;c++)memcpy(NEGRO.sub[c],s->sub[c],DSCR_BYTES);
  memcpy(NEGRO.ord,s->ord,sizeof NEGRO.ord);
  free(z);free(s);
}
int dscr_slice(dscr*s,const uint8_t*xrgb,int paso,uint8_t*sal,int paso_sal){
  pthread_once(&UNA,preparar_negro);
  int n=cargar(s,xrgb,paso);
  if(n==NG){
    for(int i=0;i<DSCR_H;i++)memcpy(sal+i*paso_sal,SAL_NEGRO+i*DSCR_CHUNK,DSCR_CHUNK);
    return 0;
  }
  nucleo(s,sal,paso_sal,n,0);
  return 1;
}

void dscr_recon(const dscr*s,uint8_t*rgb,int paso){
  for(int v=0;v<DSCR_H;v++,rgb+=paso)for(int x=0;x<DSCR_W;x++){
    int y=s->rec[v][0][P+x],co=s->rec[v][1][P+x]-256,cg=s->rec[v][2][P+x]-256;
    int t=y-(cg>>1),g=cg+t,b=t-(co>>1),r=co+b;
    rgb[3*x]=clampi(r,0,255);rgb[3*x+1]=clampi(g,0,255);rgb[3*x+2]=clampi(b,0,255);
  }
}
