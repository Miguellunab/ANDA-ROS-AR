/* Sustituye SDL2 y GLES2 dentro de la app de ANDA ya instalada, sin modificarla (LD_PRELOAD).
 * No abre pantalla ni GPU: entrega los polígonos que iba a dibujar, con el instante de su pose. */
#include "poligonos.h"
#include <fcntl.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>
typedef unsigned GLenum,GLuint;typedef int GLint,GLsizei;typedef float GLfloat;
static compartida*m;static cuadro*q;static float color[4];static const float*ver;static int paso;
__attribute__((constructor)) static void abrir(void){
  const char*r=getenv("ANDA_POLIGONOS");
  unsetenv("LD_PRELOAD");          /* el motor de seguimiento usa su propio cargador: que no lo herede */
  int f=r?open(r,O_RDWR):-1;
  if(f<0||(m=mmap(0,sizeof*m,PROT_READ|PROT_WRITE,MAP_SHARED,f,0))==MAP_FAILED){fprintf(stderr,"pantalla_falsa: falta ANDA_POLIGONOS\n");_exit(6);}
  close(f);
}
/* --- dibujo --- */
void glClear(unsigned b){(void)b;q=&m->c[(atomic_load(&m->seq)+1)%3];q->n=0;q->t_ns=ahora_ns();}
void glUniform4f(GLint l,GLfloat r,GLfloat g,GLfloat b,GLfloat a){(void)l;color[0]=r;color[1]=g;color[2]=b;color[3]=a;}
void glVertexAttribPointer(GLuint i,GLint n,GLenum t,unsigned char z,GLsizei s,const void*p){(void)i;(void)n;(void)t;(void)z;paso=s?s/4:2;ver=p;}
void glDrawArrays(GLenum modo,GLint a,GLsizei n){
  if(!q)return;
  const int lineas=modo==1,por=lineas?2:n;      /* GL_LINES o GL_TRIANGLE_FAN */
  if(por>MAX_VER)return;
  for(int i=0;i+por<=n&&q->n<MAX_POL;i+=por){
    poligono*p=&q->p[q->n++];p->n=por;memcpy(p->c,color,sizeof color);
    for(int k=0;k<por;k++){const float*v=ver+(a+i+k)*paso;p->xy[2*k]=v[0];p->xy[2*k+1]=v[1];}
  }
}
void SDL_GL_SwapWindow(void*w){
  static unsigned visto;(void)w;
  if(q){avisar(&m->seq);q=0;}
  esperar(&m->pedido,visto,50);visto=atomic_load(&m->pedido);      /* como el vsync: hasta que piden otro */
}
/* --- el resto sólo tiene que contestar que todo va bien --- */
void glAttachShader(GLuint a,GLuint b){(void)a;(void)b;}
void glBlendFunc(GLenum a,GLenum b){(void)a;(void)b;}
void glClearColor(GLfloat a,GLfloat b,GLfloat c,GLfloat d){(void)a;(void)b;(void)c;(void)d;}
void glCompileShader(GLuint a){(void)a;}
GLuint glCreateProgram(void){return 1;}
GLuint glCreateShader(GLenum a){(void)a;return 1;}
void glDeleteProgram(GLuint a){(void)a;}
void glDeleteShader(GLuint a){(void)a;}
void glEnable(GLenum a){(void)a;}
void glEnableVertexAttribArray(GLuint a){(void)a;}
GLint glGetAttribLocation(GLuint a,const char*b){(void)a;(void)b;return 0;}
GLint glGetUniformLocation(GLuint a,const char*b){(void)a;(void)b;return 0;}
void glGetProgramInfoLog(GLuint a,GLsizei n,GLsizei*l,char*s){(void)a;if(l)*l=0;if(n)*s=0;}
void glGetShaderInfoLog(GLuint a,GLsizei n,GLsizei*l,char*s){(void)a;if(l)*l=0;if(n)*s=0;}
void glGetProgramiv(GLuint a,GLenum b,GLint*p){(void)a;(void)b;*p=1;}
void glGetShaderiv(GLuint a,GLenum b,GLint*p){(void)a;(void)b;*p=1;}
const unsigned char*glGetString(GLenum a){(void)a;return(const unsigned char*)"ANDA por ojo";}
void glLineWidth(GLfloat a){(void)a;}
void glLinkProgram(GLuint a){(void)a;}
void glShaderSource(GLuint a,GLsizei n,const char*const*s,const GLint*l){(void)a;(void)n;(void)s;(void)l;}
void glUseProgram(GLuint a){(void)a;}
void glViewport(GLint a,GLint b,GLsizei c,GLsizei d){(void)a;(void)b;(void)c;(void)d;}
static int obj;
void*SDL_CreateWindow(const char*t,int x,int y,int w,int h,unsigned f){(void)t;(void)x;(void)y;(void)w;(void)h;(void)f;return&obj;}
void SDL_DestroyWindow(void*w){(void)w;}
const char*SDL_GetCurrentVideoDriver(void){return"anda-por-ojo";}
int SDL_GetDisplayBounds(int i,int*r){(void)i;r[0]=r[1]=0;r[2]=1920;r[3]=1080;return 0;}
const char*SDL_GetDisplayName(int i){(void)i;return"VITURE";}
const char*SDL_GetError(void){return"";}
int SDL_GetNumVideoDisplays(void){return 1;}
void*SDL_GL_CreateContext(void*w){(void)w;return&obj;}
void SDL_GL_DeleteContext(void*c){(void)c;}
void SDL_GL_GetDrawableSize(void*w,int*x,int*y){(void)w;*x=1920;*y=1080;}
int SDL_GL_GetSwapInterval(void){return 1;}
int SDL_GL_SetAttribute(int a,int v){(void)a;(void)v;return 0;}
int SDL_GL_SetSwapInterval(int a){(void)a;return 0;}
int SDL_Init(unsigned f){(void)f;return 0;}
int SDL_PollEvent(void*e){(void)e;return 0;}
void SDL_Quit(void){}
int SDL_ShowCursor(int a){(void)a;return 0;}
