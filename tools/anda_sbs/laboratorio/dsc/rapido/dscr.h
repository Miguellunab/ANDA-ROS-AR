/* Codificador DSC 1.1 rápido para la configuración fija del ANX7625:
 * 3840x1080 RGB 8 bpc, 8 bpp, slices 1920x8, sin predicción por bloques.
 * Produce exactamente los mismos bytes que el modelo C de referencia. */
#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
enum { DSCR_W=1920, DSCR_H=8, DSCR_CHUNK=1920, DSCR_BYTES=DSCR_CHUNK*DSCR_H, DSCR_PAD=16 };
typedef struct dscr dscr;               /* estado por hilo */
extern const uint8_t dscr_pps[128];
dscr *dscr_new(void);
void dscr_free(dscr*);
/* Entrada XRGB8888 (B,G,R,X en memoria), paso en bytes. Salida: 8 trozos de 1920 bytes separados por
 * `paso_sal`. Devuelve 0 si el slice era negro (no se actualiza la reconstrucción). */
int dscr_slice(dscr*,const uint8_t*xrgb,int paso,uint8_t*sal,int paso_sal);
/* Imagen reconstruida del último slice no negro, en RGB de 8 bits. */
void dscr_recon(const dscr*,uint8_t*rgb,int paso);
#ifdef __cplusplus
}
#endif
