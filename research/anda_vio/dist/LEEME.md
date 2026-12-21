# Artefactos para la placa (Git LFS)

Descarga: `git lfs pull --include "research/anda_vio/dist/*"`. Uso: [docs/PRUEBAS_UNOQ_VITURE.md](../../../docs/PRUEBAS_UNOQ_VITURE.md).

| Archivo | Contenido | Se regenera con |
|---|---|---|
| `anda-vio-unoq.tar.gz` | Motor ARM64 (Cortex-A53, LTO + PGO con Lite y OpenVINS), puente RAW VITURE, `anda_calib`, scripts y bibliotecas con su cargador. `MANIFEST.txt` dentro: commit fuente, compilador, hashes y paquetes | `unoq/build.sh "$V/datasets/dataset-room1_512_16"` |
| `bench-room3-30s.tar.gz` | Flujo grabado (protocolo `stream.h`) de 30 s de TUM-VI room3 y su configuración, para medir el coste en la placa sin gafas | `unoq/make_stream.sh "$V/datasets/dataset-room3_512_16" 30 SALIDA` |
| `SHA256SUMS` | Hashes de los dos archivos | `sha256sum *.tar.gz` |

Licencias:

- El paquete enlaza OpenVINS (`rpng/open_vins` 6948812, **GPL-3.0**): el binario se distribuye bajo GPL-3.0. Su fuente completa es este repositorio (`research/anda_vio`, `unoq/patch_openvins.sh`) más OpenVINS en ese commit; `unoq/Containerfile.arm64` fija las versiones. `lite_vio.h` es código propio y no deriva de OpenVINS.
- Bibliotecas incluidas (ver `lib/`): OpenCV 4.5.4 (Apache-2.0), Ceres (BSD-3), Boost 1.74 (BSL-1.0), glog y gflags (BSD-3), SuiteSparse (CHOLMOD, SPQR, AMD... LGPL-2.1+ y GPL-2+ según el módulo), METIS (Apache-2.0), BLAS/LAPACK/ATLAS (BSD), zlib (Zlib), libpng (libpng), y de Debian bookworm glibc (LGPL-2.1), libstdc++, libgcc, libgomp y libgfortran (GPL-3 con excepción de biblioteca en tiempo de ejecución). Las fuentes de esas bibliotecas son las de Debian bookworm (`MANIFEST.txt` lista versiones).
- `bench-room3-30s.tar.gz` deriva del dataset TUM-VI (Schubert et al., IROS 2018; TU Munich, CC BY 4.0). Las máscaras y la calibración vienen de la configuración TUM-VI de OpenVINS.

No contiene credenciales, datos de usuarios ni grabaciones propias.
