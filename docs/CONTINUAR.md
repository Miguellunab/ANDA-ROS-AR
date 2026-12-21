# Continuar el proyecto

Para quien retome ANDA en enero de 2027 o reemplace a alguien del equipo. Estado al 21-dic-2026.

## Los primeros pasos

1. Lee el [README](../README.md) y esta página.
2. Clona el repositorio y crea tu rama desde `develop` ([BRANCHING.md](BRANCHING.md)).
3. Consigue lo que no está en Git (tabla de abajo).
4. Ejecuta las pruebas sin gafas.
5. Con la placa y las gafas: `scripts/anda-presentar revisar`.

## Qué está en cada sitio

| Qué | Dónde |
|---|---|
| Código, documentación e historia | Este repositorio |
| Versiones para descargar | [Releases](https://github.com/Miguellunab/ANDA-ROS-AR/releases) |
| Grabaciones, calibraciones y resultados completos | Disco `HumanDev`, carpeta `ANDA/` (mapa en su `LEEME.md`). No van a Git: pesan decenas de GB y hay datos de participantes |
| Sesiones subidas desde la placa | Drive del equipo, `8.MUESTRAS_Anda_AR/Miguel/` |
| SDK de VITURE para Linux ARM64 | Disco, `ANDA/sdk/`. También lo entrega VITURE. No se redistribuye aquí |
| Entorno pixi/ROS 2 y modelos del Mac | Disco, `anda_env/`. Los modelos ONNX se bajan con `scripts/anda download-model` |

Los participantes se nombran por código (P01, P02…). **Este repositorio es público: no subas nombres, grabaciones ni datos de personas.**

## Qué hay instalado en la placa

| Carpeta en el UNO Q | Qué es | Código |
|---|---|---|
| `~/ANDA-LAB` | Líneas y seguimiento. Versión base para tomar datos: commit `cb26949` | `scripts/anda-lab`, [ANDA_LAB.md](ANDA_LAB.md) |
| `~/anda-servicio` | Servicio que obedece a la app | `tools/anda_servicio`, [ANDA_SERVICIO.md](ANDA_SERVICIO.md) |
| `~/anda-menu-prueba` | Menú 3D y paso a líneas 2D | `tools/anda_sbs/laboratorio/dsc/cambio`, [ANDA_PRESENTAR.md](ANDA_PRESENTAR.md) |
| `~/anda-voz` | Calibrador guiado por voz | `tools/anda_sbs/calibrador` |

`develop` es posterior a lo instalado. **Instalar desde `develop` cambia la versión de la placa.** Para reinstalar exactamente la base:

```bash
git worktree add ../unoq-base --detach cb26949
../unoq-base/scripts/anda-lab instalar
```

## Pendiente

Ordenado por lo que más bloquea.

1. **Caminar con la versión integrada.** `develop` y `unoq-v0.3.0-preview` unen trabajo que se probó por separado. Las pruebas automáticas pasan; el conjunto no se ha instalado ni usado con gafas.
2. **Audio y seguimiento.** El arreglo de los cortes de IMU está medido en la mesa, falta caminando. `anda-probar` y `anda-demo` siguen con la biblioteca antigua ([ANDA_SERVICIO.md](ANDA_SERVICIO.md)).
3. **La música empeora el seguimiento.** El filtro de vibración está ajustado al metrónomo ([ANDA_LAB_VIBRACION.md](ANDA_LAB_VIBRACION.md)).
4. **Líneas en diagonal tras una media vuelta.** Mejorado, sin resolver. Las mejoras `giro`, `recuperacion` y `centrado` vienen apagadas ([ANDA_GIRO_Y_SUELO.md](ANDA_GIRO_Y_SUELO.md)).
5. **Prueba por estatura** con marco, sin probar con gafas ([PRUEBA_ESTATURA.md](PRUEBA_ESTATURA.md)).
6. **Líneas en 3D al caminar.** Más lentas que en 2D: 34 frente a 60 fps en la mesa ([ANDA_PRESENTAR.md](ANDA_PRESENTAR.md), [ANDA_3D_CONSUMO.md](ANDA_3D_CONSUMO.md)).
7. **macOS estable.** Falta una segunda prueba física para pasar de `rc.1` a `v0.3.6`.

## Pruebas sin gafas

En el Mac del proyecto, desde la raíz del worktree:

```bash
W=$PWD; ENV=/Volumes/HumanDev/ANDA/anda_env
PYTHONPATH="$ENV/v030_pydeps:$W/src/anda_ar_v03:$W/src/anda_ar_v02:$W/src/anda_ar_lines:$W/src/anda_ar_perception" \
  $ENV/ros2_ws/.pixi/envs/default/bin/python3 -m pytest -q src/anda_ar_v03/test
```

Resultado del 21-dic-2026 en `develop`: 183 pasan. Las de `tools/` se ejecutan dentro de su carpeta:

| Carpeta | Resultado en el Mac |
|---|---|
| `anda_servicio`, `musica_ble`, `audio_dp`, `audio_dp24`, `remote_diag`, `spatial_fusion` | Pasan (`anda_servicio` necesita `tools/musica_ble` en el `PYTHONPATH`) |
| `viture` | 1 falla y 4 pasan. El fallo es anterior a esta integración y está sin investigar |
| `anda_sbs` | No se ejecutan en el Mac: necesitan `libdrm` y los módulos de la placa |
