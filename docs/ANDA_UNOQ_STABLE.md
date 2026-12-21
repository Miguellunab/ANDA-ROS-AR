# ANDA UNO Q · versión consolidada `unoq-stable` (estado al 11-dic-2026, noche)

Rama `agent/claude/unoq-stable` · worktree `worktrees/agent-claude-unoq-stable` · placa `~/ANDA-UNOQ-stable`.
Objetivo: una sola versión experimental fiable para la presentación del **jueves 17-dic-2026**.
Datos: `Results/unoq-stable-20261211/runs/` (trazas + sesión) y `ANDA-UNOQ-Diag/session_20261211_16*` (dashboard).

## 1. Qué contiene

| Commit | Qué |
|---|---|
| `96ab6c5` | merge: fusión espacial (`1dfdd2b`) + estabilidad de Carina de Codex (`485c851`: frescura por llegada monotónica, arranque acotado, espera ante pérdidas transitorias) + diagnóstico remoto de Sonnet (`f82e0f3`, `--diag` y `tools/remote_diag/anda-diag`) |
| `a6914b8` | `--vio-pin` (laboratorio): hilo `MsckfVio` en el núcleo 3, el resto de ANDA en 0–2, núcleo python con `nice +4`. Sin root, reversible. Efecto sobre las pérdidas: **no demostrado** |
| `aa1e093` | etapa `E4o` (E4f sin resets, `--recovery observe`) y guion `pausas` |
| `de0b9d3` | **recuperación condicionada a la quietud**: con los sensores vivos, L1/L2 y el reset por divergencia persistente solo se lanzan con la cabeza quieta (IMU, ventana 1 s: std\|a\| < 0,25 m/s², giro < 0,35 rad/s, sostenido 0,8 s). Quieta y perdida: L1 a 1,5 s; si no vuelve en 2,5 s, L2. `--recovery-still off` = política anterior |
| `b195965` | **guardia de oclusión**: min(gradiente L, R) < 4,5 en 2 cuadros seguidos → retención por divergencia (líneas ocultas hasta 450 ms limpios). Normal: p0,1 = 5,9–8,8; mano encima: 2–3 |
| `71bfb92` | los reinicios por quietud exigen además vista despejada (sin oclusión) |
| `ed1806e` | guion `demo` del laboratorio |

**`71bfb92` está desplegado y compilado en la placa, pero no se probó con las gafas.** La última prueba física (S5) se hizo con `ed1806e`.

Protecciones conservadas: negro ante pérdida, guardias de salto/velocidad/rampa sobre la pose cruda, fusión aguas abajo de la salud de Carina, suelo confirmado para las líneas.

## 2. Cómo ejecutar

```bash
cd /Volumes/HumanDev/ANDA/worktrees/agent-claude-unoq-stable
tools/carina_lab/carina-lab-mac deploy                       # HEAD -> ~/ANDA-UNOQ-stable y compila (SDK 2.4.3 y 2.4.1)
tools/remote_diag/anda-diag live --name X --profile ligero --no-open &   # dashboard opcional (http://127.0.0.1:8765)
tools/carina_lab/carina-lab-mac run E4f --sdk 2.4.3 --script demo --diag --vio-pin --note "..."
```
Guiones: `marcha`, `pausas`, `perdida_quieto`, `demo` (`tools/carina_lab/protocol.py`). Sin laboratorio: `scripts/anda-unoq run --eco --direct --spatial-fusion on` (la recuperación por quietud va activada por defecto en el binario).
Restaurar: las otras instalaciones de la placa (`~/ANDA-UNOQ-spatial-fusion`, `~/ANDA-UNOQ-remote-diag`, …) siguen intactas; en el Mac basta `git checkout <commit>` + `deploy`.

## 3. Pruebas físicas (pasillo de ~5 m con ventana, giros de 180°)

| Toma | Versión | s | Pose válida | Líneas visibles | L1 | L2 | Nota |
|---|---|---:|---:|---:|---:|---:|---|
| S1 `210439` | merge, política Codex | 67 | 48 % | 38 % | 4 | 2 | pierde en un giro de 180° (2,8 rad/s); los resets caminando no recuperan |
| S2 `211024` | + `--vio-pin` | 68 | 48 % | 36 % | 4 | 2 | Carina diverge con `status=0` (altura −84 cm); la guardia lo oculta |
| S3 `211618` | E4o (sin resets) | 96 | 97 % | 81 % | 0 | 0 | 46 s caminando, 31 m, giros de 2,8 rad/s sin perder |
| S4 `212724` | + quietud | 83 | 65 % | 56 % | 1 | 0 | 2 oclusiones caminando; quieto vuelve en 1–3 s |
| S5 `213657` | + oclusión | 92 | 86 % | 66 % | 2 | 1 | ensayo de demo; ver abajo |

## 4. Hallazgos

1. **Transporte sano.** En todas las pérdidas la IMU (1000 Hz) y el estéreo (25 Hz) siguieron llegando. La textura estéreo era normal (gradiente ~10) cuando se perdió sin oclusión: en este pasillo la ventana no es la causa.
2. **Carina no se reinicializa caminando; quieta, sí, en 1–3 s.** En S1/S2 los L1/L2 lanzados al caminar no sirvieron, y un L2 bloquea 3 s. Esa es la base de la recuperación por quietud. **Regla de uso para la demo: si las líneas se apagan, detenerse hasta que vuelvan.**
3. **Las pérdidas varían mucho de una toma a otra** (S1/S2 perdieron a los ~10 s de marcha; S3 no perdió en 46 s con giros igual de rápidos). Con n = 5 no se puede atribuir la causa a giros, CPU ni recuperación. Antes de perder, el uso de CPU de `MsckfVio` baja (100 → 60 %), igual que vio Codex.
4. **CPU**: `MsckfVio` ≈ 100 % de un núcleo, python `direct_runtime` ≈ 60–70 %, hilos del SDK (`System` ×4, `CommandMonitor`) ≈ 80 %, render ≈ 50 %. Con `--vio-pin` los núcleos 0–2 quedan al 85–95 %.
5. **Oclusión**: Carina mantiene `status=0` hasta ~1 s con las cámaras tapadas (solo IMU). La guardia de textura lo detecta ~1 s antes que el SDK (S5, 44,0 s frente a 45,0 s).
6. **Retardo en la reaparición de las líneas** (queja del usuario; medido en S5): pose válida → líneas visibles ≈ **1,2–1,3 s** (estado `DEGRADED` del núcleo python, `tracker_health`, antes de `HEALTHY`), además de la recuperación de Carina. También hay huecos `ACTIVE_OUT_OF_FOV` de ~1 s al caminar. El usuario indica que **el anclaje no es bueno en ninguna versión** (tampoco en macOS): es un problema aparte del seguimiento.

## 5. Siguiente sesión (por orden)

1. **Prueba física de `71bfb92`** con el guion `demo` (2–3 tomas) para confirmar que, al destapar las cámaras, recupera sin L2.
2. **Reaparición más rápida**: revisar en `src/anda_ar_v03` (`tracker_health`, requalificación tras `TRACKING_LOST`) por qué tarda ~1,2 s tras la pose válida. Candidato barato y seguro: acortar la requalificación cuando el nativo ya validó 450 ms limpios. El requisito de suelo confirmado debe mantenerse.
3. **Anclaje** (a nivel de producto): medir el error de las líneas respecto a marcas en el suelo, tanto en macOS como en UNO Q, antes de tocar nada.
4. **Repetibilidad de las pérdidas**: alternar A/B (`--recovery-still on/off`, `--vio-pin` sí/no) en la misma ruta, con más tomas. Mirar también la carga del núcleo python (60–70 %), que compite por el ancho de banda de memoria con `MsckfVio`.
5. Pendiente sin resolver: hilo `CommandMonitor` (~23 %) y la RGB `Access denied`.
