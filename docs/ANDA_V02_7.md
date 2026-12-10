# ANDA V0.2.7 · Diagnóstico Sectores A/B, Baja Latencia y Persistencia Espacial *(En progreso — Punto de guardado)*

Rama `development/v0.2.7` · Worktree `/home/miguel/Documentos/anda-v0.2.7` · Base `febf370` (`development/v0.2.6`).

> [!NOTE]
> Documento de estado guardado para reanudar exactamente desde el **Paso 3** al indicar `"Regresa"`. No hay procesos ni contenedores en ejecución.

---

## 1. Diagnóstico confirmado sobre V0.2.6 (`febf370`)

### 1.1 Causa raíz en Sector B (`19–27 s`, `t = 19.00 s`) y fallos de Sector A (`2.43 s`, `14.13 s`)

1. **Percepción (`segformer-b0-ade20k-int8.onnx`, `192×256`)**:
   - Confunde las baldosas blancas del laboratorio con ADE20K `wall(0)` (`p_wall = 0.43–0.65`, `p_floor = 0.03–0.22` en el 65% inferior):
     - `18.70 s`: `1.8%` suelo (`53.7%` pared)
     - `18.83 s`: `0.4%` suelo (`77.5%` pared)
     - `19.00 s`: `11.3%` suelo tras posproceso (`wall(0)=0.43`, `floor(3)=0.26`)
     - `19.50 s`: `0.0%` suelo (`65%` pared)
     - `21.00 s`: `0.0%` suelo (`48%` pared)
     - `2.43 s`: `13.7%` suelo; `14.13 s`: `5.0%` suelo
2. **Desfase temporal en `t = 19.00 s`**:
   - En V0.2.6, a `t = 19.00 s` `v02_node` consumía aún la máscara capturada en `18.83 s` (`v02_mask_capture_age_ms = 166.7 ms`), donde `floor_ratio = 0.004`.
3. **Colapso de memoria por `CLASS_WALL` (`floor_memory.py`)**:
   - Dos frames ruidosos consecutivos (`18.70 s` y `18.83 s`, separados `130 ms`) dispararon `wall_hits == 2` (`blocked_score += 0.55`, `floor_score *= 0.35`), desplomando el área confirmada de `1.663 m²` a `0.023 m²` y dejando `pln=0, vis=0` (`OCULTO: sin_suelo_confiable`).
4. **Comparativa sobre fotogramas críticos con modelos disponibles en `/home/miguel/Documentos/anda-ai-lab/research/ai_lab/onnx/`**:
   - `segnext_tiny_256x192_fp32.onnx` (`~49–59 ms` CPU) y `segnext_tiny_320x256_fp32.onnx` (`~79–87 ms` CPU) segmentan limpiamente las baldosas blancas sin fugas sobre muebles, puerta negra o paredes (`19.00 s`: `42%`/`53%`, `19.50 s`: `40%`/`50%`, `21.00 s`: `45%`/`49%`, `14.13 s`: `15%`/`29%`, `35.50 s`: `42%`/`59%`, `tum-turn`: `57%`).
   - Descartados por fugas o cuantización rota: `segnext_tiny_*_int8*` (`0–4%` suelo), `seaformer_tiny` (`0%` en `8.83 s` y fugas sobre mueble blanco en `21.00 s`), `efficientvit_b1` (`11%` en `8.83 s` y fugas sobre plantas/mueble en `25.00 s`).

### 1.2 Desglose de latencia y "un paso por detrás" medido en V0.2.6 (`lab-benchmark-01`)

| Métrica | Mediana | P95 | Máx / Tasa |
| --- | ---: | ---: | --- |
| `perception_inference_ms` | `88.8 ms` | `111.0 ms` | `201.7 ms` |
| `perception_total_ms` | `98.5 ms` | `119.6 ms` | `228.9 ms` |
| `perception_latency_ms` | `118.5 ms` | `145.7 ms` | `252.7 ms` |
| `v02_mask_age_ms` (recepción) | `47.0 ms` | `109.0 ms` | `160.7 ms` |
| `v02_mask_capture_age_ms` | `200.0 ms` | `233.3 ms` | `700.0 ms` |
| `v02_process_ms` | `28.6 ms` | `44.3 ms` | `81.7 ms` |
| `v02_tracker_ms` | `15.5 ms` | `28.9 ms` | `56.2 ms` |
| `v02_planner_ms` | `0.7 ms` | `4.8 ms` | `8.0 ms` |
| `v02_render_ms` | `2.1 ms` | `7.5 ms` | `12.1 ms` |
| `augmented_latency_ms` | `44.8 ms` | `73.4 ms` | `148.6 ms` |

- Frecuencias efectivas (`50.80 s` entrada a `29.98 Hz`, `1523` frames): `perc = 8.88 Hz`, `v02_out = 27.30 Hz`, `valid_pose = 20.51 Hz`, `planner_calls = 20.51 Hz`, `aug = 27.05 Hz`.
- Descarte en sincronización IA: `ai_sync_hits = 379`, `ai_sync_misses = 70` (`15.6%`).

---

## 2. Trabajo completado (Commit `44465a5`)

1. **Entorno de trabajo y modelos locales**:
   - Worktree `/home/miguel/Documentos/anda-v0.2.7` en rama `development/v0.2.7`.
   - Modelos copiados localmente en `models/` (gitignored): `segformer-b0-ade20k-int8.onnx`, `segnext_tiny_256x192_fp32.onnx`, `segnext_tiny_320x256_fp32.onnx`.
   - Casos de `.optimization-lab/cases` enlazados por hardlink (`cp -al`, sin duplicar disco y visibles dentro de Podman).
   - Aliases `v0.2.7*` añadidos en [`scripts/anda`](../scripts/anda).
2. **Percepción (`anda_ar_perception` y presets)**:
   - Registrado `segnext_tiny_fp32` en [`model_registry.py`](../src/anda_ar_perception/anda_ar_perception/model_registry.py) y [`schema.json`](../config/perception/schema.json).
   - Creados [`segnext_tiny_fp32_256x192.yaml`](../config/perception/segnext_tiny_fp32_256x192.yaml) y [`segnext_tiny_fp32_320x256.yaml`](../config/perception/segnext_tiny_fp32_320x256.yaml) con `target_fps: 0.0`.
   - Añadidas métricas `queue_wait_ms` y `pub_latency_ms` en [`perception_node.py`](../src/anda_ar_perception/anda_ar_perception/perception_node.py).
3. **Memoria espacial (`floor_memory.py`)**:
   - Consenso de 3 impactos para `CLASS_WALL` sobre suelo recién confirmado (manteniendo bloqueo inmediato en 1 frame para `CLASS_OBSTACLE`/`CLASS_PERSON`) y desbloqueo acelerado al volver `CLASS_FLOOR`.
   - Proyección separada fuera de lock (`compute_mask_projection` / `apply_mask_projection` con `_grid_snapshot` atómico) y `project_memory_masks` unificado en un único `cv2.warpPerspective`.
4. **Planificador (`adaptive_planner.py`)**:
   - `existing.center_xy` inmutable mientras conserve `line_id`; retiro y nueva línea con nuevo ID si la cámara se desplaza lateralmente `> 0.55 m` o el centro queda bloqueado.
   - `_estimate_walking_heading` prioriza el desplazamiento real hasta `48°` y pondera `75/25` entre `48°–75°`.
   - IDs de líneas y trayectorias monotónicos tras `reset()` con contador `reset_count`.
5. **Tracker y nodo V0.2 (`floor_tracker.py`, `v02_node.py`)**:
   - Fallback a `_build_floor_seed_mask` si `precomputed_seed_mask` tiene `< 180` píxeles activos.
   - Sincronización `homography_history` ampliada (`300 ms`, fallback `180 ms` con `median_flow < 6.0`), umbral del planificador reducido (`0.035 m`, `5.0°`), proyección fuera de `_state_lock`, métricas `world_reset_count`, `structure_updated`, `active_line_instances` y parámetro opcional `publish_diag_masks`.
6. **Pruebas unitarias verificadas**:
   - `./scripts/optimization-lab build && ./scripts/optimization-lab test`: **95 passed in 6.83s** (incluyendo 5 pruebas nuevas en [`test_v02_anchoring.py`](../src/anda_ar_v02/test/test_v02_anchoring.py)).

---

## 3. Pasos pendientes al retomar (`"Regresa"`)

1. **Paso 3**: Implementar `research/v027/evaluate_v027.py` y `research/v027/matrix_v027.json` (sectores `A/B/C/D/full`, `warm` con preroll vs `cold`, `--replay-rate` vs `--video-speed`, vídeo diagnóstico 4 paneles en streaming `O(1)` RAM, métricas corregidas de persistencia sin colisión de IDs, deslizamiento de `center_xy`, desapariciones totales incluyendo `LOST`, y latencias separadas).
2. **Paso 4**: Diagnosticar y validar **Sector B** (`19–27 s`): comparar `segnext_tiny_fp32` `256x192` vs `320x256` (`warm`), probar `cold` y `replay-rate=0.5`, generar e inspeccionar vídeo diagnóstico 4 paneles y fotogramas de `19.00 s` / `19.50 s` / `21.00 s`. Commit incremental #2.
3. **Paso 5**: Optimizar y validar **Sector A** (`0–19 s`) a `1x` y `0.5x`, inspeccionar PNG críticos (`2.43 s`, `8.83 s`, `11.90 s`, `14.13 s`) y aplicar ajustes acotados si quedan pérdidas evitables. Commit incremental #3.
4. **Paso 6**: Fijar defaults ganadores en `anda_v02.launch.py`, ejecutar control de regresión en **Sector C** (pasillo `34–38 s`) y **`tum-turn`**, corrida **`full`** (`0–50.83 s`), y exportar todos los entregables visuales a `/home/miguel/Documentos/ANDA-V027-Comparativas/`.
5. **Paso 7**: Completar este documento `docs/ANDA_V02_7.md` y `README.md`, ejecutar `./scripts/anda build && ./scripts/anda verify` + `./scripts/optimization-lab test`, commit final, `git push -u origin development/v0.2.7` y generar `/home/miguel/Documentos/ANDA-V027.zip` con `git archive`.
