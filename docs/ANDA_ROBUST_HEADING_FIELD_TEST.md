# Prueba física: estimador de rumbo original vs nuevo (`anda-robust-heading`)

Base: v0.3.4-preview (38779ae) + metrónomo adaptativo (snapshot Python del árbol de trabajo, 2026-12-10) + estimador robusto.
No incluye la recuperación de Carina en desarrollo (`anda_ar_v030.mm` queda como en 38779ae).

```bash
/Volumes/HumanDev/ANDA/anda-robust-heading version          # rama, commit y estado del árbol
/Volumes/HumanDev/ANDA/anda-robust-heading build            # primera vez: runtime propio en Cache/robust-heading-runtime
/Volumes/HumanDev/ANDA/anda-robust-heading test             # regresión v0.3.0–v0.3.4 + estimador robusto
/Volumes/HumanDev/ANDA/anda-robust-heading run --audio      # o: record  (graba MP4 + telemetría)
/Volumes/HumanDev/ANDA/anda-robust-heading stop
```

- Tecla **[E]** en el visor: alterna ORIGINAL ↔ NUEVO en vivo (independiente de [B]/[L] Estable–Híbrido). La insignia
  `RUMBO: ORIGINAL/NUEVO` aparece arriba a la derecha del dashboard.
- `--estimator original|nuevo` fija el estimador inicial (por defecto: nuevo).
- Grabaciones: `ANDA-RobustHeading-Recordings/session_*`. Cada fila de `states.jsonl` incluye `heading_estimator`,
  `events.jsonl` registra `HEADING_ESTIMATOR` (con modo de rumbo) y `PARAMS_SNAPSHOT`.
- Análisis offline de una sesión grabada (respeta las conmutaciones [E] registradas):
  `python -m anda_ar_v03.heading_compare eval --out <dir>` (ver `docs/ANDA_ROBUST_HEADING.md`).
- Volver al comportamiento previo en el perfil: `spatial_dev.heading_estimator: legacy`.
