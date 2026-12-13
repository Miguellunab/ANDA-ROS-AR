# Napkin

## Ejecución
1. **[2026-12-12] La ruta del proyecto tiene espacios** — citar siempre las variables; `$M script` sin comillas falla.
2. **[2026-12-12] Barridos VIO** — paralelo de 4 para precisión; CPU solo con corridas en serie.
3. **[2026-12-12] Comparar VIO en el tramo común** — el arranque tardío sesga ATE y CPU.
4. **[2026-12-12] Podman en vivo** — usar `--log-driver none`; journald frena stdout (picos de 1,6 s). No mezclar datos binarios/base64 en stderr sin tolerar líneas rotas (glog).
5. **[2026-12-12] Claude Desktop** — Podman y Python están en el anfitrión: `distrobox-host-exec`. `pkill -f` dentro de `sh -c` mata la propia shell.
6. **[2026-12-13] Comparar versiones VIO** — `sweep.py NOMBRE -v v3@v3:k=v -v v1@v1:` (perfil por variante), resultados en `Cache/vio/runs/v3`. a1/a3 varían ±0,05–0,1° entre corridas: no concluir con una sola repetición; usar `--reps 2`.
7. **[2026-12-13] Métrica de anclaje** — cualquier corrección del mundo cuenta como error para los anclajes recientes; las mejoras a corto plazo vienen de corregir menos y mejor, no más rápido.
8. **[2026-12-13] Contenedor Debian sin python3** — editar y puntuar con `distrobox-host-exec "$V/metrics-env/bin/python"`.
9. **[2026-12-13] Flujo grabado + `sync=1`** — comparación determinista y rápida del motor (`unoq/make_stream.sh`); OpenVINS sale sin mensaje ante una opción inválida (nivel SILENT).
