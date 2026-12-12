# Napkin

## Ejecución
1. **[2026-12-12] La ruta del proyecto tiene espacios** — citar siempre las variables; `$M script` sin comillas falla.
2. **[2026-12-12] Barridos VIO** — paralelo de 4 para precisión; CPU solo con corridas en serie.
3. **[2026-12-12] Comparar VIO en el tramo común** — el arranque tardío sesga ATE y CPU.
4. **[2026-12-12] Podman en vivo** — usar `--log-driver none`; journald frena stdout (picos de 1,6 s). No mezclar datos binarios/base64 en stderr sin tolerar líneas rotas (glog).
5. **[2026-12-12] Claude Desktop** — Podman y Python están en el anfitrión: `distrobox-host-exec`. `pkill -f` dentro de `sh -c` mata la propia shell.
