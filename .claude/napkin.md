# Napkin

## Ejecución
1. **[2026-12-12] La ruta del proyecto tiene espacios** — citar siempre las variables; `$M script` sin comillas falla.
2. **[2026-12-12] Claude Desktop** — Podman, `gh`, `git lfs` y Python están en el anfitrión: `distrobox-host-exec`. `pkill -f` dentro de `sh -c` mata la propia shell. Sin python3 en el contenedor: parchear con Edit/`sed -i`/`perl ... < /dev/null`.
3. **[2026-12-13] Comparar variantes VIO** — `sweep.py NOMBRE -v var@perfil:k=v --reps 2 --jobs 4 --root runs/final` (resultados en `Cache/vio/<root>/<NOMBRE>/`). a1/a3 varían ±0,05–0,1° entre corridas: no concluir con una sola repetición.
4. **[2026-12-13] Imagen de desarrollo** — compilar como `:litedev` (perfil `litedev` o `ANDA_VIO_IMAGE=...`) y no retaguear mientras corre un barrido que la usa.
5. **[2026-12-12] Podman en vivo** — `--log-driver none`; journald frena stdout (picos de 1,6 s).
6. **[2026-12-12] Barridos VIO** — paralelo de 4 para precisión; CPU solo con corridas en serie. `podman build --cpuset-cpus` falla en rootless: usar `nice`.
7. **[2026-12-13] Flujo grabado + `sync=1`** — comparación determinista y rápida del motor (`unoq/make_stream.sh`); OpenVINS sale sin mensaje ante una opción inválida (nivel SILENT).
8. **[2026-12-13] Archivos LFS (`research/anda_vio/dist/`)** — hacer `git add`/commit con el git del anfitrión (tiene git-lfs); el git del contenedor guardaría el binario entero.

## VIO
1. **[2026-12-13] Métrica de anclaje** — cualquier corrección del mundo cuenta como error para los anclajes recientes; las mejoras a corto plazo vienen de corregir menos y mejor, no más rápido.
2. **[2026-12-13] Umbrales de salud del estimador** — EuRoC tiene ~0,1 rad/s de sesgo de giróscopo real; un límite de 0,1 reiniciaba sin motivo. Comprobar cualquier umbral nuevo en MH01 además de TUM-VI.
3. **[2026-12-13] Arranque en movimiento** — usar la alineación visual-inercial solo con movimiento claro; quieto con vibración (MH01) es mejor el arranque por gravedad media. Medir la velocidad visual como desplazamiento con margen, no dividiendo por intervalos cortos.
4. **[2026-12-12] Comparar VIO en el tramo común** — el arranque tardío sesga ATE y CPU.
