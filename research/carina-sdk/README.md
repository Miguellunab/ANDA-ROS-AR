# Investigación del SDK Carina

Herramientas independientes del runtime de ANDA. Usan documentos y API públicos, metadatos del cargador y grabaciones existentes. El SDK se licencia por separado y se obtiene de VITURE. El SDK y las grabaciones quedan fuera de Git.

El [informe y la evidencia](/Volumes/HumanDev/ANDA/Results/carina-sdk-20261211/INFORME.md) corresponden al 11 de diciembre de 2026 y toman `d995d6a` como referencia de ANDA.

## Recalcular el análisis

Desde la raíz del worktree, con Python 3.9 o posterior.

```sh
anda_root=/Volumes/HumanDev/ANDA
carina_results="$anda_root/Results/carina-sdk-20261211"
carina_tools=research/carina-sdk

python3 "$carina_tools/analyze_recordings.py" \
  "$anda_root/Arduino Recordings" "$anda_root/ANDA-V036-Recordings" \
  > "$carina_results/recordings.json"
```

El tiempo de pose empieza en el primer paquete de cada archivo y el tiempo del SDK se conserva tal como aparece en el log nativo. Ambos ceros pueden diferir. Los tiempos de CPU corresponden al reloj de `system.jsonl`. Los huecos de 250 ms o más corresponden a la telemetría recibida. Una ventana de IMU congelada exige contador IMU no nulo y fijo, contador estéreo en avance, al menos 0,5 s observables y separación entre paquetes inferior a 0,2 s. Las ventanas de movimiento contienen poses con estado cero, son de una sola generación y reúnen al menos 0,8 s de paquetes.

## Consultar versiones y capacidades sin proveedor

```sh
mac_sdk='/Volumes/HumanDev/ANDA ROS 2/VITURE_XR_Glasses_SDK_for_MacOS_arm64'
python3 "$carina_tools/probe_public_api.py" "$mac_sdk/aarch64/libglasses.dylib" \
  > "$carina_results/api-macos.json"

ssh -o BatchMode=yes -o ConnectTimeout=5 anda-unoq '
  sdk=$HOME/VITURE_XR_Glasses_SDK_for_Linux_arm64
  timeout 8 bwrap --unshare-net --ro-bind / / --dev /dev --proc /proc \
    /usr/bin/python3 -B - "$sdk/aarch64/libglasses.so"
' < "$carina_tools/probe_public_api.py" > "$carina_results/api-unoq.json"
```

Los inventarios corresponden a `otool -L` y `shasum -a 256` en macOS y a `readelf -d`, `file` y `sha256sum` en el UNO Q. Para observar la carga del motor VIO se necesita la traza de bibliotecas de un proceso con 6DoF iniciado durante un turno exclusivo con las gafas.

## Muestrear hilos en el laboratorio

El muestreador lee `stat` y `schedstat` por TID. Recibe un PID de una sesión experimental previamente iniciada. Puede apuntar a `self` para verificarlo sin usar la sesión experimental. Escribe en stdout para guardar los datos en el disco externo desde el Mac.

```sh
ssh -o BatchMode=yes -o ConnectTimeout=5 anda-unoq \
  '/usr/bin/python3 -B - self --period 0.1 --count 3' \
  < "$carina_tools/sample_threads_linux.py" > "$carina_results/schedstat-smoke-unoq.jsonl"
```

La CPU en porcentaje de un núcleo usa los ticks del kernel y se cuantiza en intervalos cortos. `run_ns` y `runqueue_wait_ns` dependen de la contabilidad disponible en el kernel. `last_cpu` es el último núcleo registrado y no identifica el núcleo de ejecución durante todo el intervalo. Las filas excluyen TID que aparecieron o desaparecieron en ese intervalo.

## Rehacer la figura

Con una instalación de Python que ya incluya Matplotlib, o con el runtime y las dependencias existentes en el disco.

```sh
MPLCONFIGDIR="$anda_root/Cache/carina-sdk/matplotlib" PYTHONDONTWRITEBYTECODE=1 \
PYTHONPATH="$anda_root/recorder-runtime/stereo-lab-deps" \
"$anda_root/Cache/codex-runtimes/codex-primary-runtime/dependencies/python/bin/python3" \
  "$carina_tools/plot_recovery.py" \
  "$anda_root/Arduino Recordings/session_20261211_151704" \
  "$anda_root/Arduino Recordings/session_20261211_152426" \
  "$carina_results/recuperacion.png"
```

El gráfico usa el primer hueco de al menos dos segundos como marcador. En las sesiones seleccionadas corresponde al primer L2 registrado. Los contadores se expresan como diferencia respecto al primer paquete recibido tras el hueco.

## Cambiar de SDK en el UNO Q

La [actualización del runtime optimizado](/Volumes/HumanDev/ANDA/Results/carina-sdk-update-20261211/INFORME.md) mantiene dos instalaciones en paralelo. El entorno de despliegue carga `unoq-version.env`. La selección se aplica al proceso nativo y el modo grabación guarda los hashes del ejecutable y las bibliotecas en `carina-sdk.sha256`. La caché del SDK queda separada por versión.

En el UNO Q, con las gafas asignadas a la sesión de prueba:

```sh
cd ~/ANDA-UNOQ-v036-perf
ANDA_CARINA_VERSION=2.4.1 ./scripts/anda-unoq record --eco --direct --performance optimized --no-replace
ANDA_CARINA_VERSION=2.4.3 ./scripts/anda-unoq record --eco --direct --performance optimized --no-replace
```

Completa y cierra un pase antes de iniciar el otro. El valor por defecto es 2.4.3. Las dos ejecuciones conservan el mismo binario de ANDA.

El laboratorio de Claude usa 2.4.1 en su ruta original. Su sonda y su puente llaman a `xr_device_provider_get_thread_id` con dos enteros. Para experimentar con 2.4.3 en ese laboratorio debe ampliar esos búferes a cuatro enteros y recompilar los dos binarios contra los encabezados correctos en un entorno separado. Cambiar únicamente el buscador de bibliotecas en esa sonda provocaría una escritura fuera del búfer.
