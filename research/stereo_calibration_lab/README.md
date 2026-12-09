# Stereo Calibration Lab

Para recalibrar las tres cámaras, abre la [herramienta gráfica ChArUco](../../docs/CALIBRACION_CAMARAS.md).

- [Informe de geometría, coste, SDK y benchmarks](INFORME.md)
- [Guía de calibración física para RGB, L0 y R0](GUIA-CALIBRACION.md)
- Los MP4, los ejemplos comparativos, las gráficas y los patrones se generan en `/Volumes/HumanDev/ANDA/Results/Stereo-Calibration-Lab`.
- El ZIP acompaña el código con documentos, patrones, gráficas y métricas. Incluye un subconjunto del lector reutilizado de Antigravity para que pueda ejecutarse tras extraerlo. Los vídeos y las imágenes que contienen fotogramas de las personas y del espacio están en la carpeta local de resultados.

## Reproducción offline en el Mac de ANDA

```sh
anda_root=/Volumes/HumanDev/ANDA
cd "$anda_root/.desktop-worktrees/ANDA-ROS-AR"
export PYTHONPATH="$anda_root/anda_env/v030_pydeps"
export PYTHONDONTWRITEBYTECODE=1
export VECLIB_MAXIMUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
anda_pixi="$anda_root/anda_env/ros2_ws/.pixi/envs/default/bin"
anda_results="$anda_root/Results/Stereo-Calibration-Lab"

"$anda_pixi/python" -m research.stereo_calibration_lab.benchmark \
  --dataset "$anda_root/ANDA-Dataset" --out "$anda_results" --ffmpeg "$anda_pixi/ffmpeg"
"$anda_pixi/python" -m research.stereo_calibration_lab.review \
  --dataset "$anda_root/ANDA-Dataset" --out "$anda_results"
"$anda_pixi/python" -m unittest research.stereo_calibration_lab.test_calibrate
```

Se necesita Python 3.10 o posterior, NumPy, OpenCV 4.11 con `cv2.aruco.CharucoDetector`, PyYAML para el lector heredado y FFmpeg con libx264 para el vídeo. ReportLab y Matplotlib son necesarios si quieres regenerar los PDF y las gráficas. Se preparó una copia local de estas dependencias para el Python empaquetado de Codex. Usa el siguiente bloque desde el mismo directorio de trabajo.

```sh
anda_cpython="$HOME/.cache/codex-runtimes/codex-primary-runtime/dependencies/python/bin/python"
export PYTHONPATH="$anda_root/recorder-runtime/stereo-lab-deps"
export MPLCONFIGDIR="$PYTHONPATH/.mpl"
"$anda_cpython" -m research.stereo_calibration_lab.patterns "$anda_results"
"$anda_cpython" -m research.stereo_calibration_lab.plots "$anda_results"
```

Los CSV registran conteos y tiempos por par, más la revisión de parches. En `mediciones.csv`, `matches` cuenta píxeles consistentes para los métodos densos y puntos de correspondencia para ORB. `entorno.json` guarda los intervalos de disparidad, el conjunto de ajuste por sesión, validación vertical y RSS del proceso.
