# Modelos locales para `anda_ar_perception`

Los pesos `.onnx` no se versionan en Git (`.gitignore` excluye `/models/*.onnx`) para no sobrecargar el repositorio.

## Descarga reproducible

Desde la raíz del repositorio (en el host con conexión a internet):

```bash
./scripts/anda download-model
# o para descargar ambas variantes (INT8 y FP32):
./scripts/anda download-model all
```

Esto ejecuta `scripts/download_model.py`, descarga los archivos desde la revisión fijada en `manifest.json` y verifica sus sumas `SHA-256`.

## Modelo utilizado en Fase 2A

- **Arquitectura:** SegFormer-B0 entrenado en ADE20K (150 clases semánticas).
- **Origen:** `nvidia/segformer-b0-finetuned-ade-512-512` exportado a ONNX en `Xenova/segformer-b0-finetuned-ade-512-512`.
- **Variantes:**
  - `segformer-b0-ade20k-int8.onnx` (cuantizado INT8, ~4,4 MB)
  - `segformer-b0-ade20k-fp32.onnx` (FP32, ~15,3 MB)
- **Licencia:** *NVIDIA Source Code License for SegFormer* (uso **no comercial**, únicamente investigación y evaluación). Si en fases posteriores se requiere licencia comercial permisiva (p. ej. Apache-2.0), basta sustituir el archivo `.onnx` manteniendo el contrato ADE20K de salida `[1, 150, h, w]`.
