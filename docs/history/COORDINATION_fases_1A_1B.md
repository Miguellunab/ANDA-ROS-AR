# Coordinación

| Responsable | Alcance |
| --- | --- |
| Codex | Implementación y verificación de las fases 1A y 1B. Durante las siguientes fases, auditorías, revisiones y resolución de problemas complejos. |
| Antigravity | Investigación y validación matemática independientes sobre calibración, PnP, marcos, proyección y rendimiento. Asumirá la implementación principal de las siguientes fases al finalizar esa investigación. |
| Dirección del proyecto y ChatGPT | Evaluación de recomendaciones y decisiones para fases posteriores. |

La captura entrega `Image` y `CameraInfo` con sello común en `camera_optical_frame`. Las interfaces de pose, seguimiento y proyección de [Arquitectura](ARCHITECTURE.md) son propuestas pendientes de revisión.

Las fases 1A y 1B están cerradas. El punto de partida para el relevo es la captura física validada en Fedora con Jazzy y el dominio 43. Los comandos de compilación, inicio, visualización, medición y cierre están en el [README histórico](README_por_version_hasta_v0.3.1.md). Las comprobaciones y sus resultados están en el [registro de progreso](PROGRESS.md).

Antes de adoptar recomendaciones de Antigravity, registrar su referencia, la convención de transformación empleada, cómo se verificó y la decisión del equipo.

La [integración VITURE](viture-camera-renderer.md) reserva la UVC frontal y la
salida de escritorio a los componentes VITURE y deja Carina, IMU y cámaras
laterales a AGY. El visor espera TF fechado del marco de gafas y referencias 3D
en el mismo marco de mundo. La guía fija los ejes, la caducidad y el contrato
de reinicio que deben compartir ambos proveedores.
