# CLAUDE.md

Las reglas para cualquier agente (Claude, Codex, AGY) están en [AGENTS.md](AGENTS.md). Metodología completa en [docs/BRANCHING.md](docs/BRANCHING.md). Léelas antes de crear ramas, commits o tags.

Crea los worktrees solo en `~/Documentos/ANDA ROS AR/worktrees/` (regla 8 de AGENTS.md), aunque tu herramienta proponga otra ruta. El código VIO está en [research/anda_vio](research/anda_vio/README.md): candidato principal ANDA VIO Lite, OpenVINS como alternativa. Pruebas en el UNO Q con VITURE: [docs/PRUEBAS_UNOQ_VITURE.md](docs/PRUEBAS_UNOQ_VITURE.md).

## Retomar la evaluación VIO en Fedora

Abre [el informe de fase 0](research/vio_lab/FASE-0.md) para revisar resultados, límites y el siguiente experimento. [La guía del laboratorio](research/vio_lab/README.md) contiene los comandos y la definición de cada métrica.

1. Revisa `research/vio_lab/openvins_replay.cpp` con atención a la convención temporal y la conversión mono16. Contrasta cobertura y precisión en el tramo común antes de interpretar ATE.
2. Reutiliza el material en `~/Documentos/ANDA ROS AR/Cache/vio`. La copia de `TEST_01`, su auditoría y el export están en `anda/` dentro de ese cache. El backup permanece como fuente de solo lectura.
3. Continúa con el protocolo de fase 1 en un worktree propio. Antes de probar VIO con VITURE, confirma L0/R0, unidades y ejes IMU, intrínsecos y extrínsecos completos, desfase y ruido. Para comparar con Carina, mide ambas opciones en el mismo hardware y conserva la evidencia de pérdida y recuperación.
