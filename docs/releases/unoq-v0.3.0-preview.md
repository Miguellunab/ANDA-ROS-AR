# ANDA UNO Q v0.3.0-preview · cierre del prototipo 2026

**Fecha:** 21-dic-2026 · **Rama:** `main` · **Plataforma:** Arduino UNO Q (Linux ARM64) + VITURE Luma Ultra

Reúne en un solo árbol el trabajo del prototipo presentado en diciembre, que estaba repartido en ramas de agentes y copias sin guardar. Es el punto de partida para enero de 2027.

## Contenido

* **Seguimiento propio:** ANDA VIO Lite, integrado en la app de las gafas.
* **Líneas:** suelo que no se hunde al mirar abajo, primera fila más cerca, separación ajustable y filtro de la vibración del metrónomo.
* **Uso sin computador:** servicio que obedece a la app del teléfono por BLE, con metrónomo, música, guía por voz y resumen de pasos.
* **3D:** menú con imagen distinta por ojo, calibrador por persona y paso a líneas 2D.
* **Pruebas con personas:** `anda-probar`, `anda-libre`, `anda-demo`, `anda-go`, `anda-estatura`.

## Qué está probado

| Parte | Estado |
|---|---|
| Líneas y filtro de vibración, commit `cb26949` | Probado caminando el 16-dic por una persona, con y sin metrónomo |
| Servicio, voz y arreglo de audio | En la mesa. Falta caminar con el arreglo puesto |
| Menú 3D y paso a 2D | En la mesa |
| Giro rápido, recuperación, centrado y consumo en 3D | Experimental; apagado por defecto o con comando propio |
| **Este conjunto integrado** | **Solo pruebas automáticas en el Mac. No se ha instalado en la placa ni usado con gafas** |

Pruebas automáticas: 183 pasan en `src/anda_ar_v03`. Detalle de `tools/` y pendientes en [CONTINUAR.md](../CONTINUAR.md).

`unoq-v0.2.0-preview` se preparó pero nunca se etiquetó; su contenido está incluido aquí. No hay validación clínica.
