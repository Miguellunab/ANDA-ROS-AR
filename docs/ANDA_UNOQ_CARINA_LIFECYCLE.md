# Ciclo de vida de Carina en UNO Q

> **Experimento no integrado.** El código está en `platform/hardware` (commit `64e8c80`), no en `develop` ni en `main`: reestructura `anda_ar_linux.cpp` y es incompatible con la versión presentada, que usa ANDA VIO Lite.

La rama parte de `9c356d6` del laboratorio de Claude y usa Carina 2.4.3 para las pruebas físicas. `anda_carina_owner` es el único proceso del puente que carga el SDK y abre el proveedor y la cámara RGB opcional. `anda_ar_linux` conserva la ventana, el control UDP, el supervisor y el envío de poses y latidos de pérdida. El hijo intercambia muestras y comandos con el supervisor por un socket privado. El PID, el estado y la época del SDK se pueden consultar en la telemetría nativa.

## Adquisición y recuperación

| Señal | Respuesta |
| --- | --- |
| SDK consultable y sensores activos durante el arranque | Espera hasta 65 s desde la primera consulta. La biblioteca recibe las muestras durante toda la espera. |
| Pose con seguimiento | Se requieren 500 ms seguidos de pose válida, consultas frescas, IMU y estéreo que avancen y callback VIO reciente cuando está registrado. |
| Pose caducada o inválida | Se invalida la escena y se emite `status=1`. El render verifica por su cuenta una edad máxima de pose de 150 ms. La IMU vence a los 120 ms, el estéreo a los 300 ms, el callback de VIO a los 500 ms. Se comprueba que las marcas de cada flujo avancen, incluso cuando el contador de llamadas siga subiendo. |
| Pérdida sostenida de seguimiento con transporte activo | Tras 6 s en marcha, L1 reinicia el VIO. L1 tiene 2,5 s para devolver una consulta. Tras retornar se permite hasta 18 s para adquirir seguimiento antes de L2. |
| IMU o estéreo congelados alrededor de 2 s | Se omite el reset de pose y L2 recrea el proveedor. El supervisor espera hasta 10 s por la primera consulta del proveedor recreado y le da hasta 65 s de adquisición con transporte activo. |
| Doble congelación de transporte, L2 sin seguimiento, arranque bloqueado, llamada colgada o proceso caído | L3 sustituye el proceso. Un getter sin respuesta tiene un límite de 1,2 s y el arranque un límite de 12 s. El supervisor espera la salida del PID anterior antes de lanzar otro. Si el cierre ordenado excede 4 s, envía `SIGKILL`. Un proceso retenido temporalmente por el kernel deja ANDA en pérdida hasta que se pueda recoger. Los reintentos pasan de 1 a 16 s si el fallo se repite y vuelven a 1 s después de 5 s de seguimiento continuo. |
| Salto o divergencia detectados en ANDA con el SDK activo | Se oculta la escena y se adquiere un ancla nueva. La guardia geométrica no acciona un reset del SDK por sí sola. |

El callback de pose y el de VSync se registran como en el puente de macOS. En Linux, el callback de pose se usa como evidencia de avance y queda en la traza. La pose que se dibuja proviene de `get_gl_pose_carina`; E2cb queda en el laboratorio original porque su marco necesita validación. La autoexposición se configura tras arrancar cada proveedor. El modo de pantalla se negocia solo cuando se pide al arrancar la sesión.

Cada recuperación que reinicia el SDK cambia la época y descarta la pose, el agregado inercial y la escena en cola del mundo anterior. El render exige que la escena corresponda a la generación espacial recién adquirida. Si había un suelo establecido, el planificador conserva la altura del usuario y espera confirmación del suelo para volver a emitir referencias. En modo normal se confirma de pie con `scripts/anda-unoq set calib` o mediante el toque de suelo con `scripts/anda-unoq set touch`. El ancla fija de las etapas E2 se reserva para diagnóstico en suelo plano conocido.

## Validación sin gafas

```bash
# SDK con cabeceras oficiales y un directorio de trabajo exclusivo en el disco externo.
native/anda_linux_ar/build_linux_ar.sh --no-sdk --no-sdl --out-dir "$OUT"
c++ -std=c++17 -O2 -pthread -I "$SDK/include" \
  native/anda_linux_ar/src/carina_owner.cpp native/anda_linux_ar/test/fake_carina_sdk.cpp \
  -o "$OUT/anda_carina_owner"
python3 native/anda_linux_ar/test/check_owner.py "$OUT/anda_ar_linux" "$OUT/faults"
scripts/anda-v036 test
```

El SDK simulado se enlaza únicamente para pruebas. El arnés inicia el puente y el propietario reales e inyecta congelación de IMU y estéreo, marcas repetidas, poses inválidas, bloqueos durante arranque, L1, L2 y cierre, y muerte del proceso. También verifica que una escena sin generación o de una generación anterior sea descartada. `native/anda_linux_ar/test/replay_health.py` usa las trazas del laboratorio para aplicar los umbrales a grabaciones existentes a través de la misma política C++.

## Prueba física coordinada

1. Con el UNO Q accesible y sin otra sesión en curso, ejecuta `tools/carina_lab/carina-lab-mac deploy` desde este worktree. Usa `~/ANDA-UNOQ-carina-lifecycle`, compila la versión 2.4.3 y comprueba que el propietario sea el binario ligado a Carina. Confirma la ruta y los hashes con `tools/carina_lab/carina-lab-mac sdks`.
2. Ejecuta `tools/carina_lab/carina-lab-mac run E4 --script quieto`. Deja las gafas en posición normal sobre el soporte, frente a una escena con textura e iluminada. El guion espera al primer seguimiento aceptado antes de pedir movimiento. Repite al menos tres arranques en frío y registra el tiempo de cada uno.
3. Con las gafas en el soporte y la sesión identificada, envía `scripts/anda-unoq set reset-vio` en el UNO Q para verificar L1. Para probar el watchdog L3, identifica el PID exacto del propietario de esa sesión en `native.log`, comprueba que pertenece a `anda_carina_owner` y páusalo con `kill -STOP PID`. Comprueba que la pantalla quede negra, el latido de pérdida continúe, el propietario reaparezca con otro PID y la escena siga vacía hasta confirmar el suelo.
4. Con seguimiento y suelo confirmado, repite E4 en marcha. Conserva `native.log`, `poses.jsonl`, las trazas y el manifiesto. Los segmentos del propietario se guardan por proceso y el lector los une por tiempo monotónico. Compara tiempo hasta primer seguimiento, motivos de recuperación, tiempo hasta pose nueva y continuidad de latidos. La confirmación de suelo tras L3 es parte de la prueba de visibilidad.

La recuperación del USB y la presentación de negro en el OLED deben verificarse en la placa. Las pruebas locales comprueban el supervisor, la señal de pérdida y la invalidación de escenas.
