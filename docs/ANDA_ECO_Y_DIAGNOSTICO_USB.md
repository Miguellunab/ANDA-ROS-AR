# Modo ANDA ECO, Herramienta 6DoF-Only y Aislamiento de Fallos USB

Guia operativa para aislar la estabilidad del seguimiento **6DoF** de las **VITURE Luma Ultra (Carina)** reduciendo carga termica/electrica y diagnosticando los dos controladores USB del portatil.

---

## 1. Matriz ANDA ECO: que controla el SDK vs Fedora / Manual

Verificado directamente sobre los headers y simbolos exportados (`nm -D libglasses.so`) del **VITURE Glasses SDK v2.4.3**:

| Parametro ECO | Controlable desde SDK v2.4.3 | Como lo aplica ANDA / Recomendacion |
| --- | --- | --- |
| **Brillo de pantalla** | Si (`xr_device_provider_set_brightness_level`, rango `[0, 8]`) | `viture-6dof-eco` lo fija en `0` por defecto (`--brightness 0`) |
| **Volumen altavoces** | Si (`xr_device_provider_set_volume_level`, rango `[0, 8]`) | `viture-6dof-eco` lo fija en `0` por defecto |
| **Film electrocromico** | Si (`xr_device_provider_set_film_mode`, `0.0f` = apagado) | `viture-6dof-eco` lo fija en `0.0f` por defecto |
| **Duty cycle de pixel** | Si (`xr_device_provider_set_duty_cycle`, `VITURE_DUTY_CYCLE_L = 30%`) | Opt-in con `--eco-duty-cycle` |
| **Modo 60 Hz (`1080p@60`)** | Si (`xr_device_provider_set_display_mode`, `0x31`) | Opt-in con `--set-60hz` (o desde KDE Plasma para no tocar la salida grafica de Codex) |
| **Callbacks innecesarios** | Si (`register_callbacks_carina(h, NULL, NULL, NULL, NULL)`) | `viture-6dof-eco` **no** registra camaras laterales, IMU ni VSync |
| **Camara frontal RGB (`0c45:636b`)** | Separada (UVC) | `viture-6dof-eco` **no** incluye `viture_camera_provider.h` ni abre `/dev/video*` |
| **Polling 6DoF bajo** | Si (`get_gl_pose_carina` bajo demanda) | Por defecto `30 Hz` (`--rate-hz 30`) |
| **Pantalla negra / apagada** | **No** (no existe comando OLED-off en SDK) | En Fedora KDE: fondo negro / modo espejo o conectar directo al USB-C sin HDMI |
| **LEDs esteticos en patillas** | **No** (sin API publica en SDK v2.4.3) | Desactivar manualmente si el firmware/app oficial lo permite |
| **Sensor de temperatura** | **No** en Carina (solo en `viture_device.h` Gen1/Gen2) | Supervision tactil manual y cortes breves (`--duration 15`) |

---

## 2. Topologia USB dual del ASUS ZenBook UM431DA

El portatil tiene **dos controladores PCI xHCI independientes**:

| Controlador PCI | ID PCI | Root Hubs | Dispositivos internos conocidos |
| --- | --- | --- | --- |
| **`0000:03:00.3`** | `1022:15e0` | `usb1` (480M), `usb2` (10G) | Puerto donde ocurrio `HC died; cleaning up` tras `error -71` / `stop endpoint` |
| **`0000:03:00.4`** | `1022:15e1` | `usb3` (480M), `usb4` (10G) | Hub interno `3-2` (`05e3:0608`: webcam laptop + Bluetooth) y puertos libres restantes |

> **Nota:** Si `0000:03:00.3` sufrio `HC died`, `usb1`/`usb2` no vuelven a enumerar dispositivos hasta reiniciar el equipo o usar un puerto conectado al segundo controlador (`0000:03:00.4`).

---

## 3. Hipotesis tecnicas para aislar el origen del fallo (sin asumir alimentacion)

1. **Quirk/bloqueo del controlador xHCI `0000:03:00.3` (`1022:15e0`)**: En nuestras pruebas previas, `libcarina_vio` emitio `USBDEVFS_CLEAR_HALT` sobre el endpoint `0x82` y el controlador `03:00.3` acabo fallando con `xHCI host not responding to stop endpoint command`. Probar en `0000:03:00.4` (`1022:15e1`) comprueba inmediatamente si el fallo es especifico del primer controlador.
2. **Integridad de senal del adaptador HDMI -> USB-C o cable**: El error `-71` (`EPROTO`) en USB 2.0 High-Speed tambien aparece por cableado/adaptador con ruido o negociacion inestable. Probar conexion **directa al puerto USB-C** (solo datos, sin adaptador) separa si el culpable es el adaptador.
3. **Carga de energia/temperatura**: Pantalla a brillo alto + VIO + camaras simultaneas elevan consumo y temperatura. El modo **ANDA ECO** (`--brightness 0`, `vol=0`, `film=0`, `60 Hz`, sin callbacks extra, 10–15 s) reduce la carga al minimo.
4. **Carga especifica de 6DoF vs 3DoF / callbacks**: Comparar `--dof 3` vs `--dof 6` en `viture-6dof-eco` (ya sin callbacks de camaras laterales ni IMU) aisla si el bloqueo ocurre solo cuando el motor SLAM/VIO 6DoF activa las camaras internas.

---

## 4. Comandos sencillos y supervisados para tus pruebas

Todos los comandos siguientes son breves (10–15 s), solo leen pose (`6DoF`/`3DoF`) y **se detienen automaticamente** si desaparece el USB en `sysfs` o si hay 5 errores seguidos del SDK:

### Paso A: Identificar en vivo en que controlador cayo el puerto que probaste

```bash
cd /home/miguel/Documentos/anda-viture-hardware-bridge
./scripts/viture-usb-map --watch
```

Enchufa las gafas en el otro puerto USB del portatil y verifica que aparezcan bajo **`PCI 0000:03:00.4`** (buses `usb3`/`usb4`). Pulsa `Ctrl+C` cuando lo tengas identificado.

### Paso B: Prueba minima 3DoF ECO (10 s) como linea base

```bash
./scripts/viture-6dof-eco --dof 3 --duration 10
```

### Paso C: Prueba minima exclusiva de 6DoF ECO (15 s) y grabacion CSV

```bash
./scripts/viture-6dof-eco --dof 6 --duration 15 --record-csv .viture-captures/eco_6dof_pose.csv
python3 scripts/viture-analyze-csv.py .viture-captures/eco_6dof_pose.csv
```

*(Opcional si quieres forzar 60 Hz y duty cycle bajo desde el SDK: añade `--set-60hz --eco-duty-cycle`.)*

### Paso D: Comprobacion rapida de salud del bus tras cada prueba

```bash
./scripts/viture-usb-map
```

### Criterios de parada inmediata

- Si notas calentamiento anormal en la patilla izquierda/puente nasal, desconecta las gafas de inmediato.
- Si `viture-6dof-eco` imprime `stop_reason=usb_disconnected` o `stop_reason=consecutive_sdk_errors`, o si `./scripts/viture-usb-map` muestra `HC died` o `error -71`, **no repitas en ese mismo puerto/adaptador**: anota en cual controlador ocurrio (`03:00.3` vs `03:00.4`) y pasamos a la siguiente hipotesis (conexion USB-C directa o alimentacion externa PD).
