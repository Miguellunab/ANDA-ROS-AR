#!/bin/bash
# ANDA arranca primero y el resto de Linux después. Necesita sudo una sola vez:  sudo arranque_rapido.sh instalar | quitar
# Red, Drive, escritorio remoto y demás esperan a que ANDA esté LISTO (15 s como mucho: si ANDA falla, cargan igual y hay SSH).
# No quita ni desactiva nada: solo cambia el orden. Vale desde el siguiente encendido.
set -euo pipefail
D="${ANDA_ETC:-/etc/systemd}"          # ANDA_ETC: carpeta de ensayo, sin sudo
REGLA="${ANDA_ETC:-/etc/udev/rules.d}/99-zz-anda-arranque.rules"
[ "$(id -u)" = 0 ] || [ -n "${ANDA_ETC:-}" ] || { echo "Hace falta sudo" >&2; exit 1; }
recargar() { if [ -z "${ANDA_ETC:-}" ]; then systemctl daemon-reload; fi; }
LUEGO="NetworkManager wpa_supplicant ModemManager avahi-daemon tailscaled rclone-drive xrdp xrdp-sesman arduino-router arduino-app-cli adbd
       udisks2 accounts-daemon blueman-mechanism debos-grow-rootfs e2scrub_reap cron"
ORIGINAL=/usr/lib/systemd/system/systemd-user-sessions.service
SESIONES="$D/system/systemd-user-sessions.service"
MARCA="# ANDA: copia sin network.target, para no esperar a la red (arranque_rapido.sh)"
quitar() {     # solo los archivos que crea «instalar»
  local u
  for u in $LUEGO; do
    rm -f "$D/system/$u.service.d/anda-luego.conf"
    rmdir "$D/system/$u.service.d" 2>/dev/null || true
  done
  rm -f "$D/system/anda-prioridad.service" "$D/system/multi-user.target.wants/anda-prioridad.service" "$D/user/anda-ble-gatt.service.d/anda-rapido.conf"
  rmdir "$D/user/anda-ble-gatt.service.d" 2>/dev/null || true
  rm -f "$REGLA"
  if grep -qsxF "$MARCA" "$SESIONES"; then rm -f "$SESIONES"; fi
}
case "${1:-}" in
  instalar)
    [ ! -e "$SESIONES" ] || grep -qxF "$MARCA" "$SESIONES" || { echo "Ya hay un $SESIONES propio: no se toca nada" >&2; exit 1; }
    grep -qE '^After=.*\bnetwork\.target\b' "$ORIGINAL" || { echo "$ORIGINAL no es como se esperaba: no se toca nada" >&2; exit 1; }
    trap 'quitar; recargar; echo "Falló: se ha deshecho" >&2' ERR
    mkdir -p "$D/system/multi-user.target.wants" "$D/user/anda-ble-gatt.service.d"
    { echo "$MARCA"; sed -E '/^After=/s/ ?\bnetwork\.target\b//' "$ORIGINAL"; } > "$SESIONES"
    cat > "$D/system/anda-prioridad.service" <<'U'
[Unit]
Description=ANDA primero: el resto del sistema espera a que esté lista (15 s como mucho)

[Service]
Type=oneshot
RemainAfterExit=yes
TimeoutStartSec=20
ExecStart=/bin/sh -c 'i=0; while [ $$i -lt 75 ] && [ ! -e /run/user/1000/anda-servicio.listo ]; do sleep 0.2; i=$$((i+1)); done'

[Install]
WantedBy=multi-user.target
U
    ln -sf "$D/system/anda-prioridad.service" "$D/system/multi-user.target.wants/anda-prioridad.service"
    for u in $LUEGO; do
      mkdir -p "$D/system/$u.service.d"
      printf '[Unit]\nAfter=anda-prioridad.service\n' > "$D/system/$u.service.d/anda-luego.conf"
    done
    # El anuncio por Bluetooth miraba una vez por segundo si ya estaba encendido: ahora, cinco.
    cat > "$D/user/anda-ble-gatt.service.d/anda-rapido.conf" <<'U'
[Service]
ExecStartPre=
ExecStartPre=/bin/sh -c 'for i in $(seq 1 300); do busctl --system get-property org.bluez /org/bluez/hci0 org.bluez.Adapter1 Powered 2>/dev/null | grep -q true && exit 0; sleep 0.2; done; exit 1'
U
    # 74 particiones internas sin sistema de archivos daban ~800 unidades .device: 2,5 s de CPU en cada gestor de systemd.
    # Siguen en /dev con todos sus nombres; solo dejan de registrarse en systemd. Las que se montan tienen ID_FS_UUID y no cambian.
    # Se sustituye la etiqueta porque TAG-= no surte efecto en udev 257.
    cat > "$REGLA" <<'U'
SUBSYSTEM=="block", ENV{DEVTYPE}=="partition", KERNEL=="mmcblk0*", ENV{ID_FS_UUID}=="", TAG="anda"
U
    trap - ERR
    recargar
    echo "Listo. Se nota al volver a encender la placa." ;;
  quitar) quitar; recargar; echo "Vuelve el orden normal desde el siguiente encendido." ;;
  *) echo "Uso: sudo $0 instalar | quitar" >&2; exit 2 ;;
esac
