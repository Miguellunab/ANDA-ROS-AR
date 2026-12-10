#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
ENV_FILE="$REPO_DIR/.anda_unoq.env"

ARG_SDK=""
ARG_ROS=""
ARG_DATASET=""
ARG_PYTHON=""
INSTALL_DEPS=0
NO_BUILD=0

usage() {
  cat << 'EOF'
Uso: ./scripts/setup_uno_q.sh [opciones]

Detecta ROS 2 y el SDK de VITURE ya instalados en el Arduino UNO Q,
verifica dependencias mínimas, genera .anda_unoq.env y compila ANDA V0.3.3.

Opciones:
  --viture-sdk DIR    Ruta al directorio del SDK de VITURE Linux ARM64
  --ros-setup FILE    Ruta al setup.bash de ROS 2 (ej. /opt/ros/jazzy/setup.bash)
  --dataset-root DIR  Ruta opcional a las grabaciones P01
  --python BIN        Intérprete Python 3 (por defecto python3)
  --install-deps      Instala con apt los paquetes faltantes (requiere sudo)
  --no-build          Solo genera .anda_unoq.env sin compilar
  -h, --help          Muestra esta ayuda
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --viture-sdk) ARG_SDK="${2:?falta ruta}"; shift 2 ;;
    --ros-setup) ARG_ROS="${2:?falta ruta}"; shift 2 ;;
    --dataset-root) ARG_DATASET="${2:?falta ruta}"; shift 2 ;;
    --python) ARG_PYTHON="${2:?falta binario}"; shift 2 ;;
    --install-deps) INSTALL_DEPS=1; shift ;;
    --no-build) NO_BUILD=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Opcion desconocida: $1" >&2; usage; exit 2 ;;
  esac
done

if [[ -f "$ENV_FILE" ]]; then
  # shellcheck disable=SC1090
  source "$ENV_FILE"
fi

PYTHON_BIN="${ARG_PYTHON:-${PYTHON_BIN:-python3}}"
ROS_SETUP="${ARG_ROS:-${ROS_SETUP:-}}"
VITURE_SDK_DIR="${ARG_SDK:-${VITURE_SDK_DIR:-}}"
ANDA_DATASET_ROOT="${ARG_DATASET:-${ANDA_DATASET_ROOT:-}}"
ANDA_RECORDINGS_DIR="${ANDA_RECORDINGS_DIR:-$HOME/anda-recordings}"
ANDA_VITURE_CACHE="${ANDA_VITURE_CACHE:-$REPO_DIR/.runtime/viture_cache}"

# 1. Detectar ROS 2 existente si no se paso explicitamente
if [[ -z "$ROS_SETUP" ]]; then
  for cand in /opt/ros/jazzy/setup.bash /opt/ros/humble/setup.bash /opt/ros/*/setup.bash; do
    if [[ -f "$cand" ]]; then
      ROS_SETUP="$cand"
      break
    fi
  done
fi

# 2. Detectar VITURE SDK Linux ARM64 existente si no se paso explicitamente
if [[ -z "$VITURE_SDK_DIR" ]]; then
  for base in "$HOME" /opt /usr/local /srv; do
    [[ -d "$base" ]] || continue
    found_so="$(find "$base" -maxdepth 4 -name "libglasses.so" 2>/dev/null | head -n 1 || true)"
    if [[ -n "$found_so" ]]; then
      so_dir="$(dirname "$found_so")"
      parent_dir="$(dirname "$so_dir")"
      if [[ -f "$parent_dir/include/viture_glasses_provider.h" ]]; then
        VITURE_SDK_DIR="$parent_dir"
      elif [[ -f "$so_dir/include/viture_glasses_provider.h" ]]; then
        VITURE_SDK_DIR="$so_dir"
      else
        VITURE_SDK_DIR="$parent_dir"
      fi
      break
    fi
  done
fi

echo "=== Deteccion de entorno UNO Q ==="
echo "  Repo          : $REPO_DIR"
echo "  Python        : $PYTHON_BIN ($(command -v "$PYTHON_BIN" || echo NO ENCONTRADO))"
echo "  ROS 2 setup   : ${ROS_SETUP:-NO DETECTADO (se usara modo --direct)}"
echo "  VITURE SDK    : ${VITURE_SDK_DIR:-NO DETECTADO}"
echo "  Grabaciones   : $ANDA_RECORDINGS_DIR"

# 3. Comprobar dependencias faltantes en Linux
MISSING_APT=()
command -v g++ >/dev/null 2>&1 || MISSING_APT+=(g++)
command -v pkg-config >/dev/null 2>&1 || MISSING_APT+=(pkg-config)
if command -v pkg-config >/dev/null 2>&1; then
  pkg-config --exists sdl2 || MISSING_APT+=(libsdl2-dev)
  pkg-config --exists glesv2 || MISSING_APT+=(libgles2-dev)
else
  MISSING_APT+=(libsdl2-dev libgles2-dev)
fi
"$PYTHON_BIN" -c "import numpy" >/dev/null 2>&1 || MISSING_APT+=(python3-numpy)
"$PYTHON_BIN" -c "import yaml" >/dev/null 2>&1 || MISSING_APT+=(python3-yaml)
"$PYTHON_BIN" -c "import cv2" >/dev/null 2>&1 || MISSING_APT+=(python3-opencv)
"$PYTHON_BIN" -c "import pytest" >/dev/null 2>&1 || MISSING_APT+=(python3-pytest)
command -v ffmpeg >/dev/null 2>&1 || MISSING_APT+=(ffmpeg)

if [[ "${#MISSING_APT[@]}" -gt 0 ]]; then
  echo ""
  echo "Dependencias faltantes detectadas: ${MISSING_APT[*]}"
  if [[ "$INSTALL_DEPS" -eq 1 ]] && command -v apt-get >/dev/null 2>&1; then
    echo "Instalando paquetes con apt-get..."
    sudo apt-get update
    sudo apt-get install -y "${MISSING_APT[@]}"
  else
    echo "Para instalar unicamente lo que falta ejecuta:"
    echo "  sudo apt-get update && sudo apt-get install -y ${MISSING_APT[*]}"
  fi
fi

# 4. Comprobar regla udev para VITURE (VID 35ca) en Linux
if [[ "$(uname -s)" == "Linux" ]]; then
  if ! grep -Rqs "35ca" /etc/udev/rules.d/ 2>/dev/null; then
    echo ""
    echo "AVISO: No se detecto regla udev para VITURE (idVendor 35ca) en /etc/udev/rules.d/."
    echo "Si las gafas fallan al abrir USB sin root, crea la regla con:"
    echo '  echo '\''SUBSYSTEM=="usb", ACTION=="add", ATTRS{idVendor}=="35ca", MODE="0660", TAG+="uaccess"'\'' | sudo tee /etc/udev/rules.d/70-viture.rules'
    echo '  echo '\''SUBSYSTEM=="hidraw", KERNEL=="hidraw[0-9]*", ATTRS{idVendor}=="35ca", MODE="0660", TAG+="uaccess"'\'' | sudo tee -a /etc/udev/rules.d/70-viture.rules'
    echo "  sudo udevadm control --reload-rules && sudo udevadm trigger"
  fi
fi

# 5. Guardar configuracion local (.anda_unoq.env)
cat > "$ENV_FILE" << EOF
# Configuracion local de ANDA V0.3.3 para Arduino UNO Q (ignorada por git)
PYTHON_BIN="$PYTHON_BIN"
ROS_SETUP="$ROS_SETUP"
VITURE_SDK_DIR="$VITURE_SDK_DIR"
ANDA_DATASET_ROOT="$ANDA_DATASET_ROOT"
ANDA_RECORDINGS_DIR="$ANDA_RECORDINGS_DIR"
ANDA_VITURE_CACHE="$ANDA_VITURE_CACHE"
EOF

echo ""
echo "Configuracion guardada en: $ENV_FILE"

if [[ "$NO_BUILD" -eq 1 ]]; then
  exit 0
fi

# 6. Compilar nativo y paquete ROS 2 (si procede)
if [[ -n "$VITURE_SDK_DIR" ]]; then
  "$REPO_DIR/native/anda_linux_ar/build_linux_ar.sh"
else
  echo "AVISO: VITURE_SDK_DIR vacio; compilando nativo en modo --no-sdk (solo --mock)."
  "$REPO_DIR/native/anda_linux_ar/build_linux_ar.sh" --no-sdk
fi

if [[ -n "$ROS_SETUP" && -f "$ROS_SETUP" ]] && command -v colcon >/dev/null 2>&1; then
  WS_DIR="$REPO_DIR/.runtime/ros2_ws"
  mkdir -p "$WS_DIR/src"
  ln -sfn "$REPO_DIR/src/anda_ar_v03" "$WS_DIR/src/anda_ar_v03"
  echo "Compilando paquete ROS 2 anda_ar_v03 en $WS_DIR..."
  set +u
  # shellcheck disable=SC1090
  source "$ROS_SETUP"
  set -u
  (cd "$WS_DIR" && colcon build --symlink-install --packages-select anda_ar_v03)
else
  echo "ROS 2/colcon no configurado o no presente; el modo --direct sigue disponible."
fi

echo ""
echo "Setup completado. Siguiente paso sugerido:"
echo "  ./scripts/anda-unoq verify --synthetic"
echo "  ./scripts/anda-unoq run --eco"
