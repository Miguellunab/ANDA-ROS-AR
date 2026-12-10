#!/usr/bin/env bash
set -euo pipefail

LAB_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${LAB_DIR}/../.." && pwd)"

usage() {
    cat <<'EOF'
Uso: ./research/ai_lab/run_lab.sh <comando> [args...]

Comandos:
  build-image            Construye localhost/anda-ai-lab:export sobre localhost/anda-ros-ar:jazzy
  fetch-datasets         Descarga muestras estratificadas de ADE20K, SUNRGBD y COCOStuff
  export                 Exporta candidatos a ONNX FP32/INT8 y verifica paridad numérica
  eval                   Evalúa exactitud, seguridad y ablaciones en localhost/anda-ros-ar:jazzy
  benchmark              Mide latencia, FPS y RAM aislados en localhost/anda-ros-ar:jazzy
  visualize              Genera paneles comparativos y gráficas Pareto
  test                   Ejecuta pytest de ai_lab y de anda_ar_perception
EOF
}

run_export_ctr() {
    podman run --rm \
        --name "anda-ai-lab-export-$$" \
        -v "${REPO_ROOT}:/workspace:rw,z" \
        -w /workspace \
        localhost/anda-ai-lab:export \
        "$@"
}

run_runtime_ctr() {
    podman run --rm \
        --network=none \
        --name "anda-ai-lab-rt-$$" \
        -e PYTHONPATH=/workspace/src/anda_ar_perception:/workspace/research/ai_lab \
        -v "${REPO_ROOT}:/workspace:rw,z" \
        -w /workspace \
        localhost/anda-ros-ar:jazzy \
        "$@"
}

cmd="${1:-}"
shift || true

case "${cmd}" in
    build-image)
        podman build -t localhost/anda-ai-lab:export -f "${LAB_DIR}/Containerfile.export" "${LAB_DIR}"
        ;;
    fetch-datasets)
        run_export_ctr python3 /workspace/research/ai_lab/fetch_datasets.py "$@"
        ;;
    export)
        run_export_ctr python3 /workspace/research/ai_lab/export_models.py "$@"
        ;;
    eval)
        run_runtime_ctr python3 /workspace/research/ai_lab/evaluate_models.py "$@"
        ;;
    benchmark)
        run_runtime_ctr python3 /workspace/research/ai_lab/benchmark_runtime.py "$@"
        ;;
    visualize)
        run_export_ctr python3 /workspace/research/ai_lab/visualize_comparisons.py "$@"
        ;;
    test)
        run_runtime_ctr python3 -m pytest /workspace/src/anda_ar_perception/test /workspace/research/ai_lab/test_ai_lab.py -v "$@"
        ;;
    *)
        usage
        exit 2
        ;;
esac
