#!/usr/bin/env python3
"""rig.json de la app de calibración ChArUco (L0, R0 y L0->R0) -> configuración Kalibr/OpenVINS del motor.
Solo biblioteca estándar: corre en el PC o en la placa.

  rig_to_kalibr.py rig.json SALIDA/                         # 1) intrínsecos; T_cam_imu queda pendiente
  anda_calib imucam sesion.stream SALIDA/kalibr_imucam_chain.yaml > imucam.json   # 2) giro IMU->cámara y desfase
  rig_to_kalibr.py rig.json SALIDA/ --imucam imucam.json --p-imu-in-cam0 X,Y,Z [--imu-noise info.json]   # 3) final

Convenciones: rig.json usa p_destino = R·p_origen + t (ejes OpenCV). Kalibr: T_cam_imu lleva puntos de la IMU a la
cámara, t_imu = t_cam + timeshift_cam_imu. La traslación IMU->cámara no se mide con giros: se pasa a mano (metros,
posición de la IMU en el marco de la cámara izquierda) desde el diseño o una regla; si no se pasa queda 0 y se avisa.
Sin --imu-noise se usan valores de partida de una IMU MEMS de consumo, inflados x2, marcados en el YAML como supuestos.
"""
import argparse
import json
import math
import shutil
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
# Valores de partida (TUM-VI, BMI160, según OpenVINS) x2: no son una calibración de la unidad VITURE.
DEFAULT_NOISE = dict(gyroscope_noise_density=3.2e-4, gyroscope_random_walk=4.4e-5,
                     accelerometer_noise_density=5.6e-3, accelerometer_random_walk=1.7e-3)


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(len(b))) for j in range(len(b[0]))] for i in range(len(a))]


def T(R, t):
    return [list(R[0]) + [t[0]], list(R[1]) + [t[1]], list(R[2]) + [t[2]], [0.0, 0.0, 0.0, 1.0]]


def cam_block(name, optic, Tci, overlap, timeshift):
    model = {"fisheye": "equidistant", "pinhole": "radtan"}.get(optic["model"])
    if model is None:
        sys.exit(f"modelo óptico no soportado: {optic['model']}")
    K, D = optic["K"], [d[0] if isinstance(d, list) else d for d in optic["D"]][:4]
    if len(D) < 4:
        D += [0.0] * (4 - len(D))
    rows = "\n".join(f"    - [{', '.join(f'{v:.10g}' for v in r)}]" for r in Tci) if Tci else "    - REEMPLAZAR"
    out = [f"{name}:", "  T_cam_imu:", rows, f"  cam_overlaps: [{overlap}]", "  camera_model: pinhole",
           f"  distortion_coeffs: [{', '.join(f'{v:.10g}' for v in D)}]", f"  distortion_model: {model}",
           f"  intrinsics: [{K[0][0]:.10g}, {K[1][1]:.10g}, {K[0][2]:.10g}, {K[1][2]:.10g}]",
           f"  resolution: [{optic['size_px'][0]}, {optic['size_px'][1]}]", f"  rostopic: /{name}/image_raw"]
    if timeshift is not None:
        out.append(f"  timeshift_cam_imu: {timeshift:.6f}")
    return "\n".join(out)


def main():
    cli = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    cli.add_argument("rig")
    cli.add_argument("out")
    cli.add_argument("--imucam", help="JSON de anda_calib imucam")
    cli.add_argument("--p-imu-in-cam0", default=None, help="posición de la IMU en la cámara izquierda, metros: X,Y,Z")
    cli.add_argument("--imu-noise", help="JSON de anda_calib info (tramo quieto) para las densidades de ruido")
    cli.add_argument("--imu-hz", type=float, default=200, help="ritmo de IMU que ve el estimador (imu_hz del motor)")
    a = cli.parse_args()
    rig = json.loads(Path(a.rig).read_text())
    o = rig["optics"]
    lr = rig["transforms"]["left0_a_right0"]  # x_R0 = R x_L0 + t
    for k in ("left0", "right0"):
        if o[k].get("held_out_p95_px", 0) > 2.0:
            print(f"AVISO: {k} con p95 de validación {o[k]['held_out_p95_px']:.2f} px (> 2 px)", file=sys.stderr)
        if o[k].get("train_rms_px", 1) < 1e-3:
            print(f"AVISO: {k} con RMS {o[k]['train_rms_px']:.1e} px: parece una calibración sintética de prueba", file=sys.stderr)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    T0 = T1 = None
    shift = None
    notes = []
    if a.imucam:
        ic = json.loads(Path(a.imucam).read_text())
        R0 = ic["R_cam0_imu"]
        if a.p_imu_in_cam0:
            p = [float(x) for x in a.p_imu_in_cam0.split(",")]
        else:
            p = [0.0, 0.0, 0.0]
            notes.append("p_IinC de cam0 = 0 (sin medir): medir con regla o diseño y regenerar")
        T0 = T(R0, p)
        T1 = matmul(T(lr["R"], lr["t_m"]), T0)
        shift = ic["timeshift_cam_imu"]
        notes.append(f"giro IMU->cam0 y desfase de anda_calib imucam: residuo {ic['residual_rad_s']:.3f} rad/s, {ic['pairs']} pares")
    else:
        notes.append("T_cam_imu pendiente: ejecutar anda_calib imucam y volver a llamar con --imucam")
    head = ["%YAML:1.0", f"# Generado por rig_to_kalibr.py desde {Path(a.rig).resolve()}", "# cam0 = L0, cam1 = R0."]
    head += [f"# {n}" for n in notes]
    text = "\n".join(head + [cam_block("cam0", o["left0"], T0, 1, shift), cam_block("cam1", o["right0"], T1, 0, shift)]) + "\n"
    (out / "kalibr_imucam_chain.yaml").write_text(text)
    noise, src = dict(DEFAULT_NOISE), "SUPUESTO: valores de partida MEMS de consumo x2, no medidos en esta unidad"
    if a.imu_noise:
        info = json.loads(Path(a.imu_noise).read_text())
        if info.get("gyro_noise_density", -1) > 0 and info.get("acc_noise_density", -1) > 0:
            noise["gyroscope_noise_density"] = 2 * info["gyro_noise_density"]
            noise["accelerometer_noise_density"] = 2 * info["acc_noise_density"]
            src = "densidades medidas en reposo (anda_calib info) x2; random walk SUPUESTO"
    imu = (HERE / "config_viture/kalibr_imu_chain.yaml").read_text()
    for k, v in noise.items():
        imu = imu.replace(f"{k}: REEMPLAZAR", f"{k}: {v:.4g}")
    imu = imu.replace("update_rate: 200.0", f"update_rate: {a.imu_hz:.1f}")
    imu = imu.replace("# PLANTILLA: ruido de la IMU VITURE (Allan variance).", f"# {src}.")
    (out / "kalibr_imu_chain.yaml").write_text(imu)
    shutil.copy(HERE / "config_viture/estimator_config.yaml", out / "estimator_config.yaml")
    print(json.dumps({"out": str(out), "imu_to_cam": bool(T0), "notes": notes, "noise": src}, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
