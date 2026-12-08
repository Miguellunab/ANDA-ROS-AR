"""Publication-grade PNG chart generator for ANDA Multisensor Benchmark."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Dict, List

import numpy as np

from research.multisensor_benchmark.charts import PALETTE, MultiPanelFigure
from research.multisensor_benchmark.loader import DEFAULT_RESULTS_ROOT, SESSIONS


def generate_all_charts(
    signal_arrays: Dict[str, Dict[str, np.ndarray]],
    signal_reports: Dict[str, Dict[str, Any]],
    stereo_summary: Dict[str, Any],
    results_root: Path = DEFAULT_RESULTS_ROOT,
) -> List[Path]:
    created: List[Path] = []
    charts_dir = results_root / "Charts"
    charts_dir.mkdir(parents=True, exist_ok=True)

    # 1. Per-session 4-panel signal & visibility timeline
    for name in SESSIONS:
        arr = signal_arrays[name]
        rep = signal_reports[name]
        replay_m = json.loads((results_root / name / "v031_replay_metrics.json").read_text(encoding="utf-8"))
        t_p = arr["t_pose"]
        t_bp = arr["t_bp"]
        dur = float(rep["duration_s"])

        fig = MultiPanelFigure(
            1600,
            1060,
            f"Analisis Multisensorial: {name}",
            subtitle=(
                f"Duracion={dur:.2f}s | IMU={rep['timing']['imu_hz']}Hz | 6DoF={rep['timing']['pose_cur_hz']}Hz | "
                f"Pasos={rep['motion_only_gait_analysis']['steps_detected']} | "
                f"Dist V0.3.1={replay_m['total_distance_m']:.2f}m vs Comp={rep['motion_only_gait_analysis']['compensated_walk_distance_m']:.2f}m"
            ),
        )

        p1 = fig.add_panel((24, 72, 1552, 220), "1. Inclinacion de Cabeza (Pitch) y Eventos de Seguimiento / Gaps", "Pitch (deg)", xlim=(0, dur), ylim=(-10, 95))
        p2 = fig.add_panel((24, 304, 1552, 220), "2. Velocidad 6DoF Bruta vs Compensada (Cuello) y Segmentos Marcha/Pausa", "Vel (m/s)", xlim=(0, dur))
        p3 = fig.add_panel((24, 536, 1552, 220), "3. Aceleracion Vertical Mundial Filtrada (0.85-3.0 Hz) y Pasos Detectados", "az_bp (m/s2)", xlim=(0, dur))
        p4 = fig.add_panel((24, 768, 1552, 255), "4. Jerk IMU p99 (Manipulacion) y Cadencia Angular |w|", "Jerk / |w|", xlabel="Tiempo de sesion (s)", xlim=(0, dur))

        # Shade tracking losses & RGB gaps & handling
        for loss in replay_m.get("tracking_loss_intervals", []):
            p1.shade_x(loss["t_start_s"], loss["t_end_s"], (220, 38, 38, 45), label="TRACKING_LOST")
        for g in rep["timing"].get("rgb_gaps_gt_80ms", []):
            p1.shade_x(g["t_s"], g["t_s"] + g["host_gap_ms"] * 1e-3, (217, 119, 6, 55), label="RGB GAP >80ms")
        for h_int in rep["motion_only_gait_analysis"].get("handling_intervals", []):
            for pnl in (p1, p2, p3, p4):
                pnl.shade_x(h_int["t_start_s"], h_int["t_end_s"], (124, 58, 237, 55), label="Ajuste/Manipulacion" if pnl is p1 else None)
        for w_int in rep["motion_only_gait_analysis"].get("walking_intervals", []):
            p2.shade_x(w_int["t_start_s"], w_int["t_end_s"], (22, 163, 74, 35), label="Marcha detectada")

        p1.hline(15.0, PALETTE["slate"], dashed=True, label="Umbral mirar abajo (15 deg)")
        p1.line(t_p, arr["ypr_deg"][:, 1], PALETTE["blue"], width=2, label="Pitch cabeza")

        p2.line(t_p, arr["v_raw"], PALETTE["cyan"], width=2, label="v_6DoF bruta")
        p2.line(t_p, arr["v_comp"], PALETTE["dark"], width=2, label="v_comp (sin arco cuello)")

        p3.hline(0.36, PALETTE["amber"], dashed=True, label="Umbral paso (0.36 m/s2)")
        p3.line(t_bp, arr["az_bp"], PALETTE["teal"], width=2, label="az_world (0.85-3.0Hz)")
        steps = arr["step_times"]
        if len(steps):
            step_vals = np.interp(steps, t_bp, arr["az_bp"])
            p3.scatter(steps, step_vals, PALETTE["red"], radius=4, label=f"Pasos ({len(steps)})")

        p4.hline(850.0, PALETTE["purple"], dashed=True, label="Umbral manipulacion (850 m/s3)")
        p4.line(t_p, arr["jerk_p99"], PALETTE["purple"], width=2, label="IMU Jerk p99 (m/s3)")
        p4.line(t_p, arr["gyr_rms"] * 300.0, PALETTE["amber"], width=2, label="|w| RMS x300 (rad/s)")

        out_s = results_root / name / f"{name}_signals_timeline.png"
        fig.save(out_s)
        created.append(out_s)

    # 2. 2x2 BEV Trajectories colored by motion state
    bev_fig = MultiPanelFigure(
        1500,
        1180,
        "Trayectorias BEV 6DoF Clasificadas por Estado de Movimiento (Sin Camara RGB)",
        subtitle="Verde = Marcha real | Ambar = Pausa / Giro de cabeza estatico | Morado = Ajuste/Manipulacion | S=Inicio, E=Fin",
    )
    rects = [(24, 72, 718, 520), (758, 72, 718, 520), (24, 608, 718, 520), (758, 608, 718, 520)]
    for idx, name in enumerate(SESSIONS):
        arr = signal_arrays[name]
        rep = signal_reports[name]
        pos = arr["pos_ros"]
        st = arr["state_arr"]
        segs = []
        # Split into contiguous segments by state (2=walk, 3=handling, else static/pause)
        grp = np.where(st == 2, 2, np.where(st == 3, 3, 0))
        i0 = 0
        col_map = {2: (PALETTE["green"], "Marcha"), 3: (PALETTE["purple"], "Manipulacion"), 0: (PALETTE["amber"], "Pausa/Cabeza")}
        while i0 < len(grp):
            g = int(grp[i0])
            i1 = i0 + 1
            while i1 < len(grp) and int(grp[i1]) == g:
                i1 += 1
            sl = slice(max(0, i0 - 1), i1)
            col, lbl = col_map[g]
            segs.append({"x": pos[sl, 0], "y": pos[sl, 1], "color": col, "width": 3, "label": lbl})
            i0 = i1
        markers = [
            {"x": pos[0, 0], "y": pos[0, 1], "color": PALETTE["blue"], "radius": 6, "text": "S"},
            {"x": pos[-1, 0], "y": pos[-1, 1], "color": PALETTE["red"], "radius": 6, "text": "E"},
        ]
        title = (
            f"{name} (V0.3.1={rep['six_dof_kinematics']['raw_6dof_path_xy_m']:.2f}m | "
            f"Comp={rep['motion_only_gait_analysis']['compensated_walk_distance_m']:.2f}m | "
            f"Pasos={rep['motion_only_gait_analysis']['steps_detected']})"
        )
        bev_fig.add_bev_panel(rects[idx], title, segs, markers=markers)

    bev_path = charts_dir / "01_bev_trajectories_comparison.png"
    bev_fig.save(bev_path)
    created.append(bev_path)

    # 3. Pose VIO & Prediction & Neck-Pivot & B03 Adjustment Forensics (2x2)
    for_fig = MultiPanelFigure(
        1600,
        960,
        "Forense de Poses Carina (pose_vio 4x4, pose_predicted 12ms), Arco de Cuello (B01) y Ajuste Manual (B03)",
        subtitle="Evidencia cuantitativa extraida directamente de los SQLite multisensoriales",
    )
    # Panel A: pose_predicted vs ZOH rotation error (deg)
    pa = for_fig.add_panel((24, 72, 764, 410), "Error de Rotacion a t+12ms: ZOH (pose_current) vs pose_predicted", "Error Rot (deg)", ylim=(0.0, 1.55))
    xs = np.arange(len(SESSIONS), dtype=np.float64)
    zoh_meds = [signal_reports[n]["pose_predicted_vs_current"]["zoh_rot_err_deg_med"] for n in SESSIONS]
    pred_meds = [signal_reports[n]["pose_predicted_vs_current"]["pred_rot_err_deg_med"] for n in SESSIONS]
    zoh_p95 = [signal_reports[n]["pose_predicted_vs_current"]["zoh_rot_err_deg_p95"] for n in SESSIONS]
    pred_p95 = [signal_reports[n]["pose_predicted_vs_current"]["pred_rot_err_deg_p95"] for n in SESSIONS]
    short_lbls = ["B01", "B02", "B03", "B04"]
    pa.bars(xs - 0.18, zoh_p95, 0.32, PALETTE["slate"], label="ZOH p95 (deg)", x_labels=short_lbls)
    pa.bars(xs + 0.18, pred_p95, 0.32, PALETTE["cyan"], label="Predicted 12ms p95 (deg)")

    # Panel B: B01 neck-pivot velocity vs omega
    pb = for_fig.add_panel((812, 72, 764, 410), "B01 (Sin Caminar): Velocidad 6DoF Falsa por Giro de Cabeza (r_cuello)", "Vel XY (m/s)", xlabel="Tiempo (s)", xlim=(0, 25))
    arr_b1 = signal_arrays["P01_B01_Cabeza_Estatica"]
    pb.line(arr_b1["t_pose"], arr_b1["v_raw"], PALETTE["red"], width=2, label="v_6DoF bruta (falso mov)")
    pb.line(arr_b1["t_pose"], arr_b1["v_comp"], PALETTE["green"], width=2, label="v_comp (compensada r=13cm)")
    pb.hline(0.15, PALETTE["slate"], dashed=True, label="Umbral V0.3.1 (0.15 m/s)")

    # Panel C: B03 glasses adjustment zoom (t=4..11s)
    pc_p = for_fig.add_panel((24, 510, 764, 410), "B03 Zoom t=4..11s: Ajuste Manual de Gafas (Jerk vs Marcha)", "Jerk / az_bp", xlabel="Tiempo (s)", xlim=(4.0, 11.0))
    arr_b3 = signal_arrays["P01_B03_Caminata_Abajo"]
    m3_p = (arr_b3["t_pose"] >= 4.0) & (arr_b3["t_pose"] <= 11.0)
    m3_i = (arr_b3["t_bp"] >= 4.0) & (arr_b3["t_bp"] <= 11.0)
    for h_int in signal_reports["P01_B03_Caminata_Abajo"]["motion_only_gait_analysis"].get("handling_intervals", []):
        pc_p.shade_x(h_int["t_start_s"], h_int["t_end_s"], (124, 58, 237, 50), label="Ajuste detectado")
    pc_p.line(arr_b3["t_pose"][m3_p], arr_b3["jerk_p99"][m3_p], PALETTE["purple"], width=2, label="IMU Jerk p99 (m/s3)")
    pc_p.line(arr_b3["t_bp"][m3_i], arr_b3["az_bp"][m3_i] * 250.0, PALETTE["teal"], width=2, label="az_bp x250")

    # Panel D: Motion-only vs V0.3.1 false movement in B01 + step counts
    pd_p = for_fig.add_panel((812, 510, 764, 410), "Clasificacion Sin RGB: % Tiempo en Marcha (V0.3.1 vs Propuesta IMU+6DoF)", "% Tiempo", xlabel="Sesion", ylim=(0.0, 112.0))
    v031_walk = [signal_reports[n]["six_dof_kinematics"]["v031_is_moving_pct"] for n in SESSIONS]
    prop_walk = [signal_reports[n]["motion_only_gait_analysis"]["walking_pct"] for n in SESSIONS]
    pd_p.bars(xs - 0.18, v031_walk, 0.32, PALETTE["amber"], label="V0.3.1 is_moving %", x_labels=short_lbls)
    pd_p.bars(xs + 0.18, prop_walk, 0.32, PALETTE["green"], label="Propuesta IMU+6DoF %")

    for_path = charts_dir / "02_forensics_vio_pred_neck_b03.png"
    for_fig.save(for_path)
    created.append(for_path)

    # 4. Stereo Benchmark Pareto & Epipolar Rectification Chart
    st_fig = MultiPanelFigure(
        1600,
        820,
        "Estereo Grayscale: Alineacion Epipolar y Presupuesto CPU/Latencia (Objetivo UNO Q 2GB)",
        subtitle="Izquierda: Error vertical |dy| antes vs despues de cuasi-rectificacion | Derecha: Latencia 1-hilo y % CPU estimado a 5 Hz",
    )
    sa = st_fig.add_panel((24, 72, 680, 700), "Error Vertical Epipolar |dy| (px): Raw vs Quasi-Rect", "Error vertical |dy| (px)", xlabel="Sesion")
    raw_dy = [stereo_summary["session_stereo_audits"][n]["epipolar_and_quasi_rectification"]["raw_dy_abs_p95_px"] for n in SESSIONS]
    post_dy = [stereo_summary["session_stereo_audits"][n]["epipolar_and_quasi_rectification"]["post_rect_dy_abs_p95_px"] for n in SESSIONS]
    sa.bars(xs - 0.18, raw_dy, 0.32, PALETTE["red"], label="Raw |dy| p95 (px)", x_labels=short_lbls)
    sa.bars(xs + 0.18, post_dy, 0.32, PALETTE["green"], label="Quasi-Rect |dy| p95 (px)")

    sb = st_fig.add_panel((728, 72, 848, 700), "Latencia 1-Hilo Apple Silicon (ms) y Estimacion UNO Q a 5 Hz (%)", "Latencia 1-hilo (ms)", xlabel="Metodo")
    rows_b = stereo_summary["methods_benchmark"]
    mx = np.arange(len(rows_b), dtype=np.float64)
    m_lbls = [r["method"].replace("_", "\n")[:16] for r in rows_b]
    # Short clean labels
    short_m = ["M1 Raw\nBM640", "M2 Rect\nBM640", "M2 Rect\nBM320", "M2 Rect\nBM-ROI", "M3 Rect\nSGBM640", "M3 Rect\nSGBM320", "M3 Rect\nSGBM-ROI", "M4 Sparse\nEpi", "M5 SGBM\n+vDisp"]
    lat_1t = [r["latency_1thread_med_ms"] for r in rows_b]
    uno_5hz = [r["unoq_cpu_at_5hz_1core_pct"] for r in rows_b]
    sb.bars(mx - 0.18, lat_1t, 0.34, PALETTE["blue"], label="Latencia 1-hilo Mac (ms)", x_labels=short_m[:len(rows_b)])
    sb.bars(mx + 0.18, uno_5hz, 0.34, PALETTE["purple"], label="Est. UNO Q CPU @5Hz (%)")

    st_path = charts_dir / "03_stereo_epipolar_and_benchmark.png"
    st_fig.save(st_path)
    created.append(st_path)

    return created
