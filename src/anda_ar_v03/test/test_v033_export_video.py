"""Pruebas unitarias para el exportador MP4 de sesiones ANDA V0.3.3."""

from __future__ import annotations

import math
from pathlib import Path

import cv2
import numpy as np

from anda_ar_v03.calibration import load_calibration_config
from anda_ar_v03.export_session_video import export_session_to_mp4
from anda_ar_v03.session_io import SessionRecorder
from anda_ar_v03.spatial_core import SpatialFloorCore


REPO_ROOT = Path(__file__).resolve().parents[3]
V033_PROFILE = REPO_ROOT / "config" / "v033" / "viture_v033_profile.yaml"


def _ros_ypr_to_gl_pose(pos_ros: np.ndarray, yaw_deg: float, pitch_deg: float, roll_deg: float = 0.0) -> list[float]:
    cy = math.cos(math.radians(yaw_deg) * 0.5)
    sy = math.sin(math.radians(yaw_deg) * 0.5)
    cp = math.cos(math.radians(pitch_deg) * 0.5)
    sp = math.sin(math.radians(pitch_deg) * 0.5)
    cr = math.cos(math.radians(roll_deg) * 0.5)
    sr = math.sin(math.radians(roll_deg) * 0.5)

    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return [float(-pos_ros[1]), float(pos_ros[2]), float(-pos_ros[0]), float(w), float(-y), float(z), float(-x)]


def test_export_session_to_mp4_reconstructs_cues_clock_offset_and_incidents(tmp_path: Path):
    calib = load_calibration_config(V033_PROFILE)
    core = SpatialFloorCore(calib, auto_calibrate_on_lock=True)

    sdir = tmp_path / "session_synth"
    rec = SessionRecorder(sdir, meta={"version": "0.3.3-preview", "calibration": calib.to_dict()})
    rec.write_event(1_000_000_000, "PARAMS_SNAPSHOT", {"param_rev": 0, "calibration": calib.to_dict()})

    # Simular reloj C++ steady_clock desplazado +500s frente a Python monotonic_ns
    clock_off_ns = 500_000_000_000
    rgb_img = np.full((360, 640, 3), 65, dtype=np.uint8)
    ok, jpg = cv2.imencode(".jpg", rgb_img)
    assert ok
    jpg_bytes = jpg.tobytes()

    for i in range(18):
        py_ns = 1_000_000_000 + i * 100_000_000  # 1.7s span
        cpp_ns = py_ns + clock_off_ns
        t_s = py_ns * 1e-9
        pitch = 64.0 if i < 12 else 12.0  # incluye tramo ACTIVE_VISIBLE y ACTIVE_GAZE_HIDDEN
        pos = np.array([i * 0.04, 0.0, 2.15])
        p_gl = _ros_ypr_to_gl_pose(pos, 0.0, pitch)
        rec.write_pose({"mono_ns": cpp_ns, "seq": i + 1, "gen": 1, "status": 0, "pose": p_gl})
        rec.write_frame(jpg_bytes, cpp_ns, py_ns, i, 640, 360)

        core.ingest_gl_pose(p_gl, cpp_ns, 1, 0, t_s)
        st = core.step(t_s)
        rec.write_state(
            {
                "mono_ns": py_ns,
                "t_rel_s": round(i * 0.1, 3),
                "gen": st.recenter_gen,
                "pose_status": st.pose_status,
                "pos_ros": [round(float(v), 4) for v in st.pos_ros],
                "ypr_deg": [round(float(v), 2) for v in st.ypr_deg],
                "state_code": st.state_code,
                "motion_state": st.motion_state,
                "is_moving": st.is_moving,
                "speed_mps": round(float(st.speed_mps), 3),
                "v_comp_mps": round(float(st.v_comp_mps), 3),
                "az_rms": round(float(st.az_rms), 3),
                "effective_motion_hz": round(float(st.effective_motion_hz), 2),
                "motion_biquad_fs_hz": round(float(st.motion_biquad_fs_hz), 2),
                "motion_filter_rate_mode": st.motion_filter_rate_mode,
                "heading_mode": st.heading_mode,
                "track_heading_deg": round(float(st.track_heading_deg), 2),
                "move_heading_deg": round(float(st.move_heading_deg), 2) if st.move_heading_deg is not None else None,
                "head_yaw_deg": round(float(st.head_yaw_deg), 2),
                "head_vs_track_deg": round(float(st.head_vs_track_deg), 2),
                "anticipate_progress": round(float(st.anticipate_progress), 3),
                "gaze_gate_enabled": st.gaze_gate_enabled,
                "gaze_down_active": st.gaze_down_active,
                "gaze_opacity": round(float(st.gaze_opacity), 3),
                "down_gaze_enter_deg": round(float(st.down_gaze_enter_deg), 1),
                "down_gaze_exit_deg": round(float(st.down_gaze_exit_deg), 1),
                "near_proximity_enabled": st.near_proximity_enabled,
                "near_min_dist_m": round(float(st.near_min_dist_m), 3),
                "first_visible_dist_m": round(float(st.first_visible_dist_m), 3) if st.first_visible_dist_m is not None else None,
                "oled_near_bound_m": round(float(st.oled_near_bound_m), 3) if st.oled_near_bound_m is not None else None,
                "wasted_near_oled_pct": round(float(st.wasted_near_oled_pct), 1) if st.wasted_near_oled_pct is not None else None,
                "world_lines": st.world_lines,
                "glasses_visible_lines": st.glasses_visible_lines,
                "retiring_lines": st.retiring_lines,
                "param_rev": 0,
                "cues": [
                    {
                        "id": ln.line_id,
                        "tr": ln.track_id,
                        "row": ln.row_index,
                        "x": round(float(ln.center_xy[0]), 4),
                        "y": round(float(ln.center_xy[1]), 4),
                        "z": round(float(ln.z_floor_m), 4),
                        "d": round(float(ln.dist_along_track_m), 3),
                        "len": round(float(ln.length_m), 3),
                        "th_cm": round(float(ln.thickness_m * 100.0), 2),
                        "op": round(float(ln.opacity), 3),
                        "vis": bool(ln.in_glasses_fov),
                        "ret": bool(ln.is_retiring),
                    }
                    for ln in st.lines_snapshot
                ],
            }
        )
        if i == 8:
            rec.write_event(py_ns, "USER_INCIDENT_MARK", {"mark_id": 1, "t_rel_s": 0.8})

    rec.close()
    summary = export_session_to_mp4(sdir, fps=10.0)
    assert summary.output_mp4.is_file()
    assert abs(summary.duration_s - 1.7) < 0.05
    assert summary.incident_times_s == [(1, 0.8)]

    cap = cv2.VideoCapture(str(summary.output_mp4))
    assert cap.isOpened()
    assert int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)) == 1280
    assert int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)) == 576
    assert int(cap.get(cv2.CAP_PROP_FRAME_COUNT)) >= 17
    ok_read, frame = cap.read()
    cap.release()
    assert ok_read and frame is not None and frame.shape == (576, 1280, 3)
