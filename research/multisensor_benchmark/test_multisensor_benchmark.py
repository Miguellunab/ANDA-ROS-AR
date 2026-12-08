"""Unit tests for the ANDA Multisensor Benchmark offline investigation."""

from __future__ import annotations

import math
from pathlib import Path
import sqlite3
import struct

import numpy as np
import pytest

from research.multisensor_benchmark.loader import MultisensorSession, PoseStreamData, ImuData, VioPoseData
from research.multisensor_benchmark.signal_analysis import (
    analyze_motion_only_gait_and_events,
    analyze_pose_vio,
    biquad_bandpass_coeffs,
    run_biquad,
)
from research.multisensor_benchmark.stereo_lab import _fit_v_disparity_floor, _sparse_epipolar_match


def _build_synthetic_db(db_path: Path) -> None:
    con = sqlite3.connect(str(db_path))
    con.executescript("""
        PRAGMA user_version = 1;
        CREATE TABLE metadata(key TEXT PRIMARY KEY, value TEXT NOT NULL);
        CREATE TABLE events(
            stream INTEGER NOT NULL, sequence INTEGER NOT NULL, host_ns INTEGER NOT NULL,
            sdk_time REAL, sdk_ns INTEGER, sdk_sequence INTEGER, query_end_ns INTEGER,
            width INTEGER, height INTEGER, mask INTEGER, result INTEGER, status INTEGER,
            state_id INTEGER, state_value INTEGER, payload BLOB,
            PRIMARY KEY(stream, sequence)
        );
        CREATE TABLE counts(
            stream INTEGER PRIMARY KEY, received INTEGER NOT NULL, written INTEGER NOT NULL,
            invalid INTEGER NOT NULL, queue_dropped INTEGER NOT NULL
        );
    """)
    con.execute("INSERT INTO metadata VALUES ('format', 'anda-multisensor')")
    con.execute("INSERT INTO metadata VALUES ('start_host_ns', '1000000000')")
    con.execute("INSERT INTO metadata VALUES ('end_host_ns', '3000000000')")
    # 1 IMU row
    imu_blob = struct.pack("<6f", 0.0, 0.0, 9.81, 0.0, 0.0, 0.0)
    con.execute(
        "INSERT INTO events(stream, sequence, host_ns, sdk_time, payload) VALUES (3, 1, 1500000000, 0.5, ?)",
        (imu_blob,),
    )
    con.execute("INSERT INTO counts VALUES (3, 1, 1, 0, 0)")
    con.commit()
    con.close()


def test_loader_is_strictly_read_only(tmp_path: Path) -> None:
    db = tmp_path / "session.sqlite3"
    _build_synthetic_db(db)
    with MultisensorSession(tmp_path) as sess:
        assert sess.duration_s == pytest.approx(2.0, abs=1e-6)
        imu = sess.load_imu()
        assert len(imu.t_s) == 1
        assert imu.acc[0, 2] == pytest.approx(9.81, abs=1e-4)
        with pytest.raises(sqlite3.OperationalError):
            sess._conn.execute("INSERT INTO metadata VALUES ('hack', '1')")


def test_pose_vio_detects_4x4_orthonormal_vectors() -> None:
    # Construct 20 samples of truncated 4x4 matrix [r00, r01, r02, 0.0, r10, r11, r12]
    n = 20
    t_s = np.linspace(0.0, 1.0, n)
    raw7 = np.zeros((n, 7), dtype=np.float64)
    pose_gl = np.zeros((n, 7), dtype=np.float64)
    pos_ros = np.zeros((n, 3), dtype=np.float64)
    quat_ros = np.zeros((n, 4), dtype=np.float64)
    ypr = np.zeros((n, 3), dtype=np.float64)
    hf = np.zeros((n, 2), dtype=np.float64)
    for i in range(n):
        ang = 0.4 * t_s[i]
        c, s = math.cos(ang), math.sin(ang)
        raw7[i] = [c, -s, 0.0, 0.0, s, c, 0.0]
        # Corresponding OpenGL quat around Y (or Z)
        pose_gl[i] = [0.0, 0.0, 0.0, math.cos(ang * 0.5), 0.0, 0.0, math.sin(ang * 0.5)]
        quat_ros[i] = [0.0, 0.0, math.sin(ang * 0.5), math.cos(ang * 0.5)]
        hf[i] = [c, s]

    vio = VioPoseData(np.arange(n), (t_s * 1e9).astype(np.int64), t_s, t_s, raw7)
    pc = PoseStreamData(
        stream_id=5,
        sequence=np.arange(n),
        host_ns=(t_s * 1e9).astype(np.int64),
        t_s=t_s,
        query_end_ns=(t_s * 1e9).astype(np.int64),
        result=np.zeros(n, dtype=np.int32),
        status=np.zeros(n, dtype=np.int32),
        pose_gl=pose_gl,
        pos_ros=pos_ros,
        quat_ros=quat_ros,
        ypr_deg=ypr,
        head_fwd_xy=hf,
    )
    res = analyze_pose_vio(vio, pc)
    assert res["vec0_norm_median"] == pytest.approx(1.0, abs=1e-5)
    assert res["vec1_norm_median"] == pytest.approx(1.0, abs=1e-5)
    assert res["float3_max_abs"] == pytest.approx(0.0, abs=1e-6)
    assert res["dot_v0_v1_max_abs"] < 1e-5
    assert res["frame_to_frame_delta_err_med_deg"] < 0.05


def test_motion_only_rejects_neck_pivot_and_detects_walking_steps() -> None:
    # Part 1: 0..4s static body rotating head at 1.2 rad/s with r_neck=0.12m (pure neck-pivot arc, zero bounce)
    # Part 2: 5..9s forward walking at 0.8 m/s with 1.8 Hz vertical gait bounce (0.8 m/s^2)
    fs_imu = 1000.0
    t_i = np.arange(0.0, 10.0, 1.0 / fs_imu)
    acc = np.zeros((len(t_i), 3), dtype=np.float64)
    gyr = np.zeros((len(t_i), 3), dtype=np.float64)
    acc[:, 2] = 9.81

    # Yaw spin during 0..4s
    m1 = t_i < 4.0
    gyr[m1, 2] = 1.2
    # Gait oscillation during 5..9s
    m2 = (t_i >= 5.0) & (t_i <= 9.0)
    acc[m2, 2] = 9.81 + 0.9 * np.sin(2.0 * math.pi * 1.8 * (t_i[m2] - 5.0))

    imu = ImuData(np.arange(len(t_i)), (t_i * 1e9).astype(np.int64), t_i, t_i, acc, gyr)

    t_p = np.arange(0.0, 10.0, 1.0 / 60.0)
    n_p = len(t_p)
    pos = np.zeros((n_p, 3), dtype=np.float64)
    quat = np.zeros((n_p, 4), dtype=np.float64)
    quat[:, 3] = 1.0
    hf = np.zeros((n_p, 2), dtype=np.float64)
    hf[:, 0] = 1.0
    for i, ts in enumerate(t_p):
        if ts < 4.0:
            yaw = 1.2 * ts
            pos[i, 0] = 0.12 * math.cos(yaw)
            pos[i, 1] = 0.12 * math.sin(yaw)
            quat[i] = [0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5)]
            hf[i] = [math.cos(yaw), math.sin(yaw)]
        elif ts < 5.0:
            pos[i, 0] = pos[i - 1, 0]
            pos[i, 1] = pos[i - 1, 1]
            quat[i] = quat[i - 1]
            hf[i] = hf[i - 1]
        elif ts <= 9.0:
            pos[i, 0] = 0.8 * (ts - 5.0)
        else:
            pos[i, 0] = 3.2

    pc = PoseStreamData(
        stream_id=5,
        sequence=np.arange(n_p),
        host_ns=(t_p * 1e9).astype(np.int64),
        t_s=t_p,
        query_end_ns=(t_p * 1e9).astype(np.int64),
        result=np.zeros(n_p, dtype=np.int32),
        status=np.zeros(n_p, dtype=np.int32),
        pose_gl=np.zeros((n_p, 7)),
        pos_ros=pos,
        quat_ros=quat,
        ypr_deg=np.zeros((n_p, 3)),
        head_fwd_xy=hf,
    )
    rep, arrays = analyze_motion_only_gait_and_events("SYNTH", imu, pc, np.eye(3), 9.81)
    # Must NOT classify neck-pivot rotation (t < 4s) as walking or steps
    early_steps = [s for s in rep["step_times_s"] if s < 4.5]
    walk_steps = [s for s in rep["step_times_s"] if 5.0 <= s <= 9.2]
    assert len(early_steps) == 0
    assert 5 <= len(walk_steps) <= 9
    assert np.all(arrays["state_arr"][t_p < 4.0] != 2)


def test_biquad_bandpass_passes_gait_band() -> None:
    fs = 100.0
    t = np.arange(0.0, 4.0, 1.0 / fs)
    b, a = biquad_bandpass_coeffs(fs, 0.85, 3.0)
    y_gait = run_biquad(np.sin(2.0 * math.pi * 1.8 * t), b, a)
    y_dc = run_biquad(np.ones_like(t), b, a)
    assert np.std(y_gait[100:]) > 0.5
    assert np.max(np.abs(y_dc[100:])) < 0.05


def test_uncalibrated_v_disparity_and_sparse_matcher_no_metric_depth() -> None:
    # Synthetic textured 320x240 pair with horizontal disparity gradient (floor) + box obstacle
    rng = np.random.default_rng(7)
    h, w = 240, 320
    tex = rng.integers(30, 220, size=(h, w), dtype=np.uint8)
    # Smooth slightly so patches match cleanly
    import cv2
    img_l = cv2.GaussianBlur(tex, (3, 3), 0.7)
    img_r = np.zeros_like(img_l)
    disp_gt = np.zeros((h, w), dtype=np.float32)
    for v in range(110, h):
        d_floor = int(round(4.0 + 0.12 * (v - 110)))
        disp_gt[v, :] = d_floor
        for u in range(d_floor, w):
            img_r[v, u - d_floor] = img_l[v, u]
    # Foreground obstacle block at v=[130..200], u=[120..180] with +12px higher disparity
    for v in range(130, 200):
        d_obs = int(round(4.0 + 0.12 * (v - 110) + 12))
        disp_gt[v, 120:180] = d_obs
        for u in range(120, 180):
            if u - d_obs >= 0:
                img_r[v, u - d_obs] = img_l[v, u]

    pts, ds, _ = _sparse_epipolar_match(img_l, img_r, roi_y0_frac=0.45, max_kps=80)
    assert len(pts) >= 15
    assert np.median(ds) > 0.0

    fit, obs_mask, info = _fit_v_disparity_floor(disp_gt, roi_y0_frac=0.45)
    assert fit is not None
    assert info["floor_fitted"] is True
    assert "meters" not in info
    assert info["obstacle_area_pct"] > 5.0
    assert np.sum(obs_mask[135:195, 125:175] > 0) > 1000
