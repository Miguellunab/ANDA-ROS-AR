"""Rotación causal, sincronía y composición extrínseca para Fast Pose Provider."""

import math

import numpy as np
import pytest

from anda_ar_v02.pose_provider import (
    GyroPoseProvider, GyroSample, IDENTITY, PoseSample, PoseState, RigidTransform,
    from_rotation_vector,
)

GROUND_FRAME = "ground_world"
START = 1_000_000_000
MS = 1_000_000
CAM = "camera_optical_frame"
IMU = "imu_link"


def bridge(extrinsic=IDENTITY):
    return GyroPoseProvider(GROUND_FRAME, RigidTransform(CAM, IMU, extrinsic))


def sample(ms, quaternion=IDENTITY, position=(0., 0., 1.2), frame=CAM):
    return PoseSample(START + ms * MS, GROUND_FRAME, frame, quaternion, position, "control")


def rates(provider, times, rad_s=(0., 0., 2.)):
    for ms in times:
        assert provider.add_gyro(GyroSample(START + ms * MS, IMU, rad_s))


def test_rotation_causal_with_late_visual_correction_and_extrinsic():
    # +X de la IMU corresponde a +Y óptico. Las muestras futuras no se leen.
    extrinsic = from_rotation_vector((0., 0., math.pi / 2))
    provider = bridge(extrinsic)
    rates(provider, range(0, 61, 10), (3., 0., 0.))
    rates(provider, [65], (0., 0., 10.))
    assert provider.correct(sample(0))
    estimate = provider.estimate(START + 64 * MS)
    assert estimate.state is PoseState.PREDICTED
    assert estimate.position_stamp_ns == START
    assert estimate.pose.position_m == (0., 0., 1.2)
    assert estimate.gyro_stamp_ns == START + 60 * MS
    np.testing.assert_allclose(
        estimate.pose.orientation_xyzw, from_rotation_vector((0., .192, 0.)), atol=1e-12,
    )

    assert provider.correct(sample(40, from_rotation_vector((0., .10, 0.))))
    assert not provider.correct(sample(30))
    corrected = provider.estimate(START + 64 * MS)
    np.testing.assert_allclose(
        corrected.pose.orientation_xyzw, from_rotation_vector((0., .172, 0.)), atol=1e-12,
    )


def test_dropout_gap_stale_anchor_and_recovery():
    provider = bridge()
    rates(provider, [0, 10, 20, 70, 80])
    provider.correct(sample(0))
    assert provider.estimate(START + 75 * MS).reason == "gyro_gap"
    assert provider.estimate(START + 110 * MS).reason == "anchor_expired"
    provider.invalidate(START + 70 * MS)
    assert not provider.correct(sample(70))
    assert provider.estimate(START + 80 * MS).state is PoseState.LOST
    assert provider.correct(sample(80, position=(0.2, 0., 1.2)))
    assert provider.estimate(START + 90 * MS).pose.position_m == (0.2, 0., 1.2)
    provider.reset()
    assert provider.correct(sample(0))


def test_reject_disordered_invalid_and_cross_frame_inputs():
    provider = bridge()
    rates(provider, [10])
    assert not provider.add_gyro(GyroSample(START, IMU, (1., 0., 0.)))
    assert not provider.add_gyro(GyroSample(START + 20 * MS, CAM, (1., 0., 0.)))
    assert not provider.correct(sample(10, frame=IMU))
    with pytest.raises(ValueError):
        sample(0, quaternion=(0., 0., 0., 0.))
    with pytest.raises(ValueError):
        GyroSample(START, IMU, (math.nan, 0., 0.))


def test_external_pose_composes_rotation_and_lever_arm():
    mount = RigidTransform(IMU, CAM, translation_m=(1., 0., 0.))
    attitude = from_rotation_vector((0., 0., math.pi / 2))
    pose = sample(0, attitude, (2., 3., 4.), frame=IMU).at_child(mount)
    np.testing.assert_allclose(pose.position_m, (2., 4., 4.))
    assert sample(0, attitude, position=None, frame=IMU).at_child(mount).position_m is None
    assert bridge().correct(pose)
