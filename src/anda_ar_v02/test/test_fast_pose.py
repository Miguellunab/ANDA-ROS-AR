"""Rotación causal, sincronía y límites de la evidencia del suelo."""

import math

import cv2
import numpy as np
import pytest

from anda_ar_v02.adaptive_planner import AnchoredLine
from anda_ar_v02.fast_projection import (
    GROUND_FRAME, FloorMaskWarp, ProjectionScene, TravelHeading, ground_homography,
    prepare_projection, visual_pose,
)
from anda_ar_v02.ground_geometry import build_initial_homography
from anda_ar_v02.pose_provider import (
    GyroPoseProvider, GyroSample, IDENTITY, PoseSample, PoseState, RigidTransform,
    from_rotation_vector, rotation_matrix,
)
from anda_ar_v02.v02_renderer import render_v02_augmented_frame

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


def test_head_motion_reprojects_same_world_lines_between_masks():
    initial, inverse = build_initial_homography(1.2, 30.)
    pose = visual_pose(START, CAM, initial, np.zeros(2), np.array([0., 1.]))
    np.testing.assert_allclose(ground_homography(pose), initial, atol=1e-12)

    K = np.array([[300., 0., 160.], [0., 300., 120.], [0., 0., 1.]])
    warp = FloorMaskWarp(K, None, 320, 240)
    image = np.zeros((240, 320, 3), dtype=np.uint8)
    floor = np.full(image.shape[:2], 255, dtype=np.uint8)
    line = AnchoredLine(1, np.array([0., 2.]), np.array([1., 0.]), np.array([0., 1.]),
                        .25, .25, .065, 1., "active", 0., 0.)
    scene = ProjectionScene(GROUND_FRAME, CAM, (line,), START, floor, inverse)
    world_before = line.corners_xy().copy()

    provider = bridge()
    provider.correct(pose)
    rates(provider, range(0, 101, 5), (0., 2.5, 0.))
    centers = []
    for ms in range(0, 101, 10):
        projection = prepare_projection(provider, scene, START + ms * MS, CAM, warp)
        boxes = []
        _, visible = render_v02_augmented_frame(
            image, scene.lines, True, projection.H_ground_to_camera, K, None,
            safe_render_mask=projection.safe_mask, show_hud=False, visible_boxes=boxes,
        )
        assert visible == 1
        centers.append(boxes[0][0] + boxes[0][2] / 2.)
    assert np.all(np.diff(centers) < 0.)
    assert abs(centers[-1] - centers[0]) > 60.
    np.testing.assert_array_equal(line.corners_xy(), world_before)
    heading = TravelHeading()
    for ms in range(0, 801, 40):
        np.testing.assert_array_equal(heading.update(START + ms * MS, np.zeros(2))[0], [0., 1.])
    for ms in range(840, 1601, 40):
        move_direction, _ = heading.update(START + ms * MS, np.array([(ms - 840) / 1000, 0.]))
    np.testing.assert_array_equal(move_direction, [1., 0.])

    assert prepare_projection(provider, scene, START + 101 * MS, CAM, warp).reason == "anchor_expired"
    assert prepare_projection(provider, scene, START + 351 * MS, CAM, warp).reason == "floor_expired"
    blocked = ProjectionScene(GROUND_FRAME, CAM, (line,), START, floor * 0, inverse)
    assert prepare_projection(provider, blocked, START, CAM, warp).reason == "no_safe_floor"
    assert prepare_projection(provider, scene, START, IMU, warp).reason == "camera_mismatch"
    assert prepare_projection(provider, scene, START - MS, CAM, warp).reason == "floor_expired"


def test_warp_with_lens_distortion_keeps_unobserved_pixels_closed():
    K = np.array([[300., 0., 160.], [0., 300., 120.], [0., 0., 1.]])
    D = np.array([-.18, .03, .0, .0, .0])
    warp = FloorMaskWarp(K, D, 320, 240)
    ground = build_initial_homography(1.2, 30.)[0]
    floor = np.full((240, 320), 255, dtype=np.uint8)
    cv2.rectangle(floor, (130, 90), (190, 150), 0, -1)
    safe = warp.project(floor, ground, np.linalg.inv(ground))
    assert safe[120, 160] == 0
    assert safe[60, 100] == 255
    np.testing.assert_array_equal(safe[0, :], 0)
