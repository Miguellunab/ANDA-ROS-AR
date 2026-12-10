"""Regresiones del filtrado de dispositivos y el contrato espacial."""

import json
from pathlib import Path
import socket
import time
from unittest import TestCase
from unittest.mock import patch

import camera
from rgb_ros import resized_calibration
from spatial import Eye, MAX_POSE_NS, Receiver


class VitureTests(TestCase):
    def test_device_outside_verified_aliases_is_rejected(self):
        with patch.object(camera, "camera_devices", return_value=(Path("/dev/v4l/by-id/viture"),)):
            with self.assertRaises(RuntimeError):
                camera.select_device("/dev/video0")

    def test_camera_absence_fails_before_loading_capture_backend(self):
        with patch.object(camera, "camera_devices", return_value=()):
            with self.assertRaisesRegex(RuntimeError, "0c45:636b"):
                camera.Capture(None, (1920, 1080), 30)

    def test_pose_and_lines_independent_with_epoch_and_expiry(self):
        receiver = Receiver(0)
        self.addCleanup(receiver.socket.close)
        sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addCleanup(sender.close)
        now = time.monotonic_ns()
        epoch = now - 200_000_000

        def send(kind, stamp, session=epoch, **fields):
            packet = dict(v=1, frame="odom", kind=kind, epoch=session, stamp_ns=stamp, **fields)
            sender.sendto(json.dumps(packet).encode(), receiver.socket.getsockname())

        line = [[2, -1, 0], [2, 1, 0], 0.7, now + 1_000_000_000]
        send("scene", now - 100_000_000, lines=[line])
        send("pose", now - MAX_POSE_NS - 1, valid=True,
             translation=[0, 0, 0], quaternion_xyzw=[0, 0, 0, 1])
        self.assertEqual(receiver.latest(), (None, ()))
        send("pose", now, valid=True, translation=[1, 0, 0], quaternion_xyzw=[0, 0, 0, 1])
        pose, lines = receiver.latest()
        self.assertEqual(pose.to_glasses([2, 1, 0]), (1, 1, 0))
        self.assertEqual(len(lines), 1)
        send("pose", now, session=now, valid=False)
        send("scene", now, lines=[line])
        self.assertEqual(receiver.latest(), (None, ()))
        self.assertIsNone(receiver.scene)

    def test_scaled_ros_intrinsics_follow_pixel_centers(self):
        k = [1200, 0, 959.5, 0, 1200, 539.5, 0, 0, 1]
        p = [1200, 0, 959.5, 0, 0, 1200, 539.5, 0, 0, 0, 1, 0]
        scaled = resized_calibration({"k": k, "p": p}, (1920, 1080), (640, 360))
        self.assertAlmostEqual(scaled["k"][0], 400)
        self.assertAlmostEqual(scaled["k"][2], 319.5)
        self.assertAlmostEqual(scaled["p"][6], 179.5)
        self.assertEqual(scaled["p"][10], 1)
        self.assertEqual(k[2], 959.5)

    def test_eye_clips_near_plane(self):
        eye = Eye(((0.5, -1, 0, 0), (0.5, 0, -1, 0), (1, 0, 0, 0)))
        self.assertIsNone(eye.project((-1, 0, 0), (-2, 0, 0)))
        for u, v in eye.project((-1, 0, 0), (2, 0, 0)):
            self.assertAlmostEqual(u, 0.5)
            self.assertAlmostEqual(v, 0.5)
