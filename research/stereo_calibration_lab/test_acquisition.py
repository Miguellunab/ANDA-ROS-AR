"""Exercise capture gating, partitions and persisted results without opening USB."""
import os
from pathlib import Path
import sqlite3
import tempfile
import unittest
from unittest.mock import patch

import cv2 as cv
import numpy as np

from scripts import anda_recorder

from research.stereo_calibration_lab.acquisition import Acquisition, BoardTracker, Sample, descriptor, settings
from research.stereo_calibration_lab.boards import board
from research.stereo_calibration_lab.calibrate import CAMERAS, PAIRS, View, detect, project
from research.stereo_calibration_lab.live_source import verify_unit
from research.stereo_calibration_lab.results import calibrate_attempt


class AcquisitionTests(unittest.TestCase):
    def test_luma_usb_hub_and_real_process_detection(self):
        glasses = {"idVendor": 0x35CA, "idProduct": 0x1104, "USB Product Name": "VITURE Luma Ultra XR GLASSES"}
        microphone = {"idVendor": 0x35CA, "idProduct": 0x1102, "USB Product Name": "VITURE Microphone"}
        hub = {"IORegistryEntryChildren": [{"IORegistryEntryChildren": [glasses, microphone]}]}
        self.assertEqual(list(anda_recorder.usb_devices([hub])), [glasses["USB Product Name"]])
        with patch.object(anda_recorder.subprocess, "run") as ps:
            ps.return_value.stdout = "/usr/bin/python3 /ros/bin/ros2 launch anda_ar_v03 live.launch.py"
            processes = list(anda_recorder.camera_processes([
                "17947 R /opt/pixi/bin/pixi",
                "18012 Z /ros/bin/ros2",
                "400 S /usr/bin/python3",
                "500 S /Volumes/HumanDev/ANDA 2/AndaAR",
            ]))
        self.assertEqual(processes, [("400", "ros2"), ("500", "AndaAR")])

    def test_quiet_sharp_image_and_duplicate_rejection(self):
        pattern = board(25)
        image = cv.copyMakeBorder(pattern.generateImage((300, 420)), 30, 30, 50, 50,
                                  cv.BORDER_CONSTANT, value=255)
        tracker = BoardTracker(pattern)
        for i in range(7):
            _, stable, _ = tracker.screen("rgb", image, {"host_ns": i*90_000_000 + 1})
            self.assertEqual(stable is not None, i >= 5)
        blurred = cv.GaussianBlur(image, (39, 39), 10)
        self.assertIsNone(tracker.screen("rgb", blurred, {"host_ns": 640_000_001})[1])
        with tempfile.TemporaryDirectory(dir=os.environ.get("ANDA_TEST_TMPDIR") or None) as directory:
            root = Path(directory) / "session"
            acquisition = Acquisition.create(root, settings("unidad-prueba", "compacto", 100.))
            record = acquisition.accept({"rgb": stable}, "fuentes/prueba")
            self.assertEqual(record["pairs"], [])
            self.assertIsNone(acquisition.accept({"rgb": stable}, "fuentes/prueba"))
            verify_unit(root, "prueba1")
            verify_unit(root, None, allow_unverified=True)
            self.assertRaisesRegex(ValueError, "no coincide", verify_unit, root, "prueba2")
            self.assertEqual(len(Acquisition(root).captures), 1)

    def test_downscaled_detection_refines_corners_at_native_resolution(self):
        target = board(25)
        image = cv.copyMakeBorder(target.generateImage((720, 1008)), 36, 36, 600, 600,
                                  cv.BORDER_CONSTANT, value=255)
        full = detect(image, cv.aruco.CharucoDetector(target), target)
        tracked = BoardTracker(target).screen("rgb", cv.cvtColor(image, cv.COLOR_GRAY2BGR),
                                               {"host_ns": 1})[0]
        self.assertEqual(tracked.size, (1920, 1080))
        np.testing.assert_equal(full.ids, tracked.ids)
        np.testing.assert_allclose(full.xy, tracked.xy, atol=1.0)

    def test_explicit_partitions_and_rectified_artifacts(self):
        with tempfile.TemporaryDirectory(dir=os.environ.get("ANDA_TEST_TMPDIR") or None) as directory:
            root = Path(directory) / "session"
            acq = Acquisition.create(root, settings("unidad-prueba", "compacto", 99.9))
            source = "fuentes/sintetica"
            (root / source).mkdir()
            corners = acq.corners
            rng = np.random.default_rng(12)
            sizes = ((640, 480), (640, 480), (800, 600))
            positions = np.array([[0., 0., 0.], [-.065, .0001, 0.], [-.028, -.01, .004]])
            for i in range(90):
                rotation = rng.uniform(-.47, .47, size=3)
                offset = np.r_[rng.uniform(-.22, .13), rng.uniform(-.23, .09), rng.uniform(.29, .53)]
                views = {}
                for name, size, t in zip(CAMERAS, sizes, positions):
                    w, h = size
                    optics = {"model": "pinhole", "K": np.array([[420*w/640, 0., w/2],
                                                                  [0., 418*h/480, h/2], [0., 0., 1.]]),
                              "D": np.array([-.04, .006, 0., 0., 0.])}
                    xy = project(corners, rotation, offset+t, optics)
                    valid = np.all((xy > 6) & (xy < np.asarray(size)-6), axis=1)
                    if sum(valid) < 12:
                        continue
                    view = View(np.flatnonzero(valid), xy[valid], size)
                    d = descriptor(view, corners)
                    if d is not None:
                        frame = {"sequence": i, "host_ns": i*1_000_000_000 + (30_000_000 if name == "rgb" else 0),
                                 "sdk_time": None, "sdk_ns": None, "sdk_sequence": None}
                        views[name] = Sample(view, frame, 100., d)
                acq.accept(views, source)
                if acq.progress()[-1]:
                    break
            self.assertTrue(acq.progress()[-1], acq.progress()[0])
            totals = acq.progress()[0]
            for a, b in PAIRS:
                self.assertGreaterEqual(totals[a, b][2], 3)
            self.write_source(root / source, acq.captures, sizes)
            restored = Acquisition(root)
            out, result = calibrate_attempt(root, restored.captures, restored.config, restored.target, "test")
            self.assertTrue(result["passes_quality_checks"], result["warnings"])
            np.testing.assert_allclose(result["transforms"]["left0_a_right0"]["t_m"], positions[1], atol=.0005)
            self.assertLess(result["rectification"]["p95_px"], .10)
            self.assertEqual(result["validation_pose_ids"], [record["id"] for record in restored.captures
                                                              if record["partition"] == "test"])
            self.assertEqual(len(list(out.glob("*.png"))), 8)
            self.assertTrue((out / "estereo_rectificado_esquinas.png").is_file())
            self.assertIn(source, result["sources"])

            for mode, names, expected_pairs in (("rgb", {"rgb"}, set()), ("left0", {"left0"}, set()),
                                                ("right0", {"right0"}, set()),
                                                ("stereo", {"left0", "right0"}, {"left0_a_right0"})):
                self.assertTrue(restored.progress(mode)[-1])
                _, scoped = calibrate_attempt(root, restored.captures, restored.config, restored.target, "test", mode)
                self.assertTrue(scoped["passes_quality_checks"], scoped["warnings"])
                self.assertEqual(set(scoped["optics"]), names)
                self.assertEqual(set(scoped["transforms"]), expected_pairs)

    def test_pair_preserving_distinctness_and_stereo_rgb_readiness(self):
        with tempfile.TemporaryDirectory(dir=os.environ.get("ANDA_TEST_TMPDIR") or None) as directory:
            root = Path(directory) / "session"
            acq = Acquisition.create(root, settings("unidad-prueba", "compacto", 100.0))
            corners = acq.corners
            rng = np.random.default_rng(7)
            size = (640, 480)
            K = np.array([[232.0, 0.0, 320.0], [0.0, 232.0, 240.0], [0.0, 0.0, 1.0]])
            optics = {"model": "fisheye", "K": K, "D": np.zeros((4, 1))}

            def make_sample(cam, rot, off, host_ns):
                xy = project(corners, rot, off, optics)
                valid = np.all((xy > 6) & (xy < np.asarray(size) - 6), axis=1)
                view = View(np.flatnonzero(valid), xy[valid], size)
                d = descriptor(view, corners)
                return Sample(view, {"sequence": 1, "host_ns": host_ns, "sdk_time": None, "sdk_ns": None, "sdk_sequence": None}, 100.0, d)

            # First pose
            s_l0 = make_sample("left0", np.zeros(3), np.array([0.0, 0.0, 0.35]), 1_000_000)
            s_r0 = make_sample("right0", np.zeros(3), np.array([-0.14, 0.0, 0.35]), 1_000_000)
            rec1, rej1 = acq.accept_detailed({"left0": s_l0, "right0": s_r0}, "fuentes/s", mode="stereo_rgb", has_priors=True)
            self.assertIsNotNone(rec1)
            self.assertIsNone(rej1)

            # Exact duplicate returns clear rejection reason
            rec_dup, rej_dup = acq.accept_detailed({"left0": s_l0, "right0": s_r0}, "fuentes/s", mode="stereo_rgb", has_priors=True)
            self.assertIsNone(rec_dup)
            self.assertIn("pose #1", rej_dup)

            # Pair where left0 is unchanged (same view, same callback timestamp) but right0 changed significantly
            s_l0_same = make_sample("left0", np.zeros(3), np.array([0.0, 0.0, 0.35]), 2_000_000)
            s_r0_moved = make_sample("right0", np.array([0.0, 0.35, 0.0]), np.array([-0.05, 0.05, 0.30]), 2_000_000)
            rec2, rej2 = acq.accept_detailed({"left0": s_l0_same, "right0": s_r0_moved}, "fuentes/s", mode="stereo_rgb", has_priors=True)
            self.assertIsNotNone(rec2)
            self.assertEqual(rec2["pairs"], [("left0", "right0")])
            self.assertIsNone(rej2)

            # Reach stereo_rgb readiness with prior_coverage and 0 RGB poses
            prior_cov = {"left0": np.ones((3, 4), dtype=bool), "right0": np.ones((3, 4), dtype=bool), "rgb": np.ones((3, 4), dtype=bool)}
            for i in range(95):
                rot = rng.uniform(-0.42, 0.42, size=3)
                off = np.r_[rng.uniform(-0.32, 0.44), rng.uniform(-0.30, 0.30), rng.uniform(0.22, 0.55)]
                l_xy = project(corners, rot, off, optics)
                r_xy = project(corners, rot, off - np.array([0.14, 0.0, 0.0]), optics)
                l_val = np.all((l_xy > 6) & (l_xy < np.asarray(size) - 6), axis=1)
                r_val = np.all((r_xy > 6) & (r_xy < np.asarray(size) - 6), axis=1)
                if l_val.sum() < 12 or r_val.sum() < 12:
                    continue
                lv = View(np.flatnonzero(l_val), l_xy[l_val], size)
                rv = View(np.flatnonzero(r_val), r_xy[r_val], size)
                ld, rd = descriptor(lv, corners), descriptor(rv, corners)
                if ld is not None and rd is not None:
                    ts = (i + 3) * 1_000_000
                    acq.accept_detailed(
                        {
                            "left0": Sample(lv, {"sequence": i + 3, "host_ns": ts, "sdk_time": None, "sdk_ns": None, "sdk_sequence": None}, 100.0, ld),
                            "right0": Sample(rv, {"sequence": i + 3, "host_ns": ts, "sdk_time": None, "sdk_ns": None, "sdk_sequence": None}, 100.0, rd),
                        },
                        "fuentes/s",
                        mode="stereo_rgb",
                        has_priors=True,
                    )
                if acq.progress("stereo_rgb", prior_coverage=prior_cov)[-1]:
                    break
            self.assertTrue(acq.progress("stereo_rgb", prior_coverage=prior_cov)[-1])

    @staticmethod
    def write_source(path, records, sizes):
        with sqlite3.connect(path / "session.sqlite3") as conn:
            conn.executescript("""
                PRAGMA user_version=1;
                CREATE TABLE metadata(key TEXT, value TEXT);
                INSERT INTO metadata VALUES ('format','anda-multisensor'), ('start_host_ns','1'),
                                            ('end_host_ns','100000000000'), ('sdk_runtime_version','test');
                CREATE TABLE counts(stream INTEGER, received INTEGER, written INTEGER,
                                    invalid INTEGER, queue_dropped INTEGER);
                CREATE TABLE events(stream INTEGER, sequence INTEGER, host_ns INTEGER, sdk_time REAL,
                                    sdk_ns INTEGER, sdk_sequence INTEGER, width INTEGER, height INTEGER,
                                    mask INTEGER, payload BLOB, PRIMARY KEY(stream, sequence));
            """)
            # A fixture supplies original bytes for the preview. The fitted coordinates above are projections.
            raw_w, raw_h = sizes[0]
            rgb_w, rgb_h = sizes[-1]
            raw = np.zeros((raw_h, raw_w), np.uint8)
            rgb = np.zeros((rgb_h, rgb_w), np.uint8)
            jpeg = cv.imencode(".jpg", rgb)[1].tobytes()
            for record in records:
                if record["partition"] != "test":
                    continue
                for name, observation in record["views"].items():
                    is_rgb = name == "rgb"
                    conn.execute("INSERT OR IGNORE INTO events VALUES (?,?,?,?,?,?,?,?,?,?)",
                                 (1 if is_rgb else 2, observation["sequence"], observation["host_ns"],
                                  None, None, None, rgb_w if is_rgb else raw_w, rgb_h if is_rgb else raw_h,
                                  None if is_rgb else 3, jpeg if is_rgb else raw.tobytes()*2))
