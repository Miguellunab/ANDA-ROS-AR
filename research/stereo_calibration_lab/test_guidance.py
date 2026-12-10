"""Tests for prior intrinsics discovery, visual guidance, diagnostics, and stereo calibration."""
import os
from pathlib import Path
import tempfile
import unittest

import cv2 as cv
import numpy as np

from research.stereo_calibration_lab.acquisition import Acquisition, BoardTracker, Sample, descriptor, settings
from research.stereo_calibration_lab.boards import board
from research.stereo_calibration_lab.calibrate import CAMERAS, View, project
from research.stereo_calibration_lab.guidance import enhance_preview_gray, next_goal, render_overlay
from research.stereo_calibration_lab.priors import discover_unit_priors, verify_priors_match_serial
from research.stereo_calibration_lab import test_acquisition
from research.stereo_calibration_lab.results import calibrate_attempt


def _synthetic_fisheye_rig():
    # Physical Luma Ultra geometry:
    # L0 at origin, R0 140 mm to the right (+X), RGB 70 mm right, 10 mm down (+Y), pitched 22 deg upward vs L0/R0
    # (meaning L0/R0 point 22 deg further downward than RGB).
    pitch = np.radians(22.0)
    # p_rgb = R_l0_to_rgb @ p_l0 + t_l0_to_rgb, where L0 points +22 deg down (+Y) relative to RGB (R[1,2] > 0).
    R_l0_to_rgb = np.array(
        [
            [1.0, 0.0, 0.0],
            [0.0, np.cos(pitch), np.sin(pitch)],
            [0.0, -np.sin(pitch), np.cos(pitch)],
        ],
        dtype=np.float64,
    )
    pos_l0 = np.zeros(3)
    pos_r0 = np.array([0.140, 0.0, 0.0])
    pos_rgb = np.array([0.070, 0.010, 0.002])

    optics_map = {
        "left0": {
            "model": "fisheye",
            "K": np.array([[232.0, 0.0, 320.0], [0.0, 232.0, 240.0], [0.0, 0.0, 1.0]]),
            "D": np.array([[0.012], [-0.002], [0.003], [-0.004]]),
            "size": (640, 480),
        },
        "right0": {
            "model": "fisheye",
            "K": np.array([[232.2, 0.0, 316.0], [0.0, 232.1, 236.0], [0.0, 0.0, 1.0]]),
            "D": np.array([[0.018], [-0.025], [0.030], [-0.012]]),
            "size": (640, 480),
        },
        "rgb": {
            "model": "fisheye",
            "K": np.array([[1147.0, 0.0, 960.0], [0.0, 1147.0, 540.0], [0.0, 0.0, 1.0]]),
            "D": np.array([[0.25], [0.5], [-1.2], [1.0]]),
            "size": (1920, 1080),
        },
    }
    extrinsics = {
        "left0": (np.eye(3), -np.eye(3) @ pos_l0),
        "right0": (np.eye(3), -np.eye(3) @ pos_r0),
        "rgb": (R_l0_to_rgb, -R_l0_to_rgb @ pos_rgb),
    }
    return optics_map, extrinsics


class GuidanceAndStereoTests(unittest.TestCase):
    def test_screen_detailed_diagnostics_and_raw_immutability(self):
        target = board(25)
        img = cv.copyMakeBorder(
            target.generateImage((300, 420)),
            40,
            40,
            100,
            100,
            cv.BORDER_CONSTANT,
            value=240,
        )
        tracker = BoardTracker(target)
        raw_copy = img.copy()

        # Too dark
        dark = (img.astype(np.float32) * 0.12).astype(np.uint8)
        res_dark = tracker.screen_detailed("left0", dark, {"host_ns": 1})
        self.assertEqual(res_dark.code, "too_dark")
        self.assertIsNone(res_dark.sample)

        # Glare / washed out
        glare = np.clip(215 + (img.astype(np.float32) / 255.0) * 40, 0, 255).astype(np.uint8)
        res_glare = tracker.screen_detailed("left0", glare, {"host_ns": 2})
        self.assertEqual(res_glare.code, "glare")
        self.assertIsNone(res_glare.sample)

        # Hold progress and stability
        for i in range(6):
            res = tracker.screen_detailed("left0", img, {"host_ns": (i + 1) * 90_000_000})
            if i < 5:
                self.assertEqual(res.code, "holding")
                if i >= 1:
                    self.assertGreater(res.hold_frac, 0.0)
            else:
                self.assertEqual(res.code, "stable")
                self.assertEqual(res.hold_frac, 1.0)
                self.assertIsNotNone(res.sample)

        # Motion detection resets hold with exact reason
        shifted = np.roll(img, 18, axis=1)
        res_moved = tracker.screen_detailed("left0", shifted, {"host_ns": 620_000_000})
        self.assertEqual(res_moved.code, "moved")
        self.assertIsNone(res_moved.sample)
        np.testing.assert_array_equal(img, raw_copy)

        # CLAHE preview + overlay does not mutate original image
        goal = next_goal("stereo_rgb", None)
        enhanced = enhance_preview_gray(dark)
        self.assertGreater(float(enhanced.std()), float(dark.std()))
        rendered = render_overlay(
            img,
            "left0",
            res,
            goal,
            np.zeros((3, 4), dtype=bool),
            enhance_display=True,
            stereo_state=(True, 18, False),
            flash=("accepted", "CAPTURA #1 GUARDADA"),
        )
        self.assertEqual(rendered.ndim, 3)
        np.testing.assert_array_equal(img, raw_copy)

    def test_priors_preserve_and_refine_stereo_calibration(self):
        target = board(25)
        corners = target.getChessboardCorners()
        optics_map, extrinsics = _synthetic_fisheye_rig()
        rng = np.random.default_rng(99)

        with tempfile.TemporaryDirectory(dir=os.environ.get("ANDA_TEST_TMPDIR") or None) as tmp:
            runs = Path(tmp)

            # 1. Create individual prior sessions for RGB, L0, R0 (R0 intentionally omits right/bottom edge)
            prior_root = runs / "20261209T100000.000000Z"
            prior_acq = Acquisition.create(prior_root, settings("Luma-Unit", "compacto", 100.0))
            (prior_root / "unidad.json").write_text('{"device_sn_sha256": "abc12345"}')
            prior_src = "fuentes/indiv"
            (prior_root / prior_src).mkdir()
            for i in range(95):
                rot = rng.uniform(-0.46, 0.46, size=3)
                off = np.r_[rng.uniform(-0.42, 0.42), rng.uniform(-0.36, 0.30), rng.uniform(0.24, 0.56)]
                views = {}
                for cam in CAMERAS:
                    if prior_acq.progress(cam)[-1]:
                        continue
                    R_c, t_c = extrinsics[cam]
                    R_tot = cv.Rodrigues(R_c @ cv.Rodrigues(rot)[0])[0]
                    t_tot = R_c @ off + t_c
                    xy = project(corners, R_tot, t_tot, optics_map[cam])
                    size = optics_map[cam]["size"]
                    valid = np.all((xy > 8) & (xy < np.asarray(size) - 8), axis=1)
                    if cam == "right0":
                        # Deliberately omit right & bottom edges (>80%) while keeping span >= 0.65
                        valid = (
                            (xy[:, 0] > 4)
                            & (xy[:, 1] > 4)
                            & (xy[:, 0] < 0.805 * size[0])
                            & (xy[:, 1] < 0.805 * size[1])
                        )
                    if int(valid.sum()) < 14:
                        continue
                    view = View(np.flatnonzero(valid), xy[valid], size)
                    d = descriptor(view, corners)
                    if d is not None:
                        frame = {
                            "sequence": i + 1,
                            "host_ns": (i + 1) * 1_000_000_000,
                            "sdk_time": None,
                            "sdk_ns": None,
                            "sdk_sequence": None,
                        }
                        views[cam] = Sample(view, frame, 120.0, d)
                if views:
                    prior_acq.accept(views, prior_src)
                if all(prior_acq.progress(cam)[-1] for cam in CAMERAS):
                    break
            for cam in CAMERAS:
                self.assertTrue(prior_acq.progress(cam)[-1], (cam, prior_acq.progress(cam)[0]))
            test_acquisition.AcquisitionTests.write_source(
                prior_root / prior_src, prior_acq.captures, [(640, 480), (640, 480), (1920, 1080)]
            )
            for cam in CAMERAS:
                out_indiv, res_indiv = calibrate_attempt(
                    prior_root,
                    prior_acq.captures,
                    prior_acq.config,
                    prior_acq.target,
                    "test",
                    cam,
                )
                self.assertTrue(res_indiv["passes_quality_checks"], res_indiv["warnings"])
                self.assertTrue(out_indiv.is_dir())

            # Verify discover_unit_priors detects all 3 cameras and R0 weak edges
            priors = discover_unit_priors(runs, "Luma-Unit", device_sn_sha256="abc12345")
            self.assertEqual(set(priors), set(CAMERAS))
            self.assertIn("derecho", priors["right0"]["weak_edges"])
            self.assertIn("inferior", priors["right0"]["weak_edges"])
            verify_priors_match_serial(priors, "abc12345")
            self.assertRaises(ValueError, verify_priors_match_serial, priors, "deadbeef")

            # 2. New stereo_rgb session using prior intrinsics (L0 + R0 pairs + opportunistic RGB triples)
            stereo_root = runs / "20261209T110000.000000Z"
            stereo_acq = Acquisition.create(stereo_root, settings("Luma-Unit", "compacto", 100.0))
            (stereo_root / "unidad.json").write_text('{"device_sn_sha256": "abc12345"}')
            stereo_src = "fuentes/stereo"
            (stereo_root / stereo_src).mkdir()
            prior_cov = {c: np.asarray(p["coverage_mask"], dtype=bool) for c, p in priors.items()}

            # First verify live stereo alignment guidance when only left0 sees the board
            tracker = BoardTracker(target)
            fake_view = View(np.arange(12), np.zeros((12, 2), np.float32), (640, 480))
            g_align = next_goal(
                "stereo_rgb",
                stereo_acq,
                priors,
                live_screens={
                    "left0": type("S", (), {"view": fake_view})(),
                    "right0": type("S", (), {"view": None})(),
                },
            )
            self.assertEqual(g_align.kind, "stereo_align")
            self.assertIn("L0", g_align.title)

            for i in range(95):
                rot = rng.uniform(-0.42, 0.42, size=3)
                off = np.r_[rng.uniform(-0.26, 0.36), rng.uniform(-0.28, 0.22), rng.uniform(0.24, 0.56)]
                views = {}
                for cam in CAMERAS:
                    R_c, t_c = extrinsics[cam]
                    R_tot = cv.Rodrigues(R_c @ cv.Rodrigues(rot)[0])[0]
                    t_tot = R_c @ off + t_c
                    xy = project(corners, R_tot, t_tot, optics_map[cam])
                    size = optics_map[cam]["size"]
                    valid = np.all((xy > 8) & (xy < np.asarray(size) - 8), axis=1)
                    if int(valid.sum()) < 14:
                        continue
                    view = View(np.flatnonzero(valid), xy[valid], size)
                    d = descriptor(view, corners)
                    if d is not None:
                        frame = {
                            "sequence": i + 1,
                            "host_ns": (i + 1) * 1_000_000_000 + (20_000_000 if cam == "rgb" else 0),
                            "sdk_time": None,
                            "sdk_ns": None,
                            "sdk_sequence": None,
                        }
                        views[cam] = Sample(view, frame, 120.0, d)
                stereo_acq.accept_detailed(views, stereo_src, mode="stereo_rgb", has_priors=True)
                if stereo_acq.progress("stereo_rgb", prior_coverage=prior_cov)[-1]:
                    totals = stereo_acq.summary()[0]
                    if totals[("left0", "rgb")][0] >= 9 and totals[("left0", "rgb")][2] >= 3:
                        break

            self.assertTrue(stereo_acq.progress("stereo_rgb", prior_coverage=prior_cov)[-1])
            test_acquisition.AcquisitionTests.write_source(
                stereo_root / stereo_src,
                stereo_acq.captures,
                [(640, 480), (640, 480), (1920, 1080)],
            )

            # Policy 1: preserve prior intrinsics
            out_pres, res_pres = calibrate_attempt(
                stereo_root,
                stereo_acq.captures,
                stereo_acq.config,
                stereo_acq.target,
                "test",
                "stereo_rgb",
                prior_intrinsics=priors,
                intrinsics_policy="preserve",
                runs_root=runs,
            )
            self.assertTrue(res_pres["passes_quality_checks"], res_pres["warnings"])
            self.assertTrue((out_pres / "estereo_rectificado.png").is_file())
            self.assertTrue((out_pres / "estereo_rectificado_esquinas.png").is_file())
            lr = res_pres["transforms"]["left0_a_right0"]
            self.assertAlmostEqual(lr["baseline_mm"], 140.0, delta=1.5)
            self.assertLess(res_pres["rectification"]["p95_px"], 0.25)
            if "left0_a_rgb" in res_pres["transforms"]:
                l_rgb = res_pres["transforms"]["left0_a_rgb"]
                self.assertAlmostEqual(l_rgb["rotation_deg"]["pitch"], 22.0, delta=1.0)

            # Policy 2: refine intrinsics (creates new attempt without touching prior_root)
            prior_mtime = (prior_root / "intentos").stat().st_mtime_ns
            out_ref, res_ref = calibrate_attempt(
                stereo_root,
                stereo_acq.captures,
                stereo_acq.config,
                stereo_acq.target,
                "test",
                "stereo_rgb",
                prior_intrinsics=priors,
                intrinsics_policy="refine",
                runs_root=runs,
            )
            self.assertTrue(res_ref["passes_quality_checks"], res_ref["warnings"])
            self.assertNotEqual(out_pres, out_ref)
            self.assertIn("prior_comparison", res_ref["diagnostics"]["right0"])
            self.assertEqual((prior_root / "intentos").stat().st_mtime_ns, prior_mtime)

            # Policy 3: stereo_rgb succeeds even when 0 RGB poses were visible (optional RGB)
            mono_only_captures = [
                {
                    **r,
                    "views": {k: v for k, v in r["views"].items() if k != "rgb"},
                    "pairs": [p for p in r["pairs"] if "rgb" not in p],
                }
                for r in stereo_acq.captures
            ]
            out_mono, res_mono = calibrate_attempt(
                stereo_root,
                mono_only_captures,
                stereo_acq.config,
                stereo_acq.target,
                "test",
                "stereo_rgb",
                prior_intrinsics=priors,
                intrinsics_policy="preserve",
                runs_root=runs,
            )
            self.assertTrue(res_mono["passes_quality_checks"], res_mono["warnings"])
            self.assertIn("left0_a_right0", res_mono["transforms"])
            self.assertTrue((out_mono / "estereo_rectificado.png").is_file())


if __name__ == "__main__":
    unittest.main()
