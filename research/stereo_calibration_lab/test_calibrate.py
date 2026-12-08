"""Regression tests on synthetic optics; no recordings or SDK required."""
import unittest

import cv2 as cv
import numpy as np

from research.stereo_calibration_lab.boards import board
from research.stereo_calibration_lab.calibrate import CAMERAS, View, detect, project, solve


class CalibrationTests(unittest.TestCase):
    def test_print_pattern_matches_detector(self):
        target = board(25)
        img = cv.copyMakeBorder(target.generateImage((300, 420)), 35, 35, 35, 35,
                                 cv.BORDER_CONSTANT, value=255)
        view = detect(img, cv.aruco.CharucoDetector(target), target)
        self.assertEqual(len(view.ids), 24)

    def test_mixed_models_and_resolutions_recover_measured_transforms(self):
        cv.setNumThreads(1)
        target = board(25)
        corners = target.getChessboardCorners()
        rng = np.random.default_rng(22)
        translations = [np.zeros(3), np.array([-.074, .003, .003]), np.array([-.030, -.022, .008])]
        rotations = [np.eye(3), cv.Rodrigues(np.array([.01, .03, -.02]))[0],
                     cv.Rodrigues(np.array([.02, -.09, .01]))[0]]
        sizes = [(640, 480), (640, 480), (960, 720)]
        observations = {}
        for i in range(20):
            r = cv.Rodrigues(rng.uniform(-.43, .43, 3))[0]
            t = np.r_[rng.uniform(-.14, .06, 2), rng.uniform(.30, .67)]
            observations[i] = {}
            for name, size, trans, rotation in zip(CAMERAS, sizes, translations, rotations):
                w, h = size
                K = np.array([[.58*w, 0., w/2.], [0., .59*w, h/2.], [0., 0., 1.]])
                optics = {"model": "pinhole", "K": K, "D": np.zeros(5)}
                if name == "right0":
                    optics.update(model="fisheye", D=np.array([-.08, .012, .001, .0]))
                ids = np.delete(np.arange(len(corners)), i % len(corners))
                xy = project(corners[ids], cv.Rodrigues(rotation@r)[0], rotation@t+trans, optics)
                observations[i][name] = View(ids, xy, size)
        result = solve(observations, target, ("pinhole", "fisheye"))
        self.assertTrue(result["complete"], result["warnings"])
        for key, expected in [("left0_a_right0", translations[1]), ("left0_a_rgb", translations[2])]:
            actual = result["transforms"][key]
            np.testing.assert_allclose(actual["t_m"], expected, atol=.0003)
            self.assertLess(actual["validation_transfer_p95_px"], .10)


if __name__ == "__main__":
    unittest.main()
