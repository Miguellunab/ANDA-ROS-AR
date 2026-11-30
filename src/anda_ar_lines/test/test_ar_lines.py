"""Pruebas unitarias para el paquete anda_ar_lines (geometría, proyección AR, espejo y pérdida)."""

from __future__ import annotations

from pathlib import Path
import unittest

import cv2
import numpy as np
import yaml

from anda_ar_lines.corredor_plano import EstiloLineas, generar_lineas_mundo
from anda_ar_lines.proyeccion_ar import (
    T_to_rvec_tvec,
    compute_frustum_tangents,
    invert_se3,
    parse_hex_color_bgr,
    parse_hex_color_rgb_norm,
    project_world_lines,
    render_augmented_frame,
)


def load_webcam_calibration() -> tuple[int, int, np.ndarray, np.ndarray]:
    calib_path = Path(__file__).resolve().parents[3] / "calibration" / "webcam.yaml"
    if calib_path.is_file():
        data = yaml.safe_load(calib_path.read_text(encoding="utf-8"))
        w = int(data["image_width"])
        h = int(data["image_height"])
        K = np.asarray(data["camera_matrix"]["data"], dtype=np.float64).reshape(3, 3)
        D = np.asarray(data["distortion_coefficients"]["data"], dtype=np.float64)
        return w, h, K, D
    K = np.array([[650.0, 0.0, 320.0], [0.0, 650.0, 240.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    D = np.array([0.126, -0.341, 0.01, -0.003, 0.0], dtype=np.float64)
    return 640, 480, K, D


def make_camera_pose_world(cam_pos: np.ndarray, look_at: np.ndarray) -> np.ndarray:
    """Construye T_world_cam (marco óptico OpenCV: +X der, +Y abajo, +Z frente; mundo +Z arriba)."""
    forward = look_at - cam_pos
    forward = forward / np.linalg.norm(forward)
    world_up = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    right = np.cross(forward, world_up)
    if np.linalg.norm(right) < 1e-6:
        right = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    else:
        right = right / np.linalg.norm(right)
    down = np.cross(forward, right)
    down = down / np.linalg.norm(down)

    T = np.eye(4, dtype=np.float64)
    T[:3, 0] = right
    T[:3, 1] = down
    T[:3, 2] = forward
    T[:3, 3] = cam_pos
    return T


class TestArLines(unittest.TestCase):
    def test_default_geometry_matches_simulator(self) -> None:
        estilo = EstiloLineas()
        self.assertAlmostEqual(estilo.grosor_m, 0.067, places=6)
        self.assertAlmostEqual(estilo.longitud_m, 3.2, places=6)
        self.assertAlmostEqual(estilo.separacion_m, 0.64, places=6)
        self.assertEqual(estilo.cantidad, 8)
        self.assertAlmostEqual(estilo.inicio_m, 0.56, places=6)

        lineas = generar_lineas_mundo(estilo)
        self.assertEqual(len(lineas), 8)
        for idx, linea in enumerate(lineas):
            y_exp = 0.56 + idx * 0.64
            self.assertEqual(linea.id, idx)
            self.assertTrue(np.allclose(linea.inicio, [-1.6, y_exp, 0.0], atol=1e-9))
            self.assertTrue(np.allclose(linea.fin, [1.6, y_exp, 0.0], atol=1e-9))
            self.assertAlmostEqual(float(np.linalg.norm(linea.fin - linea.inicio)), 3.2, places=9)
            dy = float(linea.esquinas_mundo[2, 1] - linea.esquinas_mundo[0, 1])
            self.assertAlmostEqual(dy, 0.067, places=9)

    def test_custom_geometry_and_heading(self) -> None:
        estilo = EstiloLineas(
            grosor_m=0.05,
            longitud_m=0.80,
            separacion_m=0.55,
            cantidad=5,
            inicio_m=0.55,
            lateral_m=0.10,
            elevacion_m=0.02,
            rumbo_deg=90.0,
        )
        lineas = generar_lineas_mundo(estilo)
        self.assertEqual(len(lineas), 5)
        # Con rumbo=90 deg, avance=[-1, 0, 0] y lateral=[0, 1, 0].
        first = lineas[0]
        self.assertTrue(np.allclose(first.inicio, [-0.55, -0.30, 0.02], atol=1e-9))
        self.assertTrue(np.allclose(first.fin, [-0.55, 0.50, 0.02], atol=1e-9))

    def test_world_invariance_and_projection_accuracy(self) -> None:
        w, h, K, D = load_webcam_calibration()
        estilo = EstiloLineas(longitud_m=0.80, cantidad=5, separacion_m=0.55, inicio_m=0.55)
        lineas = generar_lineas_mundo(estilo)
        snapshot = [l.esquinas_mundo.copy() for l in lineas]

        T_wc = make_camera_pose_world(np.array([0.15, -1.20, 1.45]), np.array([0.0, 1.20, 0.0]))
        T_cw = invert_se3(T_wc)
        rvec, tvec = T_to_rvec_tvec(T_cw)

        projected = project_world_lines(lineas, T_wc, K, D, width=w, height=h, samples_per_edge=1)
        for linea, poly in zip(lineas, projected):
            self.assertIsNotNone(poly)
            direct, _ = cv2.projectPoints(linea.esquinas_mundo, rvec, tvec, K, D)
            err = float(np.max(np.abs(poly - direct.reshape(4, 2))))
            self.assertLess(err, 1e-5)

        for orig, linea in zip(snapshot, lineas):
            self.assertTrue(np.array_equal(orig, linea.esquinas_mundo))

    def test_near_plane_and_frustum_clipping_no_foldback(self) -> None:
        w, h, K, D = load_webcam_calibration()
        lineas = generar_lineas_mundo(EstiloLineas())  # longitud 3.2 m
        # Cámara adelantada: la línea 0 (y=0.56 m) está parcialmente detrás y muy ancha lateralmente.
        T_wc = make_camera_pose_world(np.array([0.0, 0.70, 0.35]), np.array([0.0, 2.50, 0.0]))
        bounds = compute_frustum_tangents(K, D, w, h)
        polys = project_world_lines(
            lineas,
            T_wc,
            K,
            D,
            width=w,
            height=h,
            z_near=0.05,
            samples_per_edge=8,
            frustum_bounds=bounds,
        )
        # Línea 0 está totalmente detrás de la cámara (y=0.56 < y_cam=0.70 mirando hacia +Y).
        self.assertIsNone(polys[0])
        # Las líneas visibles hacia adelante deben proyectar sin explosión ni inversión por k2 negativo.
        visible = [p for p in polys if p is not None]
        self.assertGreaterEqual(len(visible), 4)
        for poly in visible:
            self.assertTrue(np.all(np.isfinite(poly)))
            self.assertTrue(np.all(poly[:, 0] >= -200.0))
            self.assertTrue(np.all(poly[:, 0] <= w + 200.0))
            self.assertTrue(np.all(poly[:, 1] >= -200.0))
            self.assertTrue(np.all(poly[:, 1] <= h + 200.0))

    def test_tracking_loss_hides_lines_completely(self) -> None:
        w, h, K, D = load_webcam_calibration()
        lineas = generar_lineas_mundo(EstiloLineas())
        T_wc = make_camera_pose_world(np.array([0.0, -0.80, 1.40]), np.array([0.0, 1.20, 0.0]))
        bg = np.full((h, w, 3), 110, dtype=np.uint8)

        out, vis = render_augmented_frame(
            bgr=bg,
            lineas=lineas,
            estilo=EstiloLineas(),
            tracking_valid=False,
            T_world_cam=T_wc,
            K=K,
            D=D,
            mirror=False,
            show_hud=False,
        )
        self.assertEqual(vis, 0)
        self.assertTrue(np.array_equal(out, bg))

    def test_mirror_mode_visual_only_and_readable_hud(self) -> None:
        w, h, K, D = load_webcam_calibration()
        estilo = EstiloLineas()
        lineas = generar_lineas_mundo(estilo)
        T_wc = make_camera_pose_world(np.array([0.20, -0.90, 1.35]), np.array([0.0, 1.30, 0.0]))
        bg = np.full((h, w, 3), 90, dtype=np.uint8)

        normal, vis_n = render_augmented_frame(
            bgr=bg,
            lineas=lineas,
            estilo=estilo,
            tracking_valid=True,
            T_world_cam=T_wc,
            K=K,
            D=D,
            mirror=False,
            show_hud=False,
        )
        mirrored, vis_m = render_augmented_frame(
            bgr=bg,
            lineas=lineas,
            estilo=estilo,
            tracking_valid=True,
            T_world_cam=T_wc,
            K=K,
            D=D,
            mirror=True,
            show_hud=False,
        )
        self.assertGreater(vis_n, 0)
        self.assertEqual(vis_n, vis_m)
        self.assertTrue(np.array_equal(mirrored, cv2.flip(normal, 1)))

        mirrored_hud, vis_hud = render_augmented_frame(
            bgr=bg,
            lineas=lineas,
            estilo=estilo,
            tracking_valid=True,
            T_world_cam=T_wc,
            K=K,
            D=D,
            mirror=True,
            show_hud=True,
        )
        self.assertEqual(vis_hud, vis_n)
        # El HUD se dibuja en la esquina superior izquierda tras el volteo.
        diff_roi = np.abs(mirrored_hud[10:60, 10:250].astype(np.int16) - mirrored[10:60, 10:250].astype(np.int16))
        self.assertGreater(int(np.count_nonzero(diff_roi.sum(axis=2) > 10)), 200)

    def test_hex_color_validation(self) -> None:
        self.assertEqual(parse_hex_color_bgr("#28dc28"), (40, 220, 40))
        r, g, b = parse_hex_color_rgb_norm("#28dc28")
        self.assertAlmostEqual(r, 40 / 255.0, places=6)
        self.assertAlmostEqual(g, 220 / 255.0, places=6)
        self.assertAlmostEqual(b, 40 / 255.0, places=6)
        for bad in ("green", "#12345", "#GGGGGG", "28dc28"):
            with self.assertRaises(ValueError):
                parse_hex_color_bgr(bad)


if __name__ == "__main__":
    unittest.main()
