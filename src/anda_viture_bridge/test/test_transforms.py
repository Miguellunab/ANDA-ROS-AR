"""Pruebas unitarias para transformaciones OpenGL <-> ROS <-> Optica y rumbo de marcha."""

import math
import unittest

from anda_viture_bridge.transforms import (
    BODY_TO_OPTICAL_QUAT_XYZW,
    GL_TO_ROS_MATRIX,
    WalkingHeadingEstimator,
    compose_rigid_transform,
    gl_quat_wxyz_to_ros_xyzw,
    gl_vec_to_ros,
    quat_rotate_vec,
    quat_to_rotation_matrix,
    ros_quat_to_ypr_deg,
)


def _det3(m):
    return (
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    )


class TestTransforms(unittest.TestCase):
    def test_gl_to_ros_matrix_is_proper_orthogonal(self):
        self.assertAlmostEqual(_det3(GL_TO_ROS_MATRIX), 1.0, places=12)
        for i in range(3):
            for j in range(3):
                dot = sum(GL_TO_ROS_MATRIX[i][k] * GL_TO_ROS_MATRIX[j][k] for k in range(3))
                self.assertAlmostEqual(dot, 1.0 if i == j else 0.0, places=12)

    def test_gl_vec_to_ros_axes(self):
        self.assertEqual(gl_vec_to_ros(1.0, 0.0, 0.0), (0.0, -1.0, 0.0))  # right -> -Y
        self.assertEqual(gl_vec_to_ros(0.0, 1.0, 0.0), (0.0, 0.0, 1.0))   # up -> +Z
        self.assertEqual(gl_vec_to_ros(0.0, 0.0, -1.0), (1.0, 0.0, 0.0))  # forward -> +X

    def test_gl_quat_turn_left_and_pitch_down(self):
        # Identidad
        q_id = gl_quat_wxyz_to_ros_xyzw(1.0, 0.0, 0.0, 0.0)
        self.assertEqual(q_id, (0.0, 0.0, 0.0, 1.0))

        # Rotacion +90 deg alrededor de +Y_gl (arriba) = girar cabeza a la izquierda (+Yaw en ROS)
        s = math.sin(math.pi / 4.0)
        c = math.cos(math.pi / 4.0)
        q_left = gl_quat_wxyz_to_ros_xyzw(c, 0.0, s, 0.0)
        yaw, pitch, roll = ros_quat_to_ypr_deg(q_left)
        self.assertAlmostEqual(yaw, 90.0, places=6)
        self.assertAlmostEqual(pitch, 0.0, places=6)
        self.assertAlmostEqual(roll, 0.0, places=6)
        # Un vector +X corporal (adelante local) apunta ahora hacia +Y mundo (izquierda)
        fwd_world = quat_rotate_vec(q_left, (1.0, 0.0, 0.0))
        self.assertAlmostEqual(fwd_world[0], 0.0, places=6)
        self.assertAlmostEqual(fwd_world[1], 1.0, places=6)
        self.assertAlmostEqual(fwd_world[2], 0.0, places=6)

        # Mirar hacia abajo 30 deg: en GL -X_gl (izquierda) -> +Y_ros; rotacion +30 deg sobre +Y_ros
        ang = math.radians(30.0) / 2.0
        q_down = gl_quat_wxyz_to_ros_xyzw(math.cos(ang), -math.sin(ang), 0.0, 0.0)
        yaw2, pitch2, roll2 = ros_quat_to_ypr_deg(q_down)
        self.assertAlmostEqual(yaw2, 0.0, places=6)
        self.assertAlmostEqual(pitch2, 30.0, places=6)
        self.assertAlmostEqual(roll2, 0.0, places=6)

    def test_body_to_optical_extrinsic_and_lever_arm(self):
        rmat = quat_to_rotation_matrix(BODY_TO_OPTICAL_QUAT_XYZW)
        self.assertAlmostEqual(_det3(rmat), 1.0, places=12)
        # Eje +Z optico (adelante camara) equivale a +X corporal (adelante gafas)
        z_opt_in_body = quat_rotate_vec(BODY_TO_OPTICAL_QUAT_XYZW, (0.0, 0.0, 1.0))
        self.assertAlmostEqual(z_opt_in_body[0], 1.0, places=6)
        self.assertAlmostEqual(z_opt_in_body[1], 0.0, places=6)
        self.assertAlmostEqual(z_opt_in_body[2], 0.0, places=6)

        # Brazo de palanca de 5 cm delante de las gafas con giro +90 deg izquierda
        s = math.sin(math.pi / 4.0)
        c = math.cos(math.pi / 4.0)
        q_left = (0.0, 0.0, s, c)
        pos_cam, _ = compose_rigid_transform(
            (1.0, 2.0, 1.6),
            q_left,
            (0.05, 0.0, 0.0),
            BODY_TO_OPTICAL_QUAT_XYZW,
        )
        self.assertAlmostEqual(pos_cam[0], 1.0, places=6)
        self.assertAlmostEqual(pos_cam[1], 2.05, places=6)
        self.assertAlmostEqual(pos_cam[2], 1.6, places=6)

    def test_walking_heading_separates_head_yaw_from_path_direction(self):
        est = WalkingHeadingEstimator(min_step_m=0.10, stale_s=1.0)
        # Estacionario aunque gire la cabeza: no inventa rumbo de marcha
        est.update(0.0, 0.0, 0.0, True)
        est.update(0.02, -0.01, 0.5, True)
        self.assertIsNone(est.heading_deg)
        self.assertFalse(est.is_moving)

        # Caminando hacia +Y (izquierda respecto a origen) aunque mire a otro lado
        est.update(0.0, 0.25, 1.0, True)
        self.assertTrue(est.is_moving)
        self.assertIsNotNone(est.heading_deg)
        self.assertAlmostEqual(est.heading_deg, 90.0, places=4)


if __name__ == "__main__":
    unittest.main()
