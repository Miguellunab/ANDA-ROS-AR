"""Pruebas de protocolo JSONL/UDP y adaptador hacia ANDA Fast Pose Provider."""

import math
import socket
import unittest

from anda_viture_bridge.protocol import ImuPacket, MetaPacket, PosePacket, UdpTelemetryReceiver, parse_telemetry_line

try:
    from anda_ar_v02.pose_provider import PoseState, RigidTransform
    from anda_viture_bridge.fast_pose_adapter import VitureFastPoseAdapter
    HAS_FAST_POSE = True
except ImportError:
    HAS_FAST_POSE = False


class TestProtocolAndFastPose(unittest.TestCase):
    def test_parse_meta_pose_imu_and_udp_loopback(self):
        meta = parse_telemetry_line(
            '{"type":"meta","sdk_version":"2.4.3","market_name":"Luma Ultra","firmware_version":"12.0.02.002_20260901","dof":6}'
        )
        self.assertIsInstance(meta, MetaPacket)
        self.assertEqual(meta.sdk_version, "2.4.3")

        imu = parse_telemetry_line(
            '{"type":"imu","seq":7,"sdk_ts_s":1.25,"recv_mono_ns":1000000000,"accel":[0,1,0],"gyro":[0,0.5,0],"hz":200.0}',
            accel_scale=9.80665,
            gyro_scale=math.pi / 180.0,
        )
        self.assertIsInstance(imu, ImuPacket)
        self.assertAlmostEqual(imu.accel[1], 9.80665, places=6)
        self.assertAlmostEqual(imu.gyro[1], math.radians(0.5), places=8)

        rx = UdpTelemetryReceiver("127.0.0.1", 0)
        try:
            tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                line = (
                    '{"type":"pose","seq":1,"sdk_ts_s":2.0,"recv_mono_ns":1010000000,'
                    '"rc":0,"status":0,"dof":6,"pos_gl":[0,0,-1],"quat_gl_wxyz":[1,0,0,0],'
                    '"pos_ros":[1,0,0],"quat_ros_xyzw":[0,0,0,1],"ypr_deg":[0,0,0],"poll_hz":100.0,"pose_cb_hz":25.0}\n'
                ).encode("utf-8")
                tx.sendto(line, ("127.0.0.1", rx.bound_port))
            finally:
                tx.close()
            pkts = rx.drain()
            self.assertEqual(len(pkts), 1)
            self.assertIsInstance(pkts[0], PosePacket)
            self.assertTrue(pkts[0].is_valid)
            self.assertEqual(pkts[0].pos_ros, (1.0, 0.0, 0.0))
        finally:
            rx.close()

    @unittest.skipUnless(HAS_FAST_POSE, "Requiere numpy y anda_ar_v02 (entorno ROS 2)")
    def test_fast_pose_adapter_causal_prediction_and_rgb_extrinsic(self):
        rgb_cfg = None
        adapter = VitureFastPoseAdapter(
            glasses_from_imu=RigidTransform("viture_glasses_link", "viture_imu_link"),
            rgb_extrinsic=rgb_cfg,
            imu_is_opengl_frame=True,
        )
        # IMU en GL: giro +2 rad/s sobre +Y_gl -> en ROS es +2 rad/s sobre +Z_ros (izq)
        for ms in range(0, 51, 10):
            pkt_imu = ImuPacket(
                seq=ms + 1,
                sdk_ts_s=ms * 1e-3,
                recv_mono_ns=1_000_000_000 + ms * 1_000_000,
                recv_wall_ns=1_000_000_000 + ms * 1_000_000,
                accel=(0.0, 9.81, 0.0),
                gyro=(0.0, 2.0, 0.0),
                hz=100.0,
            )
            self.assertTrue(adapter.ingest_imu(pkt_imu))

        pkt_pose = PosePacket(
            seq=1,
            sdk_ts_s=0.0,
            recv_mono_ns=1_000_000_000,
            recv_wall_ns=1_000_000_000,
            rc=0,
            status=0,
            dof=6,
            pos_gl=(0.0, 0.0, -1.0),
            quat_gl_wxyz=(1.0, 0.0, 0.0, 0.0),
            pos_ros=(1.0, 0.0, 0.0),
            quat_ros_xyzw=(0.0, 0.0, 0.0, 1.0),
            ypr_deg=(0.0, 0.0, 0.0),
            poll_hz=100.0,
            pose_cb_hz=25.0,
        )
        self.assertTrue(adapter.ingest_pose(pkt_pose))

        est = adapter.estimate_glasses(1_000_000_000 + 40_000_000)
        self.assertEqual(est.state, PoseState.PREDICTED)
        self.assertEqual(est.pose.position_m, (1.0, 0.0, 0.0))
        cam_est = adapter.estimate_rgb_camera(1_000_000_000 + 40_000_000)
        self.assertEqual(cam_est.pose.child_frame, "viture_rgb_optical_frame")


if __name__ == "__main__":
    unittest.main()
