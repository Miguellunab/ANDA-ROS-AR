"""Adaptador ROS de la rama experimental de renderizado a sello de captura."""

from copy import deepcopy
import json
import time

import cv2
import numpy as np
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from sensor_msgs.msg import Image, Imu
from std_msgs.msg import String

from anda_ar_v02.fast_projection import (
    FLOOR_MAX_AGE_NS, GROUND_FRAME, FloorMaskWarp, Projection, ProjectionScene,
    TravelHeading, prepare_projection, visual_pose,
)
from anda_ar_v02.pose_provider import GyroPoseProvider, GyroSample, RigidTransform
from anda_ar_v02.v02_renderer import render_v02_augmented_frame


class FastPosePath:
    def __init__(self, node, sensor_qos, metrics_qos):
        self.node = node
        self.camera_frame = node.get_parameter("fast_camera_frame").value
        extrinsic = RigidTransform(
            self.camera_frame, node.get_parameter("fast_imu_frame").value,
            json.loads(node.get_parameter("fast_imu_to_camera_xyzw").value),
        )
        self.provider = GyroPoseProvider(GROUND_FRAME, extrinsic)
        self.heading = TravelHeading()
        self.lines = ()
        self.warp = None
        self.last_image_ns = 0
        self.visual_rx_s = None

        self._imu_group = MutuallyExclusiveCallbackGroup()
        node.create_subscription(
            Imu, node.get_parameter("fast_imu_topic").value, self._on_imu, sensor_qos,
            callback_group=self._imu_group,
        )
        self.image_pub = node.create_publisher(Image, "/anda/fast/image_augmented", sensor_qos)
        self.metrics_pub = node.create_publisher(String, "/anda/fast/metrics", metrics_qos)

    def _on_imu(self, msg):
        # covariance[0] = -1 indica que el mensaje no contiene velocidad angular.
        if msg.angular_velocity_covariance[0] == -1:
            return
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        rate = msg.angular_velocity
        try:
            self.provider.add_gyro(GyroSample(stamp, msg.header.frame_id, (rate.x, rate.y, rate.z)))
        except ValueError:
            return

    def reset(self, *, new_world_stamp_ns=None):
        if new_world_stamp_ns is not None:
            self.provider.invalidate(new_world_stamp_ns - 1)
        else:
            self.provider.reset()
            self.last_image_ns = 0
        self.heading = TravelHeading()
        self.lines = ()
        self.visual_rx_s = None

    def calibrate(self, msg, K, D, width, height):
        self.reset()
        self.warp = None
        if msg.header.frame_id == self.camera_frame and msg.distortion_model in ("", "plumb_bob", "rational_polynomial"):
            if len(D) in (0, 4, 5, 8, 12, 14) and np.isfinite(D).all() and np.isfinite(K).all():
                try:
                    self.warp = FloorMaskWarp(K, D, width, height)
                except (cv2.error, np.linalg.LinAlgError):
                    self.node.get_logger().warn("Proyección rápida sin calibración utilizable")

    def accept_visual(self, msg, snap, lines, stamp_ns, now_s):
        pose = None
        if msg.header.frame_id == self.camera_frame and snap is not None and snap.valid and snap.H_g2n is not None:
            pose = visual_pose(stamp_ns, self.camera_frame, snap.H_g2n, snap.cam_xy, snap.fwd_xy)
        if pose is None:
            self.provider.invalidate(stamp_ns)
            self.heading.clear_history()
            self.lines = ()
            self.visual_rx_s = None
        elif self.provider.correct(pose):
            # El planificador modifica objetos AnchoredLine durante el siguiente plan.
            self.lines = tuple(deepcopy(lines))
            self.visual_rx_s = now_s

    def publish(self, msg, bgr, stamp_ns, now_s, started_s, *, bundle, exact_mask_pose, latest_mask_stamp):
        result = Projection("no_valid_scene")
        scene = None
        can_render = (
            self.warp is not None and self.warp.size == bgr.shape[1::-1]
            and stamp_ns > self.last_image_ns
            and (msg.header.frame_id == self.camera_frame)
        )
        if can_render and (
            self.visual_rx_s is not None
            and 0 <= (now_s - self.visual_rx_s) * 1e9 <= self.provider.max_prediction_ns
        ):
            if self.lines and bundle is not None and exact_mask_pose is not None and (
                latest_mask_stamp == bundle.stamp_ns
                and 0 <= (now_s - bundle.rx_mono) * 1e9 <= FLOOR_MAX_AGE_NS
            ):
                scene = ProjectionScene(
                    GROUND_FRAME, self.camera_frame, self.lines, bundle.stamp_ns,
                    bundle.safe_seg_u8, exact_mask_pose[2],
                )
            result = prepare_projection(self.provider, scene, stamp_ns, msg.header.frame_id, self.warp)
        self.last_image_ns = max(stamp_ns, self.last_image_ns)

        painted = result.safe_mask is not None
        visible = 0
        if painted:
            node = self.node
            bgr, visible = render_v02_augmented_frame(
                bgr=bgr, lines=scene.lines, tracking_valid=True,
                H_g2n=result.H_ground_to_camera, K=self.warp.K, D=node.D,
                safe_render_mask=result.safe_mask, show_hud=False,
                mirror=node.mirror, color_bgr=node.color_bgr, opacity=node.opacity,
                z_near=node.z_near_m, samples_per_edge=node.subdivide_edges,
                frustum_bounds=node._frustum_bounds,
            )
        elif self.node.mirror:
            bgr = cv2.flip(bgr, 1)
        out = self.node.bridge.cv2_to_imgmsg(bgr, encoding="bgr8")
        out.header = msg.header
        self.image_pub.publish(out)
        payload = {
            "stamp_ns": stamp_ns,
            "pose_status": result.reason,
            "visible_lines": visible,
            "floor_stamp_ns": scene.floor_stamp_ns if scene else None,
            "image_callback_to_publish_ms": round((time.perf_counter() - started_s) * 1e3, 3),
        }
        self.metrics_pub.publish(String(data=json.dumps(payload, separators=(",", ":"))))
