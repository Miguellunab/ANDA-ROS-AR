"""Sustitución de seguimiento exclusivamente para los ensayos del laboratorio."""

import math
from pathlib import Path
import sys

import numpy as np
import rclpy

import cv2

from anda_ar_v02.floor_tracker import FloorTracker, TrackingSnapshot
from anda_ar_v02.v02_node import AndaV02Node
from replay_lab.metrics import stamp_ns
from replay_lab.reference import Plane, References

from .common import read_json


class GroundPose:
    def __init__(self, plane, pose):
        position, orientation = pose
        forward = orientation[:, 2] - plane.normal * (orientation[:, 2] @ plane.normal)
        if np.linalg.norm(forward) < 0.15:
            # Con mirada vertical el eje superior de la imagen conserva el rumbo horizontal.
            forward = -orientation[:, 1] + plane.normal * (orientation[:, 1] @ plane.normal)
        forward /= np.linalg.norm(forward)
        self.basis = np.column_stack((np.cross(forward, plane.normal), forward))
        self.origin = position - plane.height(position) * plane.normal
        self.plane = plane

    def matrices(self, pose):
        position, orientation = pose
        # La pose es óptica camera->world. H lleva coordenadas métricas en el plano a rayos normalizados.
        H = orientation.T @ np.column_stack((self.basis, self.origin - position))
        if abs(np.linalg.det(H)) < 1e-6:
            raise ValueError("Pose de referencia degenerada sobre el plano.")
        return H, np.linalg.inv(H)

    def snapshot(self, pose, reset):
        H, inverse = self.matrices(pose)
        position, orientation = pose
        forward = self.basis.T @ orientation[:, 2]
        if np.linalg.norm(forward) < 0.15:
            forward = self.basis.T @ -orientation[:, 1]
        forward /= np.linalg.norm(forward)
        return TrackingSnapshot(
            state="TRACKING", reason="pose_referencia", valid=True, H_g2n=H, H_n2g=inverse,
            cam_xy=self.basis.T @ (position - self.origin), cam_height_m=float(self.plane.height(position)),
            fwd_xy=forward, yaw_deg=math.degrees(math.atan2(forward[1], forward[0])),
            num_tracked=0, num_inliers=0, inlier_ratio=0., reproj_err_px=0., median_flow_px=0.,
            keyframe_count=0, confidence=1., tracked_px=np.empty((0, 2)), prev_px=np.empty((0, 2)),
            inlier_mask=np.empty(0, dtype=bool), reset_world=reset,
        )


class PoseTracker(FloorTracker):
    def __init__(self, calibration, references, plane):
        super().__init__(calibration=calibration)
        self.references = references
        self.plane = plane
        self.ground = None
        self.stamp = None

    def reset(self):
        super().reset()
        self.ground = None

    def process_frame(self, *args, **kwargs):
        pose = self.references.pose_at(self.stamp)
        if pose is None or self.plane.height(pose[0]) <= 0.05:
            return self._lost_snapshot("pose_referencia_ausente", args[0], args[3])
        initial = self.ground is None
        if initial:
            self.ground = GroundPose(self.plane, pose)
        return self.ground.snapshot(pose, initial)


class LabNode(AndaV02Node):
    def __init__(self, plan):
        super().__init__()
        calibration = self.tracker.calibration
        if plan["inject_pose"]:
            references = References(Path(plan["bag"]), read_depth=False)
            plane = Plane.from_coefficients(plan["plane"]["plane"])
            self.tracker = PoseTracker(calibration, references, plane)
        else:
            self.tracker = FloorTracker(calibration=calibration, min_floor_ratio=self.min_floor_ratio,
                                        **plan["config"]["tracker"])

    def _on_image(self, message):
        if isinstance(self.tracker, PoseTracker):
            self.tracker.stamp = stamp_ns(message)
        super()._on_image(message)


def main():
    plan = read_json(Path(sys.argv[1]))
    threads = plan["config"].get("opencv_threads")
    if threads is not None:
        cv2.setNumThreads(threads)
    if sys.argv[2] == "--perception":
        from anda_ar_perception.perception_node import main as perception_main
        perception_main(args=sys.argv[3:])
        return
    rclpy.init(args=sys.argv[2:])
    node = LabNode(plan) if plan["inject_pose"] or plan["custom_tracker"] else AndaV02Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
