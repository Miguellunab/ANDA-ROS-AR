"""Adaptador entre telemetria Carina y ANDA Fast Pose Provider (GyroPoseProvider)."""

from __future__ import annotations

from anda_ar_v02.pose_provider import (
    GyroPoseProvider,
    GyroSample,
    PoseEstimate,
    PoseSample,
    RigidTransform,
)
from anda_viture_bridge.protocol import ImuPacket, PosePacket
from anda_viture_bridge.transforms import ExtrinsicConfig, WalkingHeadingEstimator, gl_vec_to_ros


class VitureFastPoseAdapter:
    """Integra pose 6DoF Carina + IMU giroscopio sobre GyroPoseProvider."""

    def __init__(
        self,
        *,
        world_frame: str = "viture_odom",
        glasses_frame: str = "viture_glasses_link",
        imu_frame: str = "viture_imu_link",
        glasses_from_imu: RigidTransform | None = None,
        rgb_extrinsic: ExtrinsicConfig | None = None,
        max_prediction_ns: int = 100_000_000,
        max_gyro_gap_ns: int = 25_000_000,
        imu_is_opengl_frame: bool = True,
    ) -> None:
        self.world_frame = world_frame
        self.glasses_frame = glasses_frame
        self.imu_frame = imu_frame
        self.imu_is_opengl_frame = imu_is_opengl_frame

        mount = glasses_from_imu or RigidTransform(glasses_frame, imu_frame)
        self.provider = GyroPoseProvider(
            world_frame,
            mount,
            max_prediction_ns=max_prediction_ns,
            max_gyro_gap_ns=max_gyro_gap_ns,
        )
        self.rgb_extrinsic = rgb_extrinsic or ExtrinsicConfig(
            parent_frame=glasses_frame,
            child_frame="viture_rgb_optical_frame",
        )
        self.rgb_rigid = RigidTransform(
            self.rgb_extrinsic.parent_frame,
            self.rgb_extrinsic.child_frame,
            self.rgb_extrinsic.rotation_xyzw,
            self.rgb_extrinsic.translation_m,
        )
        self.heading_estimator = WalkingHeadingEstimator(min_step_m=0.12)
        self.latest_pose: PosePacket | None = None
        self.latest_imu: ImuPacket | None = None

    def ingest_imu(self, pkt: ImuPacket) -> bool:
        self.latest_imu = pkt
        stamp_ns = pkt.recv_mono_ns
        gyro = gl_vec_to_ros(*pkt.gyro) if self.imu_is_opengl_frame else pkt.gyro
        return self.provider.add_gyro(GyroSample(stamp_ns, self.imu_frame, gyro))

    def ingest_pose(self, pkt: PosePacket) -> bool:
        self.latest_pose = pkt
        t_s = pkt.recv_mono_ns * 1e-9
        self.heading_estimator.update(
            pkt.pos_ros[0],
            pkt.pos_ros[1],
            t_s,
            pkt.is_valid and pkt.dof == 6,
        )
        if not pkt.is_valid:
            self.provider.invalidate(pkt.recv_mono_ns)
            return False
        position = pkt.pos_ros if pkt.dof == 6 else None
        sample = PoseSample(
            stamp_ns=pkt.recv_mono_ns,
            world_frame=self.world_frame,
            child_frame=self.glasses_frame,
            orientation_xyzw=pkt.quat_ros_xyzw,
            position_m=position,
            source="viture_carina_6dof" if pkt.dof == 6 else "viture_carina_3dof",
        )
        return self.provider.correct(sample)

    def estimate_glasses(self, stamp_ns: int) -> PoseEstimate:
        return self.provider.estimate(stamp_ns)

    def estimate_rgb_camera(self, stamp_ns: int) -> PoseEstimate:
        """Compone T_world_glasses @ T_glasses_rgb_optical sin confundir ambos marcos."""
        est = self.provider.estimate(stamp_ns)
        if est.pose is None:
            return est
        cam_pose = est.pose.at_child(self.rgb_rigid)
        return PoseEstimate(
            state=est.state,
            pose=cam_pose,
            position_stamp_ns=est.position_stamp_ns,
            gyro_stamp_ns=est.gyro_stamp_ns,
            reason=est.reason,
        )
