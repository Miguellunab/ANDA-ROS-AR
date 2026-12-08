"""Decodificacion de telemetria JSONL/UDP desde el host viture_carina_bridge."""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
import socket
from typing import Union

from anda_viture_bridge.transforms import QuatXYZW, Vector3, normalize_quat_xyzw


def _finite_vec3(values) -> Vector3:
    if not isinstance(values, (list, tuple)) or len(values) != 3:
        raise ValueError("Se esperaba vector de 3 componentes")
    out = tuple(float(v) for v in values)
    if not all(math.isfinite(v) for v in out):
        raise ValueError("Vector contiene valores no finitos")
    return out  # type: ignore[return-value]


def _finite_quat4(values) -> QuatXYZW:
    if not isinstance(values, (list, tuple)) or len(values) != 4:
        raise ValueError("Se esperaba cuaternion de 4 componentes")
    out = tuple(float(v) for v in values)
    if not all(math.isfinite(v) for v in out):
        raise ValueError("Cuaternion contiene valores no finitos")
    return out  # type: ignore[return-value]


@dataclass(frozen=True)
class MetaPacket:
    sdk_version: str
    market_name: str
    firmware_version: str
    dof: int
    simulated: bool = False


@dataclass(frozen=True)
class PosePacket:
    seq: int
    sdk_ts_s: float
    recv_mono_ns: int
    recv_wall_ns: int
    rc: int
    status: int
    dof: int
    pos_gl: Vector3
    quat_gl_wxyz: QuatXYZW
    pos_ros: Vector3
    quat_ros_xyzw: QuatXYZW
    ypr_deg: Vector3
    poll_hz: float
    pose_cb_hz: float
    simulated: bool = False

    @property
    def is_valid(self) -> bool:
        return self.rc == 0 and self.status == 0


@dataclass(frozen=True)
class ImuPacket:
    seq: int
    sdk_ts_s: float
    recv_mono_ns: int
    recv_wall_ns: int
    accel: Vector3
    gyro: Vector3
    hz: float
    simulated: bool = False


@dataclass(frozen=True)
class StatusPacket:
    recv_mono_ns: int
    connected: bool
    sdk_version: str
    firmware_version: str
    stereo_seq: int
    stereo_w: int
    stereo_h: int
    stereo_hz: float
    imu_hz: float
    vsync_hz: float
    poll_hz: float


TelemetryPacket = Union[MetaPacket, PosePacket, ImuPacket, StatusPacket]


def parse_telemetry_line(
    line: str,
    *,
    accel_scale: float = 1.0,
    gyro_scale: float = 1.0,
) -> TelemetryPacket | None:
    """Parsea una linea JSONL del daemon nativo en un paquete tipado."""
    text = line.strip()
    if not text:
        return None
    raw = json.loads(text)
    if not isinstance(raw, dict):
        raise ValueError("Paquete JSON debe ser un objeto")
    kind = raw.get("type")

    if kind == "meta":
        return MetaPacket(
            sdk_version=str(raw.get("sdk_version", "unknown")),
            market_name=str(raw.get("market_name", "unknown")),
            firmware_version=str(raw.get("firmware_version", "unknown")),
            dof=int(raw.get("dof", 6)),
            simulated=bool(raw.get("simulated", False)),
        )

    if kind == "pose":
        q_ros = normalize_quat_xyzw(_finite_quat4(raw["quat_ros_xyzw"]))
        return PosePacket(
            seq=int(raw["seq"]),
            sdk_ts_s=float(raw.get("sdk_ts_s", 0.0)),
            recv_mono_ns=int(raw["recv_mono_ns"]),
            recv_wall_ns=int(raw.get("recv_wall_ns", raw["recv_mono_ns"])),
            rc=int(raw.get("rc", 0)),
            status=int(raw.get("status", 1)),
            dof=int(raw.get("dof", 6)),
            pos_gl=_finite_vec3(raw["pos_gl"]),
            quat_gl_wxyz=_finite_quat4(raw["quat_gl_wxyz"]),
            pos_ros=_finite_vec3(raw["pos_ros"]),
            quat_ros_xyzw=q_ros,
            ypr_deg=_finite_vec3(raw.get("ypr_deg", (0.0, 0.0, 0.0))),
            poll_hz=float(raw.get("poll_hz", 0.0)),
            pose_cb_hz=float(raw.get("pose_cb_hz", 0.0)),
            simulated=bool(raw.get("simulated", False)),
        )

    if kind == "imu":
        ax, ay, az = _finite_vec3(raw["accel"])
        gx, gy, gz = _finite_vec3(raw["gyro"])
        return ImuPacket(
            seq=int(raw["seq"]),
            sdk_ts_s=float(raw.get("sdk_ts_s", 0.0)),
            recv_mono_ns=int(raw["recv_mono_ns"]),
            recv_wall_ns=int(raw.get("recv_wall_ns", raw["recv_mono_ns"])),
            accel=(ax * accel_scale, ay * accel_scale, az * accel_scale),
            gyro=(gx * gyro_scale, gy * gyro_scale, gz * gyro_scale),
            hz=float(raw.get("hz", 0.0)),
            simulated=bool(raw.get("simulated", False)),
        )

    if kind == "status":
        return StatusPacket(
            recv_mono_ns=int(raw["recv_mono_ns"]),
            connected=bool(raw.get("connected", False)),
            sdk_version=str(raw.get("sdk_version", "unknown")),
            firmware_version=str(raw.get("firmware_version", "unknown")),
            stereo_seq=int(raw.get("stereo_seq", 0)),
            stereo_w=int(raw.get("stereo_w", 0)),
            stereo_h=int(raw.get("stereo_h", 0)),
            stereo_hz=float(raw.get("stereo_hz", 0.0)),
            imu_hz=float(raw.get("imu_hz", 0.0)),
            vsync_hz=float(raw.get("vsync_hz", 0.0)),
            poll_hz=float(raw.get("poll_hz", 0.0)),
        )

    return None


class UdpTelemetryReceiver:
    """Receptor UDP no bloqueante para paquetes JSONL desde viture_carina_bridge."""

    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 19735,
        *,
        accel_scale: float = 1.0,
        gyro_scale: float = 1.0,
    ) -> None:
        self.host = host
        self.port = int(port)
        self.accel_scale = float(accel_scale)
        self.gyro_scale = float(gyro_scale)
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind((self.host, self.port))
        self._sock.setblocking(False)
        self.bound_port = self._sock.getsockname()[1]

    def drain(self, max_packets: int = 128) -> list[TelemetryPacket]:
        packets: list[TelemetryPacket] = []
        for _ in range(max_packets):
            try:
                data, _ = self._sock.recvfrom(65535)
            except BlockingIOError:
                break
            text = data.decode("utf-8", errors="replace")
            for line in text.splitlines():
                pkt = parse_telemetry_line(
                    line,
                    accel_scale=self.accel_scale,
                    gyro_scale=self.gyro_scale,
                )
                if pkt is not None:
                    packets.append(pkt)
        return packets

    def close(self) -> None:
        try:
            self._sock.close()
        except OSError:
            pass
