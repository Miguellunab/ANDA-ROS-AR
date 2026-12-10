"""Contrato de renderizado local y proyección por ojo, sin acceso a dispositivos USB."""

from dataclasses import dataclass
import json
import math
import socket
import time


PORT = 45455
MAX_LINES = 128
MAX_PACKET = 32768
MAX_POSE_NS = 150_000_000
MAX_SCENE_NS = 1_000_000_000


def vector(values, length):
    if len(values) != length or any(type(v) not in (int, float) or not math.isfinite(v) for v in values):
        raise ValueError(f"Se esperaban {length} números finitos.")
    return tuple(values)


@dataclass(frozen=True)
class Pose:
    translation: tuple
    quaternion: tuple

    def __post_init__(self):
        vector(self.translation, 3)
        q = vector(self.quaternion, 4)
        if abs(math.hypot(*q) - 1.0) > 1e-3:
            raise ValueError("El cuaternión XYZW debe ser unitario.")

    def to_glasses(self, point):
        x, y, z = (p - t for p, t in zip(point, self.translation))
        a, b, c, w = self.quaternion
        # Producto cruzado con el vector del cuaternión inverso.
        u, v, s = c * y - b * z, a * z - c * x, b * x - a * y
        return (x + 2 * (w * u + c * v - b * s),
                y + 2 * (w * v + a * s - c * u),
                z + 2 * (w * s + b * u - a * v))


@dataclass(frozen=True)
class Eye:
    matrix: tuple

    def __post_init__(self):
        for row in vector_rows(self.matrix):
            vector(row, 4)

    def project(self, a, b, near=0.05):
        def homogeneous(point):
            return tuple(sum(f * p for f, p in zip(row, (*point, 1))) for row in self.matrix)

        a, b = homogeneous(a), homogeneous(b)
        if a[2] < near and b[2] < near:
            return None

        def clip(point, other):
            if point[2] >= near:
                return point
            fraction = (near - point[2]) / (other[2] - point[2])
            return (*(x + fraction * (y - x) for x, y in zip(point[:2], other[:2])), near)

        a, b = clip(a, b), clip(b, a)
        return ((a[0] / a[2], a[1] / a[2]), (b[0] / b[2], b[1] / b[2]))


def vector_rows(matrix):
    if len(matrix) != 3:
        raise ValueError("La matriz por ojo debe ser de 3 × 4.")
    return matrix


def load_optics(path, names, viewport):
    with path.open() as stream:
        profile = json.load(stream)
    if profile["schema"] != 1 or profile["method"] != "experimental-dlt":
        raise ValueError("Perfil óptico experimental incompatible.")
    eyes = []
    for name in names:
        spec = profile["eyes"][name]
        if tuple(spec["viewport_px"]) != viewport:
            raise ValueError(f"El perfil de {name} requiere {spec['viewport_px']} px por vista.")
        eyes.append(Eye(spec["matrix"]))
    return eyes


class Receiver:
    """Retiene solo la última pose y escena, con caducidad y nueva época al reiniciar."""

    def __init__(self, port, world_frame="odom"):
        self.world_frame = world_frame
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 65536)
            self.socket.bind(("127.0.0.1", port))
            self.socket.setblocking(False)
        except OSError:
            self.socket.close()
            raise
        self.epoch = -1
        self.pose = self.scene = None
        self.stamps = {"pose": 0, "scene": 0}

    def receive(self, data, now):
        packet = json.loads(data)
        if packet["v"] != 1 or packet["frame"] != self.world_frame:
            return
        kind, stamp, epoch = packet["kind"], packet["stamp_ns"], packet["epoch"]
        if kind not in self.stamps or type(stamp) is not int or type(epoch) is not int:
            return
        if not (0 <= now - stamp <= MAX_SCENE_NS) or not (0 <= epoch <= stamp):
            return
        if epoch < self.epoch or (epoch == self.epoch and stamp <= self.stamps[kind]):
            return
        if kind == "pose":
            value = None
            if packet["valid"] is True:
                value = Pose(vector(packet["translation"], 3), vector(packet["quaternion_xyzw"], 4))
        else:
            if len(packet["lines"]) > MAX_LINES:
                return
            value = []
            for a, b, alpha, expires in packet["lines"]:
                opacity, = vector([alpha], 1)
                if not 0 <= opacity <= 1 or type(expires) is not int or expires < stamp:
                    return
                value.append((vector(a, 3), vector(b, 3), opacity, expires))

        if epoch > self.epoch:
            self.pose = self.scene = None
            self.stamps = {"pose": 0, "scene": 0}
            self.epoch = epoch
        self.stamps[kind] = stamp
        if kind == "pose":
            self.pose = value
        else:
            self.scene = value

    def latest(self):
        # Limita el trabajo por repintado aunque el emisor sea más rápido.
        for _ in range(64):
            try:
                data = self.socket.recv(MAX_PACKET + 1)
            except BlockingIOError:
                break
            if len(data) <= MAX_PACKET:
                try:
                    self.receive(data, time.monotonic_ns())
                except (ValueError, TypeError, KeyError, OverflowError, RecursionError):
                    continue
        now = time.monotonic_ns()
        if (self.pose is None or self.scene is None or now - self.stamps["pose"] > MAX_POSE_NS
                or now - self.stamps["scene"] > MAX_SCENE_NS):
            return None, ()
        return self.pose, [(a, b, alpha) for a, b, alpha, expires in self.scene if expires > now]


def synthetic(elapsed, stereo):
    """Muestras deliberadamente sintéticas para verificar movimiento y disparidad."""
    pose = Pose((0, 0.22 * math.sin(elapsed), 1.55), (0, 0, 0, 1))
    lines = [((distance, -0.52, 0.0), (distance, 0.52, 0.0), 1.0)
             for distance in (2, 2.6, 3.2, 3.8, 4.4)]
    offsets = (0.035, -0.035) if stereo else (0.0,)
    eyes = [Eye(((0.5, -0.95, 0, 0.95 * y), (0.50, 0, -1.35, 0), (1, 0, 0, 0))) for y in offsets]
    return pose, lines, eyes
