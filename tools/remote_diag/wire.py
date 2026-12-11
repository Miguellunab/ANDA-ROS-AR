"""Protocolo v1 del diagnostico remoto (el otro extremo es native/viture_bridge/include/anda_remote_diag.hpp).

Mensaje: cabecera de 20 B + payload.
  u32 magic 0x31474441 | u8 type | u8 flags | u16 reserved | u32 len | u64 mono_ns (reloj monotono de la placa)
"""
from __future__ import annotations

import json
import struct
from dataclasses import dataclass
from typing import Iterator, Optional

MAGIC = 0x31474441
HDR = struct.Struct("<IBBHIQ")
assert HDR.size == 20

T_HELLO, T_RGB, T_STEREO, T_IMU, T_POSE, T_SCENE, T_PERF, T_EVENT, T_POSECB = 1, 2, 3, 4, 5, 6, 7, 8, 9
T_CTRL, T_PING, T_PONG = 20, 21, 22
TYPE_NAMES = {1: "hello", 2: "rgb", 3: "stereo", 4: "imu", 5: "pose", 6: "scene", 7: "perf", 8: "event", 9: "posecb",
              20: "ctrl", 21: "ping", 22: "pong"}

# Fuentes (mascara de bits, igual que enum Src)
S_POSE, S_IMU, S_STEREO, S_RGB, S_SCENE, S_PERF, S_EVENTS, S_POSECB = 1, 2, 4, 8, 16, 32, 64, 128
SRC_NAMES = {"pose": S_POSE, "imu": S_IMU, "stereo": S_STEREO, "rgb": S_RGB, "scene": S_SCENE, "perf": S_PERF,
             "events": S_EVENTS, "posecb": S_POSECB}
F_PREROLL, F_BURST = 1, 2

RGB_SUB = struct.Struct("<IIIQQ")                 # w h seq sdk_ts_ns cb_index  (28 B)
STEREO_SUB = struct.Struct("<IIdIIQ")             # w h sdk_ts mask pad cb_index (32 B)
IMU_REC = struct.Struct("<Qd6f")                  # mono_ns sdk_ts v[6]         (40 B)
POSECB_REC = struct.Struct("<d16f")
POSE_FMT = "<3Q4i35f3i4ff3i4Q"
POSE_REC = struct.Struct(POSE_FMT)                # 256 B
assert RGB_SUB.size == 28 and STEREO_SUB.size == 32 and IMU_REC.size == 40 and POSE_REC.size == 256

POSE_FIELDS = (["t_req_ns", "t_done_ns", "gen", "rc", "status", "pred_rc", "pred_status"]
               + [f"raw{i}" for i in range(7)] + [f"pred{i}" for i in range(7)] + [f"fused{i}" for i in range(7)]
               + [f"rel{i}" for i in range(7)] + [f"render{i}" for i in range(7)]
               + ["fus_mode", "fus_valid", "fus_flags", "dev_mm", "dev_deg", "innov_mm", "innov_deg", "speed_mps",
                  "lines_visible", "drift_suspect", "recovery_flags", "imu_count", "stereo_count", "rgb_count",
                  "posecb_count"])
assert len(POSE_FIELDS) == len(struct.unpack(POSE_FMT, bytes(256)))


@dataclass
class Msg:
    type: int
    flags: int
    mono_ns: int
    payload: bytes
    offset: int = 0          # posicion del mensaje (cabecera) en el fichero/flujo, para los indices

    @property
    def name(self) -> str:
        return TYPE_NAMES.get(self.type, f"t{self.type}")


def pack(mtype: int, payload: bytes, mono_ns: int = 0, flags: int = 0) -> bytes:
    return HDR.pack(MAGIC, mtype, flags, 0, len(payload), mono_ns) + payload


def pack_ctrl(obj: dict) -> bytes:
    return pack(T_CTRL, json.dumps(obj, separators=(",", ":")).encode())


class Parser:
    """Acumula bytes y devuelve mensajes completos; reporta corrupcion en vez de ocultarla."""

    def __init__(self, base_offset: int = 0):
        self.buf = bytearray()
        self.pos = base_offset
        self.errors = 0

    def feed(self, data: bytes) -> Iterator[Msg]:
        self.buf += data
        i = 0
        n = len(self.buf)
        while n - i >= HDR.size:
            magic, t, fl, _r, ln, ns = HDR.unpack_from(self.buf, i)
            if magic != MAGIC or ln > (64 << 20):
                self.errors += 1
                # resincroniza buscando el siguiente magic
                j = self.buf.find(b"ADG1", i + 1)
                if j < 0:
                    i = max(i, n - 3)
                    break
                self.pos += j - i
                i = j
                continue
            if n - i < HDR.size + ln:
                break
            yield Msg(t, fl, ns, bytes(self.buf[i + HDR.size:i + HDR.size + ln]), self.pos)
            self.pos += HDR.size + ln
            i += HDR.size + ln
        del self.buf[:i]


def read_file(path: str) -> Iterator[Msg]:
    p = Parser()
    with open(path, "rb") as f:
        while True:
            chunk = f.read(1 << 20)
            if not chunk:
                break
            yield from p.feed(chunk)


def decode_pose(payload: bytes) -> dict:
    return dict(zip(POSE_FIELDS, POSE_REC.unpack(payload[:POSE_REC.size])))


def decode_rgb(payload: bytes) -> dict:
    w, h, seq, ts, idx = RGB_SUB.unpack_from(payload)
    return {"w": w, "h": h, "seq": seq, "sdk_ts_ns": ts, "cb_index": idx, "jpeg": payload[RGB_SUB.size:]}


def decode_stereo(payload: bytes) -> dict:
    w, h, ts, mask, _pad, idx = STEREO_SUB.unpack_from(payload)
    planes = {}
    off = STEREO_SUB.size
    size = w * h
    for bit, name in ((1, "L"), (2, "R")):
        if mask & bit and off + size <= len(payload):
            planes[name] = payload[off:off + size]
            off += size
    return {"w": w, "h": h, "sdk_ts": ts, "mask": mask, "cb_index": idx, "planes": planes}


def decode_imu(payload: bytes) -> list:
    return [IMU_REC.unpack_from(payload, i) for i in range(0, len(payload) - IMU_REC.size + 1, IMU_REC.size)]


def decode_json(payload: bytes) -> Optional[dict]:
    try:
        return json.loads(payload.decode("utf-8", "replace"))
    except ValueError:
        return None
