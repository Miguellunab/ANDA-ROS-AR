"""Visor de desarrollo en la pantalla del MacBook para ANDA V0.3.0."""

from __future__ import annotations

import ctypes
import json
import sys
import threading
import time
from typing import Optional

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from anda_ar_v03.dev_dashboard import (
    PREVIEW_PARAM_SPECS,
    V033_PARAM_SPECS,
    get_preview_button_rects,
    get_v033_button_rects,
    get_v034_button_rects,
)


V034_KEYBINDINGS = {
    "esc": "quit",
    "q": "quit",
    "1-9,0": "select_param",
    ",/. / left/right": "adjust_param",
    "r": "recenter",
    "s": "toggle_seg",
    "v": "toggle_record",
    "m/space": "mark_incident",
    "b": "toggle_stable_hybrid",
    "e": "toggle_heading_estimator",
    "j": "toggle_tracker_health",
    "p": "toggle_near_proximity",
    "f": "toggle_motion_filter_mode",
    "o": "toggle_projection_overlay",
    "k": "save_config_copy",
    "+/-": "eye_height_delta_5cm",
    "[/]": "eye_height_delta_1cm",
    "c": "calibrate_floor",
    "t": "calibrate_touch",
    "g": "toggle_grid",
    "l": "cycle_heading_mode",
    "d": "toggle_down_gaze",
    "w": "save_calibration",
    "a": "toggle_audio",
    "i": "toggle_visual",
    "u": "cycle_cue_mode",
    "y": "recalibrate_baseline",
    "n": "cycle_bpm_preset",
    "z": "volume_down",
    "x": "volume_up",
}


def _bring_self_to_foreground() -> None:
    """Bring the current Python/OpenCV process and its windows to foreground on macOS."""
    if sys.platform != "darwin":
        return
    try:
        objc = ctypes.cdll.LoadLibrary("/usr/lib/libobjc.dylib")
        objc.objc_getClass.restype = ctypes.c_void_p
        objc.objc_getClass.argtypes = [ctypes.c_char_p]
        objc.sel_registerName.restype = ctypes.c_void_p
        objc.sel_registerName.argtypes = [ctypes.c_char_p]

        send_id = ctypes.CFUNCTYPE(ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p)(
            ("objc_msgSend", objc)
        )
        send_bool = ctypes.CFUNCTYPE(ctypes.c_bool, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_bool)(
            ("objc_msgSend", objc)
        )
        send_long = ctypes.CFUNCTYPE(ctypes.c_bool, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_long)(
            ("objc_msgSend", objc)
        )
        send_uint = ctypes.CFUNCTYPE(ctypes.c_ulong, ctypes.c_void_p, ctypes.c_void_p)(
            ("objc_msgSend", objc)
        )
        send_obj_idx = ctypes.CFUNCTYPE(ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_ulong)(
            ("objc_msgSend", objc)
        )
        send_void_id = ctypes.CFUNCTYPE(None, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p)(
            ("objc_msgSend", objc)
        )

        ns_app_cls = objc.objc_getClass(b"NSApplication")
        if not ns_app_cls:
            return
        ns_app = send_id(ns_app_cls, objc.sel_registerName(b"sharedApplication"))
        if not ns_app:
            return
        send_long(ns_app, objc.sel_registerName(b"setActivationPolicy:"), 0)  # NSApplicationActivationPolicyRegular
        send_bool(ns_app, objc.sel_registerName(b"activateIgnoringOtherApps:"), True)
        wins = send_id(ns_app, objc.sel_registerName(b"windows"))
        if wins:
            cnt = send_uint(wins, objc.sel_registerName(b"count"))
            sel_obj = objc.sel_registerName(b"objectAtIndex:")
            sel_front = objc.sel_registerName(b"makeKeyAndOrderFront:")
            for idx in range(cnt):
                win = send_obj_idx(wins, sel_obj, idx)
                if win:
                    send_void_id(win, sel_front, None)
    except Exception:
        pass


class DevViewerNode(Node):
    """Muestra /anda/v03/debug_image/compressed en una ventana OpenCV y reenvía atajos."""

    def __init__(self) -> None:
        super().__init__("anda_v03_dev_viewer")
        self.declare_parameter("topic", "/anda/v03/debug_image/compressed")
        self.declare_parameter("window_name", "ANDA V0.3.0 Dev Viewer")
        self.declare_parameter("preview_ui", False)
        self.declare_parameter("ui_mode", "")

        self.topic = str(self.get_parameter("topic").value)
        self.win_name = str(self.get_parameter("window_name").value)
        self.preview_ui = bool(self.get_parameter("preview_ui").value)
        raw_ui_mode = str(self.get_parameter("ui_mode").value or "").strip().lower()
        self.ui_mode = raw_ui_mode if raw_ui_mode else ("v032" if self.preview_ui else "legacy")
        if self.ui_mode in ("v033", "v034"):
            self.preview_ui = True

        self._lock = threading.Lock()
        self._latest_bgr: Optional[np.ndarray] = None
        self._new_img: bool = True
        self._last_rx_s: float = 0.0
        self._ui_initialized: bool = False
        self._fg_nudges_pending: list[float] = []
        self._quit_requested: bool = False
        self._selected_param: str = "spacing"
        specs = V033_PARAM_SPECS if self.ui_mode in ("v033", "v034") else PREVIEW_PARAM_SPECS
        self._param_specs = specs
        self._param_steps = {p: step for p, _, step in specs}
        if self.ui_mode == "v034":
            self._button_rects = get_v034_button_rects()
        elif self.ui_mode == "v033":
            self._button_rects = get_v033_button_rects()
        else:
            self._button_rects = get_preview_button_rects()

        self.ctrl_pub = self.create_publisher(String, "/anda/v03/control", 10)
        self.sub = self.create_subscription(CompressedImage, self.topic, self._on_img, 2)
        self.get_logger().info(f"Dev viewer subscribed to {self.topic} (preview_ui={self.preview_ui})")

    def _on_img(self, msg: CompressedImage) -> None:
        arr = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        if img is None:
            return
        with self._lock:
            self._latest_bgr = img
            self._last_rx_s = time.monotonic()
            self._new_img = True

    def send_ctrl(self, payload: dict) -> None:
        m = String()
        m.data = json.dumps(payload)
        self.ctrl_pub.publish(m)

    def _on_mouse(self, event: int, x: int, y: int, flags: int, userdata: object) -> None:
        del flags, userdata
        if not self.preview_ui or event != cv2.EVENT_LBUTTONDOWN:
            return
        for (x0, y0, x1, y1), payload, _ in self._button_rects:
            if x0 <= x <= x1 and y0 <= y <= y1:
                cmd = payload.get("cmd", "")
                if cmd in ("select_param", "adjust_param"):
                    self._selected_param = str(payload.get("param", self._selected_param))
                if cmd == "quit":
                    self.send_ctrl({"cmd": "quit"})
                    self._quit_requested = True
                else:
                    self.send_ctrl(payload)
                return

    def poll_ui(self) -> bool:
        if self._quit_requested:
            return False
        with self._lock:
            img = None if self._latest_bgr is None else self._latest_bgr
            fresh = self._new_img
            self._new_img = False
        if img is None:
            h_init = 820 if self.ui_mode == "v034" else (760 if self.ui_mode == "v033" else (680 if self.preview_ui else 540))
            w_init = 1280 if self.preview_ui else 1240
            img = np.zeros((h_init, w_init, 3), dtype=np.uint8)
            cv2.putText(
                img,
                "ANDA Preview Viewer - esperando flujo de v03_node...",
                (180, h_init // 2),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.75,
                (180, 200, 190),
                2,
            )
        if not self._ui_initialized:
            cv2.namedWindow(self.win_name, cv2.WINDOW_AUTOSIZE)
            if self.preview_ui:
                cv2.setMouseCallback(self.win_name, self._on_mouse)
            self._ui_initialized = True
            cv2.imshow(self.win_name, img)
            _bring_self_to_foreground()
            now_fg = time.monotonic()
            self._fg_nudges_pending = [now_fg + 2.0, now_fg + 4.5]
        elif fresh:
            cv2.imshow(self.win_name, img)

        if self._fg_nudges_pending:
            now_fg = time.monotonic()
            if now_fg >= self._fg_nudges_pending[0]:
                self._fg_nudges_pending.pop(0)
                _bring_self_to_foreground()
        try:
            if cv2.getWindowProperty(self.win_name, cv2.WND_PROP_VISIBLE) < 1:
                self.send_ctrl({"cmd": "quit"})
                return False
        except cv2.error:
            pass

        key_raw = cv2.waitKey(1 if fresh else 4)
        if key_raw == -1:
            return True
        key = key_raw & 0xFF
        if key == 27 or key in (ord("q"), ord("Q")):
            self.send_ctrl({"cmd": "quit"})
            return False
        if self.ui_mode in ("v033", "v034") and (ord("1") <= key <= ord("9") or key == ord("0")):
            idx = 9 if key == ord("0") else (key - ord("1"))
            p_name = self._param_specs[idx][0]
            self._selected_param = p_name
            self.send_ctrl({"cmd": "select_param", "param": p_name})
        elif self.preview_ui and ord("1") <= key <= ord("8"):
            idx = key - ord("1")
            p_name = PREVIEW_PARAM_SPECS[idx][0]
            self._selected_param = p_name
            self.send_ctrl({"cmd": "select_param", "param": p_name})
        elif self.preview_ui and key in (ord(","), ord("<"), 2, 81):
            step = self._param_steps.get(self._selected_param, 0.02)
            self.send_ctrl({"cmd": "adjust_param", "param": self._selected_param, "delta": -step})
        elif self.preview_ui and key in (ord("."), ord(">"), 3, 83):
            step = self._param_steps.get(self._selected_param, 0.02)
            self.send_ctrl({"cmd": "adjust_param", "param": self._selected_param, "delta": step})
        elif key in (ord("r"), ord("R")):
            self.send_ctrl({"cmd": "recenter"})
        elif key in (ord("s"), ord("S")):
            self.send_ctrl({"cmd": "toggle_seg"})
        elif key in (ord("h"), ord("H")) and not self.preview_ui:
            self.send_ctrl({"cmd": "toggle_hud"})
        elif key in (ord("v"), ord("V")):
            self.send_ctrl({"cmd": "toggle_record"})
        elif key in (ord("m"), ord("M"), 32):
            self.send_ctrl({"cmd": "mark_incident"})
        elif key in (ord("b"), ord("B")):
            self.send_ctrl({"cmd": "toggle_stable_hybrid"})
        elif key in (ord("e"), ord("E")):
            self.send_ctrl({"cmd": "toggle_heading_estimator"})
        elif key in (ord("j"), ord("J")):
            self.send_ctrl({"cmd": "toggle_tracker_health"})
        elif key in (ord("p"), ord("P")):
            self.send_ctrl({"cmd": "toggle_near_proximity"})
        elif key in (ord("f"), ord("F")):
            self.send_ctrl({"cmd": "toggle_motion_filter_mode"})
        elif key in (ord("o"), ord("O")):
            self.send_ctrl({"cmd": "toggle_projection_overlay"})
        elif key in (ord("k"), ord("K")):
            self.send_ctrl({"cmd": "save_config_copy"})
        elif key in (ord("+"), ord("=")):
            self.send_ctrl({"cmd": "eye_height_delta", "delta": 0.05})
        elif key in (ord("-"), ord("_")):
            self.send_ctrl({"cmd": "eye_height_delta", "delta": -0.05})
        elif key == ord("]"):
            self.send_ctrl({"cmd": "eye_height_delta", "delta": 0.01})
        elif key == ord("["):
            self.send_ctrl({"cmd": "eye_height_delta", "delta": -0.01})
        elif key in (ord("c"), ord("C")):
            self.send_ctrl({"cmd": "calibrate_floor"})
        elif key in (ord("t"), ord("T")):
            self.send_ctrl({"cmd": "calibrate_touch"})
        elif key in (ord("g"), ord("G")):
            self.send_ctrl({"cmd": "toggle_grid"})
        elif key in (ord("l"), ord("L")):
            self.send_ctrl({"cmd": "cycle_heading_mode" if self.preview_ui else "toggle_heading_lock"})
        elif key in (ord("d"), ord("D")):
            self.send_ctrl({"cmd": "toggle_down_gaze"})
        elif key in (ord("w"), ord("W")):
            self.send_ctrl({"cmd": "save_calibration"})
        elif key in (ord("a"), ord("A")):
            self.send_ctrl({"cmd": "toggle_audio"})
        elif key in (ord("i"), ord("I")):
            self.send_ctrl({"cmd": "toggle_visual"})
        elif key in (ord("u"), ord("U")):
            self.send_ctrl({"cmd": "cycle_cue_mode"})
        elif key in (ord("y"), ord("Y")):
            self.send_ctrl({"cmd": "recalibrate_baseline"})
        elif key in (ord("n"), ord("N")):
            self.send_ctrl({"cmd": "cycle_bpm_preset"})
        elif key in (ord("z"), ord("Z")):
            self.send_ctrl({"cmd": "adjust_volume", "delta": -0.10})
        elif key in (ord("x"), ord("X")):
            self.send_ctrl({"cmd": "adjust_volume", "delta": 0.10})
        return True


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DevViewerNode()
    spin_stop = threading.Event()

    def _spin() -> None:
        # Recepcion de fotogramas en hilo propio: la UI no limita la tasa de llegada
        while rclpy.ok() and not spin_stop.is_set():
            try:
                rclpy.spin_once(node, timeout_sec=0.01)
            except Exception:
                break

    spin_thread = threading.Thread(target=_spin, name="viewer-spin", daemon=True)
    spin_thread.start()
    try:
        while rclpy.ok():
            if not node.poll_ui():
                break
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        spin_stop.set()
        spin_thread.join(timeout=1.0)
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
