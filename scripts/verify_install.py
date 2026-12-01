#!/usr/bin/env python3
"""Comprueba las dependencias e inferencia INT8 sin abrir la webcam."""

import json
from pathlib import Path
import platform

import cv2
from cv_bridge import CvBridge
import numpy as np
import onnxruntime

from anda_ar_perception.segmenter import SegFormerSegmenter


def main():
    model = Path("/workspace/models/segformer-b0-ade20k-int8.onnx")
    frame = np.zeros((480, 640, 3), dtype=np.uint8)
    bridge = CvBridge()
    image = bridge.imgmsg_to_cv2(bridge.cv2_to_imgmsg(frame, "rgb8"), "rgb8")
    np.testing.assert_array_equal(image, frame)
    checks = {}
    for profile, width, height in (
        ("pc", 256, 192), ("pi4", 256, 192), ("quality", 320, 256),
    ):
        segmenter = SegFormerSegmenter(model, width, height, intra_op_threads=2)
        result = segmenter.segment(image)
        if result.mask.shape != frame.shape[:2] or not np.isfinite(result.total_ms):
            raise RuntimeError(f"Inferencia incorrecta con el perfil {profile}")
        checks[profile] = "OK"
    print(json.dumps({
        "architecture": platform.machine(),
        "python": platform.python_version(),
        "opencv": cv2.__version__,
        "numpy": np.__version__,
        "onnxruntime": onnxruntime.__version__,
        "int8": checks,
    }, indent=2))


if __name__ == "__main__":
    main()
