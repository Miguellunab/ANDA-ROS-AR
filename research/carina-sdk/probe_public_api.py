#!/usr/bin/env python3
"""Query SDK version, public symbol availability and product capabilities without creating a handle."""

import argparse
import ctypes
import json
import platform
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("libglasses", type=Path)
    args = parser.parse_args()
    sdk = ctypes.CDLL(str(args.libglasses.resolve(strict=True)))
    sdk.GetVersionString.argtypes = ()
    sdk.GetVersionString.restype = ctypes.c_char_p
    get_freq = sdk.xr_device_provider_is_product_support_imu_frequency
    get_freq.argtypes = (ctypes.c_int, ctypes.c_int, ctypes.c_int)
    get_freq.restype = ctypes.c_int
    capabilities = {}
    for pid in (0x1101, 0x1104):
        capabilities[hex(pid)] = {
            mode: {hz: get_freq(pid, mode_id, rate) for rate, hz in enumerate((60, 90, 120, 240, 500, 1000))}
            for mode_id, mode in enumerate(("raw", "pose"))
        }

    public = (
        "register_callbacks_carina", "get_gl_pose_carina", "reset_pose_carina",
        "reset_origin_carina", "set_dof_type_carina", "set_auto_exposure_carina",
        "set_manual_exposure_carina", "get_thread_id", "set_log_hook",
        "get_wear_status", "get_value_max",
    )
    available = {name: hasattr(sdk, "xr_device_provider_" + name) for name in public}
    print(json.dumps({
        "platform": platform.system(),
        "machine": platform.machine(),
        "libglasses": str(args.libglasses),
        "version": sdk.GetVersionString().decode("ascii"),
        "public_symbols": available,
        "reports_imu_frequency_support": capabilities,
    }, indent=2))


if __name__ == "__main__":
    main()
