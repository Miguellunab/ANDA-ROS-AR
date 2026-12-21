"""Future hardware entry point: reuse Recorder with a dataset inside ANDA."""
import argparse
import os
import sys
from pathlib import Path

ROOT = Path("/Volumes/HumanDev/ANDA")


def main():
    sys.path.insert(0, str(ROOT / "anda-sensor-recorder" / "scripts"))
    import anda_recorder

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--name", required=True)
    parser.add_argument("--duration", type=anda_recorder.positive_float, default=104)
    parser.add_argument("--viewer", action="store_true")
    args = parser.parse_args()
    anda_recorder.DATASET = ROOT / "ANDA-Dataset"
    args.predict_ms = 12.0
    args.calibration = None
    os.environ["TMPDIR"] = str(ROOT / "recorder-runtime")
    return anda_recorder.record_session(args)


if __name__ == "__main__":
    raise SystemExit(main())
