"""Reproducible CLI for the ANDA Multisensor Benchmark offline investigation."""

from __future__ import annotations

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import subprocess
import sys

from research.multisensor_benchmark.loader import DEFAULT_DATASET_ROOT, DEFAULT_RESULTS_ROOT, SESSIONS
from research.multisensor_benchmark.replay_v031 import run_v031_replay_and_render
from research.multisensor_benchmark.report_charts import generate_all_charts
from research.multisensor_benchmark.signal_analysis import run_signal_analysis_all
from research.multisensor_benchmark.stereo_lab import run_stereo_experiments

DEFAULT_SLOWMO_WINDOWS = {
    "P01_B01_Cabeza_Estatica": [("startup_gap", 0.0, 2.5), ("headscan_fov", 9.0, 14.0)],
    "P01_B02_Caminata_Frente": [("turn_realign", 14.5, 19.5)],
    "P01_B03_Caminata_Abajo": [("glasses_adjustment", 5.0, 9.5)],
    "P01_B04_Caminata_Natural": [("pause_headscan_turn", 43.0, 49.0)],
}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="ANDA Multisensor Benchmark offline pipeline")
    parser.add_argument("--dataset-root", type=Path, default=DEFAULT_DATASET_ROOT)
    parser.add_argument("--results-root", type=Path, default=DEFAULT_RESULTS_ROOT)
    parser.add_argument("--replay", action="store_true", help="Run V0.3.1 replay and render realtime + slowmo MP4s")
    parser.add_argument("--no-slowmo", action="store_true", help="Skip slow-motion MP4 rendering")
    parser.add_argument("--signals", action="store_true", help="Run motion-only signal forensics")
    parser.add_argument("--stereo", action="store_true", help="Run grayscale stereo & classical vision benchmarks")
    parser.add_argument("--charts", action="store_true", help="Generate PNG charts from signal & stereo outputs")
    parser.add_argument("--all", action="store_true", help="Run full benchmark pipeline")
    parser.add_argument("--test", action="store_true", help="Run pytest unit tests")
    args = parser.parse_args(argv)

    if not (args.all or args.replay or args.signals or args.stereo or args.charts or args.test):
        parser.print_help()
        return 0

    sig_res = None
    st_res = None

    if args.all or args.replay:
        all_m = {}
        for name in SESSIONS:
            wins = None if args.no_slowmo else DEFAULT_SLOWMO_WINDOWS.get(name)
            m = run_v031_replay_and_render(
                name,
                dataset_root=args.dataset_root,
                results_root=args.results_root,
                render_realtime=True,
                slowmo_windows=wins,
            )
            all_m[name] = asdict(m)
        s_path = args.results_root / "Summary" / "v031_replay_summary.json"
        s_path.parent.mkdir(parents=True, exist_ok=True)
        s_path.write_text(json.dumps(all_m, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    if args.all or args.signals or args.charts:
        sig_res = run_signal_analysis_all(dataset_root=args.dataset_root, results_root=args.results_root)

    if args.all or args.stereo:
        st_res = run_stereo_experiments(dataset_root=args.dataset_root, results_root=args.results_root)

    if args.all or args.charts:
        assert sig_res is not None
        if st_res is None:
            st_file = args.results_root / "Stereo_Experiments" / "stereo_experiments_summary.json"
            if not st_file.is_file():
                st_res = run_stereo_experiments(dataset_root=args.dataset_root, results_root=args.results_root)
            else:
                st_res = json.loads(st_file.read_text(encoding="utf-8"))
        generate_all_charts(sig_res["arrays"], sig_res["reports"], st_res, results_root=args.results_root)

    if args.test:
        repo_root = Path(__file__).resolve().parents[2]
        rc = subprocess.call([
            sys.executable, "-m", "pytest", "-v",
            str(repo_root / "research" / "multisensor_benchmark" / "test_multisensor_benchmark.py"),
        ])
        if rc != 0:
            return rc

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
