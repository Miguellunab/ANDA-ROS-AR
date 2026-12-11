#!/usr/bin/env python3
"""Plot callback counters around a recorded provider restart."""

import argparse
from pathlib import Path

import matplotlib.pyplot as plt

from analyze_recordings import elapsed, rows


def plot(session, axes):
    poses = rows(session / "poses.jsonl")
    restart = next(i for i in range(1, len(poses)) if elapsed(poses[i - 1], poses[i]) >= 2.0)
    prior, origin = poses[restart - 1], poses[restart]
    times, imu, stereo = [], [], []
    last = None
    gaps = []
    for pose in poses:
        t = elapsed(origin, pose)
        if not -4.0 <= t <= 8.1:
            continue
        if last is not None and elapsed(last, pose) >= 0.25:
            gaps.append((elapsed(origin, last), t))
            times.append(float("nan"))
            imu.append(float("nan"))
            stereo.append(float("nan"))
        times.append(t)
        imu.append(pose["imu_count"] - origin["imu_count"])
        stereo.append(pose["stereo_count"] - origin["stereo_count"])
        last = pose
    for axis, values, title, color in zip(
        axes, (imu, stereo), ("Callbacks IMU", "Callbacks estéreo"), ("#126C78", "#A54917"),
    ):
        axis.step(times, values, where="post", color=color, linewidth=1.9)
        for start, stop in gaps:
            axis.axvspan(start, stop, color="#D6DCE4", alpha=0.75)
        axis.axvline(0, color="#4F5760", linestyle="--", linewidth=0.8)
        axis.grid(axis="y", alpha=0.25)
        axis.set_title(title, fontsize=10, loc="left")
        axis.set_xlim(-4, 8)
    axes[0].text((elapsed(origin, prior)) / 2, 0.92, "L2", ha="center",
                 transform=axes[0].get_xaxis_transform(), fontsize=9)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recovered", type=Path)
    parser.add_argument("stalled", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    fig, axes = plt.subplots(2, 2, figsize=(10.5, 5.3), sharex=True, sharey="row", layout="constrained")
    for column, session in enumerate((args.recovered, args.stalled)):
        plot(session, axes[:, column])
        axes[0, column].set_title(
            f"{session.name[-6:]} · {'IMU se recuperó' if column == 0 else 'IMU siguió detenida'}",
            loc="right", fontweight="bold", fontsize=10,
        )
        axes[1, column].set_xlabel("Segundos desde el primer paquete tras L2")
    fig.suptitle("Tras recrear Carina, el estéreo vuelve antes que la IMU",
                 fontweight="bold", fontsize=15)
    fig.supxlabel("Contadores relativos a t = 0 · zonas grises sin paquetes UDP",
                  fontsize=10)
    fig.savefig(args.output, dpi=180)


if __name__ == "__main__":
    main()
