"""Plot detector coverage and CPU timing from the offline lab CSV files."""
import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

METHODS = ("BM", "SGBM", "ORB")
LABELS = ("StereoBM", "StereoSGBM", "ORB")


def rows(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def plots(out):
    samples = rows(out / "mediciones.csv")
    patches = rows(out / "parches-revision.csv")
    plt.rcParams.update({"font.size": 11, "axes.spines.top": False, "axes.spines.right": False,
                         "axes.labelcolor": "#23324a", "axes.titleweight": "bold"})
    fig, (latency, plans) = plt.subplots(1, 2, figsize=(11, 4.3), layout="constrained")
    fig.suptitle("Coste de clasificación y disponibilidad del plano", x=.02, ha="left", fontweight="bold")
    pos = np.arange(3)
    timings = np.array([np.percentile([float(r["cpu_ms"]) for r in samples if r["method"] == m], [50, 95])
                        for m in METHODS])
    latency.barh(pos, timings[:, 1], color="#c6ddf1", label="p95", height=.54)
    latency.barh(pos, timings[:, 0], color="#316b9d", label="Mediana", height=.54)
    latency.set(yticks=pos, yticklabels=LABELS, xlabel="Tiempo de CPU por par (ms)",
                title="Apple M2 • 320 × 240 • OpenCV 1 hilo", xlim=(0, 63))
    latency.invert_yaxis()
    latency.legend(loc="lower right", frameon=False)
    for y, values in zip(pos, timings):
        latency.text(values[1]+.8, y, f"{values[1]:.1f}", va="center", fontsize=10)
    sessions = ("B01", "B02", "B03", "B04")
    indices = np.arange(len(sessions))
    for i, (method, title, color) in enumerate(zip(METHODS, LABELS, ("#316b9d", "#d37232", "#65834c"))):
        fractions = [np.mean([int(r["plane"]) for r in samples if r["session"] == s and r["method"] == method])
                     for s in sessions]
        plans.bar(indices+(i-1)*.23, np.array(fractions)*100, width=.22, color=color, label=title)
    plans.set(xticks=indices, xticklabels=sessions, ylim=(0, 100), ylabel="Pares con plano propuesto (%)",
              title="675 pares • plano propuesto ≠ suelo real")
    plans.legend(loc="upper right", frameon=False)
    for ax in (latency, plans):
        ax.set_axisbelow(True)
        ax.grid(axis="x" if ax is latency else "y", alpha=.23)
    fig.savefig(out / "Grafica-coste-y-planos.png", dpi=160)
    plt.close(fig)

    fig, axes = plt.subplots(1, 2, figsize=(11, 3.9), layout="constrained", sharey=True)
    fig.suptitle("Qué etiquetas recibieron los parches revisados", x=.02, ha="left", fontweight="bold")
    names = (*METHODS, "SGBM+semilla")
    for ax, floor, title in zip(axes, (True, False), ("Baldosa visible", "Pared, muebles y otros objetos")):
        populations = [[r for r in patches if r["method"] == method and (r["region"] == "baldosa") == floor]
                       for method in names]
        totals = np.array([[sum(int(r[col]) for r in subset) for col in ("unknown_px", "floor_px", "obstacle_px")]
                           for subset in populations], dtype=float)
        fractions = 100*totals / totals.sum(axis=1, keepdims=True)
        left = np.zeros(4)
        for values, color, label in zip(fractions.T, ("#b8b8b8", "#27986a", "#e57c3c"),
                                        ("Desconocido", "Compatible con suelo", "Candidato a obstáculo")):
            ax.barh(range(4), values, left=left, height=.55, color=color, label=label)
            left += values
        for i, subset in enumerate(populations):
            ax.text(103, i, f"{len(subset)} parches", va="center", fontsize=9)
        ax.set(xlim=(0, 126), xticks=(0, 25, 50, 75, 100), xlabel="Área de los parches (%)", title=title)
    axes[0].set(yticks=range(4), yticklabels=(*LABELS, "SGBM + semilla manual"))
    axes[0].invert_yaxis()
    fig.legend(*axes[1].get_legend_handles_labels(), loc="outside lower center", ncol=3, frameon=False)
    fig.savefig(out / "Grafica-parches.png", dpi=160)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    plots(parser.parse_args().out)
