#!/usr/bin/env python3
"""Ajusta una proyección experimental por ojo con correspondencias 3D → pantalla."""

import argparse
import json
from pathlib import Path

import numpy as np

from spatial import vector


def normalize(points):
    center = points.mean(axis=0)
    dimensions = points.shape[1]
    spread = np.linalg.norm(points - center, axis=1).mean()
    if spread < 1e-9:
        raise ValueError("Muestras sin dispersión.")
    scale = np.sqrt(dimensions) / spread
    transform = np.eye(dimensions + 1)
    transform[:-1, :-1] *= scale
    transform[:-1, -1] = -center * scale
    return (points - center) * scale, transform


def fit(samples, viewport):
    world = np.array([vector(sample["point_glasses_m"], 3) for sample in samples])
    image = np.array([vector(sample["uv"], 2) for sample in samples])
    if len(world) < 8 or np.any((image < 0) | (image > 1)):
        raise ValueError("Usa al menos ocho correspondencias visibles dentro de la pantalla.")
    points, transform3 = normalize(world)
    uv, transform2 = normalize(image)
    equations = []
    for point, (u, v) in zip(points, uv):
        p = np.append(point, 1)
        zeros = np.zeros(4)
        equations.extend([np.r_[p, zeros, -u * p], np.r_[zeros, p, -v * p]])
    _, values, basis = np.linalg.svd(equations, full_matrices=False)
    if values[-2] <= 1e-3 * values[0]:
        raise ValueError("Geometría insuficiente. Distribuye las muestras en tres dimensiones.")
    matrix = np.linalg.solve(transform2, basis[-1].reshape(3, 4)) @ transform3
    homogeneous = np.column_stack((world, np.ones(len(world))))
    depth = homogeneous @ matrix[2]
    factor = np.linalg.norm(matrix[2, :3])
    if factor < 1e-9:
        raise ValueError("No se pudo obtener una profundidad métrica.")
    matrix *= (1 if np.median(depth) > 0 else -1) / factor
    projected = homogeneous @ matrix.T
    if np.any(projected[:, 2] <= 0.05) or matrix[2, 0] <= 0:
        raise ValueError("El ajuste debe mirar hacia +X y tener las muestras delante de cada ojo.")
    errors = np.linalg.norm((projected[:, :2] / projected[:, 2:] - image) * viewport, axis=1)
    return {"viewport_px": viewport, "matrix": matrix.tolist(), "samples": len(world),
            "fit_rms_px": float(np.sqrt(np.mean(errors ** 2))), "fit_max_px": float(errors.max())}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("observations", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    try:
        data = json.loads(args.observations.read_text())
        if set(data) not in ({"mono"}, {"left", "right"}):
            raise ValueError("Indica mono o el par left/right.")
        result = {"schema": 1, "method": "experimental-dlt", "eyes": {}}
        for name, entry in data.items():
            viewport = tuple(entry["viewport_px"])
            if len(viewport) != 2 or any(type(v) is not int or v < 1 for v in viewport):
                raise ValueError("viewport_px requiere dos dimensiones positivas en píxeles.")
            eye = fit(entry["samples"], viewport)
            result["eyes"][name] = eye
            print(f"{name}: {eye['fit_rms_px']:.2f} px RMS en las muestras del ajuste")
        with args.out.open("x") as stream:
            json.dump(result, stream, indent=2, allow_nan=False)
            stream.write("\n")
    except (OSError, ValueError, TypeError, KeyError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
