"""Exporta muestras, resúmenes y deltas sin dependencias adicionales."""

import csv
import json


COLUMNS = (
    ("augmented_fps", "FPS aumentado"),
    ("augmented_latency_p95_ms", "Latencia p95 [ms]"),
    ("augmented_missing_pct", "Sin salida asociada [%]"),
    ("inference_p95_ms", "Inferencia p95 [ms]"),
    ("tracker_p95_ms", "Tracking p95 [ms]"),
    ("planner_p95_ms", "Planificador p95 [ms]"),
    ("render_p95_ms", "Render p95 [ms]"),
    ("tracking_lost_pct", "LOST [%]"),
    ("visible_lines_pct", "Con líneas [%]"),
    ("visible_lines_mean", "Líneas visibles (media)"),
    ("visible_toggle_pct", "Aparición/desaparición [%]"),
    ("visible_box_motion_p95_px", "Desplazamiento p95 [px]"),
)


def csv_rows(path, rows):
    fields = list(dict.fromkeys(key for row in rows for key in row))
    with path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=fields)
        writer.writeheader()
        for row in rows:
            writer.writerow({key: json.dumps(value, ensure_ascii=False) if isinstance(value, (dict, list)) else value
                             for key, value in row.items()})


def export_frames(path, rows):
    csv_rows(path, [
        {**{key: value for key, value in row.items() if key not in ("perception", "v02")},
         **{f"{stream}_{key}": value for stream in ("perception", "v02") for key, value in row[stream].items()}}
        for row in rows
    ])


def cell(value):
    if value is None:
        return "—"
    return str(value).replace("|", "\\|").replace("\n", " ")


def markdown_table(headings, data):
    return ["| " + " | ".join(map(cell, row)) + " |"
            for row in (headings, ["---"] * len(headings), *data)]


def export_comparison(output, recording, runs):
    (output / "results.json").write_text(
        json.dumps({"recording": recording, "runs": runs}, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    baseline = next((run for run in runs if not run.get("error")), None)
    summaries = []
    for run in runs:
        summary = {"run": run["label"], "profile": run["profile"], "error": run.get("error"), **run["summary"]}
        if baseline is not None and not run.get("error"):
            for field, _ in COLUMNS:
                value, reference = summary.get(field), baseline["summary"].get(field)
                if value is not None and reference is not None:
                    summary[f"delta_{field}"] = round(value - reference, 3)
        summaries.append(summary)
    csv_rows(output / "summary.csv", summaries)
    lines = [
        "# ANDA Replay Lab", "",
        f"Cadencia de reproducción ×{recording['rate']}.",
        "Los valores de latencia miden publicación de entrada → recepción en el observador.",
        "",
    ]
    lines += markdown_table(["Ejecución", "Perfil", "Estado", *(label for _, label in COLUMNS)], [
        [row["run"], row["profile"], row["error"] or "OK", *(row.get(key) for key, _ in COLUMNS)]
        for row in summaries
    ])
    if baseline is not None:
        lines += ["", f"## Diferencias frente a {cell(baseline['label'])}", "",
                  "Las diferencias entre porcentajes se expresan en puntos porcentuales.", ""]
        lines += markdown_table(["Ejecución", *(label for _, label in COLUMNS)], [
            [row["run"], *(row.get(f"delta_{key}") for key, _ in COLUMNS)]
            for row in summaries if not row["error"]
        ])
    lines += [
        "", "Los estados de tracking, la disponibilidad y el desplazamiento de las líneas describen el comportamiento observado.",
        "El desplazamiento incluye el movimiento real de la cámara y el efecto del recorte. Úsalo en tomas fijas para estudiar el temblor.",
        "La precisión semántica, el anclaje y la seguridad requieren anotaciones o referencias externas.",
    ]
    (output / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def combine(inputs, output):
    documents = [json.loads((folder / "results.json").read_text(encoding="utf-8")) for folder in inputs]
    recording = documents[0]["recording"]
    if any(doc["recording"] != recording for doc in documents[1:]):
        raise ValueError("Los resultados deben corresponder al mismo bag, tópicos y velocidad de reproducción.")
    runs = [
        {**run, "label": f"{folder.resolve().name}/{run['label']}"}
        for folder, doc in zip(inputs, documents)
        for run in doc["runs"]
    ]
    if len({run["label"] for run in runs}) != len(runs):
        raise ValueError("Los directorios de resultados deben tener nombres finales distintos.")
    output.mkdir(parents=True)
    export_comparison(output, recording, runs)
