"""Comparación por caso y control, con denominadores y señales de regresión."""

from collections import defaultdict
import statistics

from replay_lab.report import csv_rows, markdown_table

from optimization_lab.common import write_json

FIELDS = {
    "visible_lines_pct": "Visible [%]", "visible_toggle_pct": "Cambio vis. [%]",
    "tracking_lost_pct": "Lost [%]", "recoveries": "Recup.", "recovery_p95_s": "Recup. p95 [s]",
    "line_drift_m_p95": "Deriva p95 [m]", "floor_iou_pct": "IoU suelo [%]",
    "obstacle_overlay_pct": "Obst. máscara [%]", "occluded_pixel_pct": "Obst. profundidad [%]",
    "negative_line_pct": "Negativos [%]", "augmented_missing_pct": "Sin salida [%]",
    "augmented_fps": "FPS salida", "augmented_latency_p95_ms": "Lat. p95 [ms]",
}
# Diferencias absolutas para abrir revisión. Cada celda se contrasta con su propio baseline.
GUARDS = {"negative_line_pct": 0, "obstacle_overlay_pct": 1, "occluded_pixel_pct": 1,
          "visible_toggle_pct": 3, "tracking_lost_pct": 5, "line_drift_m_p95": 0.10,
          "augmented_missing_pct": 3, "floor_iou_pct": 3, "recovery_p95_s": 0.3}


def report(output, request, runs):
    groups = defaultdict(list)
    for run in runs:
        groups[run["case"], run["control"], run["config"]].append(run)
    rows = []
    comparisons = []
    for (case, control, config), repeats in groups.items():
        merged = {}
        metrics = {key for run in repeats for key in run["metrics"]}
        for field in sorted(metrics):
            values = [run["metrics"].get(field) for run in repeats]
            numeric = [value for value in values if type(value) in (int, float)]
            if numeric:
                merged[field] = round(statistics.median(numeric), 4)
        row = {"case": case, "control": control, "config": config, "repeats": len(repeats), **merged}
        rows.append(row)
    baseline = {(row["case"], row["control"]): row for row in rows if row["config"] == "baseline"}
    for row in rows:
        base = baseline.get((row["case"], row["control"]))
        if not base or row["config"] == "baseline":
            continue
        deltas = {field: round(row[field] - base[field], 4)
                  for field in {*FIELDS, *GUARDS} if field in row and field in base}
        regressions = []
        for field, margin in GUARDS.items():
            if field in deltas and (deltas[field] if field != "floor_iou_pct" else -deltas[field]) > margin:
                regressions.append(field)
        if row.get("negative_line_pct", 0) > 0 and "negative_line_pct" not in regressions:
            regressions.append("negative_line_pct")
        if base.get("visible_lines_pct", 0) >= 5 and row.get("visible_lines_pct", 0) <= base["visible_lines_pct"] - 10:
            regressions.append("visible_lines_pct")
        comparisons.append({"case": row["case"], "control": row["control"], "config": row["config"],
                            "deltas": deltas, "review": regressions,
                            "unmeasured": sorted(GUARDS.keys() - deltas.keys())})
    write_json(output / "summary.json", {"request": request, "runs": runs, "medians": rows,
                                         "comparisons": comparisons})
    csv_rows(output / "summary.csv", rows)
    table = markdown_table(["Caso", "Control", "Configuración", *FIELDS.values()],
                           [[row["case"], row["control"], row["config"], *[row.get(k) for k in FIELDS]]
                            for row in rows])
    flags = [f"- {c['case']} / {c['control']} / {c['config']} · {', '.join(c['review'])}"
             for c in comparisons if c["review"]]
    output.joinpath("report.md").write_text(
        "\n".join(["# ANDA Optimization Lab", "", f"Split **{request['split']}**.", "",
                   *table, "", "## Señales de regresión", "",
                   *(flags or ["Sin alertas en los pares medidos. Consulta los campos sin referencia en el JSON."]),
                   "", "Los valores vacíos indican una métrica sin observaciones. La carga registrada se guarda en "
                   "`host_load.json`. Las tasas de calidad se interpretan con la cobertura de cada caso.", ""]),
        encoding="utf-8",
    )
