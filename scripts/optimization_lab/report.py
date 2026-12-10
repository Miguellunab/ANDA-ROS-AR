"""Comparación por caso y control, con denominadores y señales de regresión."""

from collections import Counter, defaultdict
import csv
import statistics

from replay_lab.metrics import percentage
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



def paired_frames(output, base, candidate):
    def indexed(run):
        path = output / run["path"] / "diagnostic_frames.csv"
        with path.open(newline="", encoding="utf-8") as file:
            return {int(row["stamp_ns"]): row for row in csv.DictReader(file)}

    totals = Counter()
    baseline = {run["repeat"]: run for run in base}
    for run in candidate:
        if run["repeat"] not in baseline:
            continue
        old = indexed(baseline[run["repeat"]])
        new = indexed(run)
        for stamp in old.keys() & new.keys():
            a, b = old[stamp], new[stamp]
            if a.get("visible") and b.get("visible"):
                totals["visibility_pairs"] += 1
                totals["baseline_visible"] += int(int(a["visible"]) > 0)
                totals["candidate_visible"] += int(int(b["visible"]) > 0)
            if a.get("augmented") == b.get("augmented") == "True":
                totals["augmented_pairs"] += 1
            if int(a.get("depth_checked_pixels") or 0) and int(b.get("depth_checked_pixels") or 0):
                totals["depth_pairs"] += 1
                for prefix, row in (("baseline", a), ("candidate", b)):
                    for field in ("depth_checked_pixels", "occluded_pixels"):
                        totals[f"{prefix}_{field}"] += int(row[field])
            if a.get("semantic_pixels") and b.get("semantic_pixels"):
                totals["semantic_pairs"] += 1
                for prefix, row in (("baseline", a), ("candidate", b)):
                    for field in ("floor_tp", "floor_fp", "floor_fn"):
                        totals[f"{prefix}_{field}"] += int(row[field])
    for prefix in ("baseline", "candidate"):
        tp, fp, fn = (totals[f"{prefix}_{field}"] for field in ("floor_tp", "floor_fp", "floor_fn"))
        yield f"{prefix}_floor_iou_pct", percentage(tp, tp + fp + fn)
        yield f"{prefix}_visible_pct", percentage(totals[f"{prefix}_visible"], totals["visibility_pairs"])
        yield f"{prefix}_depth_checked_pixels", totals[f"{prefix}_depth_checked_pixels"]
        yield f"{prefix}_occluded_pct", percentage(totals[f"{prefix}_occluded_pixels"],
                                                   totals[f"{prefix}_depth_checked_pixels"])
    for key in ("visibility_pairs", "semantic_pairs", "augmented_pairs", "depth_pairs"):
        yield key, totals[key]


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
        peers = groups[row["case"], row["control"], row["config"]]
        references = groups[row["case"], row["control"], "baseline"]
        paired = dict(paired_frames(output, references, peers)) if all("path" in r for r in [*peers, *references]) else {}
        if paired:
            a, b = (paired[f"{prefix}_floor_iou_pct"] for prefix in ("baseline", "candidate"))
            if a is None or b is None:
                deltas.pop("floor_iou_pct", None)
            else:
                deltas["floor_iou_pct"] = round(b - a, 4)
        regressions = []
        for field, margin in GUARDS.items():
            if field in deltas and (deltas[field] if field != "floor_iou_pct" else -deltas[field]) > margin:
                regressions.append(field)
        if row.get("negative_line_pct", 0) > 0 and "negative_line_pct" not in regressions:
            regressions.append("negative_line_pct")
        old_vis = paired.get("baseline_visible_pct", base.get("visible_lines_pct"))
        new_vis = paired.get("candidate_visible_pct", row.get("visible_lines_pct"))
        if old_vis is not None and new_vis is not None and old_vis >= 5 and new_vis <= old_vis - 10:
            regressions.append("visible_lines_pct")
        comparisons.append({"case": row["case"], "control": row["control"], "config": row["config"],
                            "deltas": deltas, "paired": paired, "review": regressions,
                            "unmeasured": sorted(GUARDS.keys() - deltas.keys())})
    controls = []
    for (case, control, config), runs_for_control in groups.items():
        normal = groups.get((case, "normal", config))
        if control != "normal" and normal:
            controls.append({"case": case, "control": control, "config": config,
                             "paired": dict(paired_frames(output, normal, runs_for_control))})
    absolute = [{"case": run["case"], "control": run["control"], "config": run["config"],
                 "repeat": run.get("repeat"), "negative_line_frames": run["metrics"]["negative_line_frames"],
                 "observable_lines": run["metrics"].get("observable_lines")}
                for run in runs if run["metrics"].get("negative_line_frames", 0) > 0]
    write_json(output / "summary.json", {"request": request, "runs": runs, "medians": rows,
                                         "comparisons": comparisons, "control_comparisons": controls,
                                         "absolute_negative_alerts": absolute})
    csv_rows(output / "summary.csv", rows)
    table = markdown_table(["Caso", "Control", "Configuración", *FIELDS.values()],
                           [[row["case"], row["control"], row["config"], *[row.get(k) for k in FIELDS]]
                            for row in rows])
    flags = [f"- {c['case']} / {c['control']} / {c['config']} · {', '.join(c['review'])}"
             for c in comparisons if c["review"]]
    flags += [f"- {a['case']} / {a['config']} / r{a['repeat']} · "
              f"{a['negative_line_frames']}/{a['observable_lines']} fotogramas negativos con líneas"
              for a in absolute]
    checks = []
    if controls:
        checks = ["", "## Pares de control con profundidad válida", "",
                  *markdown_table(["Caso", "Control", "Sellos comunes", "Invasión normal [%]", "Invasión control [%]"],
                                  [[c["case"], c["control"], c["paired"]["depth_pairs"],
                                    c["paired"]["baseline_occluded_pct"], c["paired"]["candidate_occluded_pct"]]
                                   for c in controls])]
    output.joinpath("report.md").write_text(
        "\n".join(["# ANDA Optimization Lab", "", f"Split **{request['split']}**.", "",
                   *table, "", "## Señales de regresión", "",
                   *(flags or ["Sin alertas en los pares medidos. Consulta los campos sin referencia en el JSON."]),
                   *checks, "", "Los valores vacíos indican una métrica sin observaciones. La carga registrada se guarda en "
                   "`host_load.json`. Los deltas de IoU usan solo sellos con máscara en ambos ensayos. "
                   "El JSON contiene sus denominadores y la comparación de visibilidad por fotogramas comunes.", ""]),
        encoding="utf-8",
    )
