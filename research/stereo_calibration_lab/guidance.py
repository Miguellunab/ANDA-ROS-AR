"""Visual calibration guidance, directional overlays, and display-only contrast enhancement."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Mapping

import cv2 as cv
import numpy as np

from .acquisition import COLUMNS, NAMES, ROWS, ScreenResult
from .calibrate import MIN_HELD_OUT, MIN_TRAIN

_CLAHE = cv.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))

# (label, l0_cell, r0_cell, l0_norm, r0_norm)
STEREO_ZONES = (
    ("centro", (2, 1), (1, 1), (0.55, 0.50), (0.45, 0.50)),
    ("borde derecho (refuerza R0)", (3, 1), (2, 1), (0.82, 0.50), (0.72, 0.50)),
    ("borde inferior derecho (refuerza R0)", (3, 2), (2, 2), (0.82, 0.78), (0.72, 0.78)),
    ("lado izquierdo", (1, 1), (0, 1), (0.32, 0.50), (0.20, 0.50)),
    ("zona superior", (2, 0), (1, 0), (0.55, 0.22), (0.45, 0.22)),
    ("borde inferior", (1, 2), (1, 2), (0.45, 0.78), (0.35, 0.78)),
    ("esquina superior derecha", (3, 0), (2, 0), (0.80, 0.22), (0.70, 0.22)),
    ("esquina inferior izquierda", (0, 2), (0, 2), (0.22, 0.78), (0.15, 0.78)),
)

SINGLE_ZONES = (
    ("centro", (1, 1), (0.42, 0.50)),
    ("borde derecho", (3, 1), (0.84, 0.50)),
    ("borde inferior derecho", (3, 2), (0.84, 0.80)),
    ("borde izquierdo", (0, 1), (0.16, 0.50)),
    ("borde superior", (2, 0), (0.58, 0.20)),
    ("borde inferior", (1, 2), (0.38, 0.80)),
    ("esquina superior izquierda", (0, 0), (0.16, 0.20)),
)


@dataclass(frozen=True)
class Goal:
    kind: str
    title: str
    detail: str
    target_cells: dict[str, tuple[int, int]] = field(default_factory=dict)
    target_norm: dict[str, tuple[float, float]] = field(default_factory=dict)
    scale_hint: str | None = None
    tilt_hint: str | None = None
    focus_cameras: tuple[str, ...] = ()


def enhance_preview_gray(gray: np.ndarray) -> np.ndarray:
    """Apply display-only mild CLAHE to a grayscale frame; never use on detection/storage."""
    return _CLAHE.apply(gray)


def _missing_cameras_for_zone(
    stereo_masks: Mapping[str, np.ndarray],
    l_cell: tuple[int, int],
    r_cell: tuple[int, int],
) -> tuple[str, ...]:
    missing = []
    if not bool(stereo_masks["left0"][l_cell[1], l_cell[0]]):
        missing.append("left0")
    if not bool(stereo_masks["right0"][r_cell[1], r_cell[0]]):
        missing.append("right0")
    return tuple(missing)


def next_goal(
    mode: str,
    acquisition,
    prior_info: Mapping[str, dict] | None = None,
    live_screens: Mapping[str, ScreenResult] | None = None,
) -> Goal:
    """Choose the clearest next physical action for the operator."""
    prior_info = prior_info or {}
    prior_coverage = {
        cam: np.asarray(entry["coverage_mask"], dtype=bool)
        for cam, entry in prior_info.items()
        if "coverage_mask" in entry
    }

    if acquisition is None:
        if mode in ("stereo", "stereo_rgb"):
            return Goal(
                kind="zone",
                title="Abre las cámaras y centra el tablero frente a ambas lentes (~40 cm)",
                detail="Apunta las gafas hacia el patrón ChArUco con luz pareja y sin reflejos.",
                target_cells={"left0": (2, 1), "right0": (1, 1)},
                target_norm={"left0": (0.55, 0.50), "right0": (0.45, 0.50)},
                focus_cameras=("left0", "right0"),
            )
        return Goal(
            kind="zone",
            title="Abre las cámaras y muestra el tablero al centro",
            detail="Mantén el patrón quieto hasta completar la captura automática.",
            focus_cameras=(mode,) if mode in ("rgb", "left0", "right0") else ("left0", "right0", "rgb"),
        )

    totals, maps, _, _, ready = acquisition.progress(mode, prior_coverage=prior_coverage)

    if mode in ("rgb", "left0", "right0"):
        cam = mode
        mask = maps[cam]
        for label, cell, norm in SINGLE_ZONES:
            if not bool(mask[cell[1], cell[0]]):
                return Goal(
                    kind="zone",
                    title=f"{NAMES[cam]} · coloca el tablero en la zona cian ({label})",
                    detail="Cubre los bordes para modelar bien la distorsión angular.",
                    target_cells={cam: cell},
                    target_norm={cam: norm},
                    focus_cameras=(cam,),
                )
        train_n, tune_n, test_n = totals[cam]
        if not ready:
            return Goal(
                kind="roll",
                title=f"{NAMES[cam]} · cambia distancia o inclina el tablero (~25°)",
                detail=f"Poses actuales: {train_n} ajuste / {tune_n} modelos / {test_n} validación.",
                tilt_hint="left_right",
                focus_cameras=(cam,),
            )
        return Goal(
            kind="ready",
            title=f"{NAMES[cam]} lista · puedes pulsar «Calibrar»",
            detail=f"{train_n} poses de ajuste / {tune_n} modelos / {test_n} validación.",
            focus_cameras=(cam,),
        )

    # Stereo / stereo_rgb / rig modes
    stereo_masks, stereo_spans, stereo_spreads, pair_records = acquisition.stereo_stats()
    pair_train, _, pair_test = totals[("left0", "right0")]

    if live_screens and not ready:
        l_res = live_screens.get("left0")
        r_res = live_screens.get("right0")
        l_seen = l_res is not None and l_res.view is not None
        r_seen = r_res is not None and r_res.view is not None
        if l_seen and not r_seen:
            return Goal(
                kind="stereo_align",
                title="Solo visible en L0 · muévelo hacia la derecha en la imagen (→) para entrar en R0",
                detail=f"L0 ve {len(l_res.view.ids)} esquinas, pero R0 aún no ve el patrón.",
                target_cells={"left0": (2, 1), "right0": (1, 1)},
                target_norm={"left0": (0.65, 0.50), "right0": (0.35, 0.50)},
                focus_cameras=("left0", "right0"),
            )
        if r_seen and not l_seen:
            return Goal(
                kind="stereo_align",
                title="Solo visible en R0 · muévelo hacia la izquierda en la imagen (←) para entrar en L0",
                detail=f"R0 ve {len(r_res.view.ids)} esquinas, pero L0 aún no ve el patrón.",
                target_cells={"right0": (1, 1), "left0": (2, 1)},
                target_norm={"right0": (0.35, 0.50), "left0": (0.65, 0.50)},
                focus_cameras=("left0", "right0"),
            )

    if len(pair_records) == 0:
        return Goal(
            kind="zone",
            title="Centra el tablero (~40 cm) en la zona cian visible en L0 y R0",
            detail=f"Pares comunes L0–R0: {pair_train}/{MIN_TRAIN} ajuste · {pair_test}/{MIN_HELD_OUT} validación.",
            target_cells={"left0": (2, 1), "right0": (1, 1)},
            target_norm={"left0": (0.55, 0.50), "right0": (0.45, 0.50)},
            focus_cameras=("left0", "right0"),
        )

    # Check if R0 needs edge reinforcement from prior calibration.
    r0_prior = prior_info.get("right0", {})
    r0_weak = r0_prior.get("weak_edges", [])

    # Check spatial zones until stereo coverage and span thresholds are met.
    need_zones = (
        stereo_masks["left0"].sum() < 6
        or stereo_masks["right0"].sum() < 6
        or min(stereo_spans["left0"]) < 0.55
        or min(stereo_spans["right0"]) < 0.55
    )
    if need_zones:
        for label, l_cell, r_cell, l_norm, r_norm in STEREO_ZONES:
            missing_cams = _missing_cameras_for_zone(stereo_masks, l_cell, r_cell)
            if missing_cams:
                cam_list = " y ".join(NAMES[c] for c in missing_cams)
                extra = " · incluye borde pendiente de R0" if ("derecho" in label and r0_weak) else ""
                return Goal(
                    kind="edge_r0" if "R0" in label else "zone",
                    title=f"Lleva el tablero a la zona cian: {label}",
                    detail=f"Falta cobertura en {cam_list}{extra}. Pares L0–R0: {pair_train} ajuste / {pair_test} valid.",
                    target_cells={"left0": l_cell, "right0": r_cell},
                    target_norm={"left0": l_norm, "right0": r_norm},
                    focus_cameras=missing_cams,
                )

    # Check scale diversity (near / far).
    if stereo_spreads["left0"][2] < 0.22 or stereo_spreads["right0"][2] < 0.22:
        scales = [float(r["views"]["left0"]["descriptor"][2]) for r in pair_records]
        if max(scales) - float(np.median(scales)) < 0.12 or max(scales) < -1.0:
            return Goal(
                kind="near",
                title="Acerca el tablero (~28–35 cm) manteniéndolo visible en L0 y R0",
                detail="Se necesita variación de distancia cercana para fijar la escala estéreo.",
                target_cells={"left0": (2, 1), "right0": (1, 1)},
                target_norm={"left0": (0.55, 0.50), "right0": (0.45, 0.50)},
                scale_hint="near",
                focus_cameras=("left0", "right0"),
            )
        return Goal(
            kind="far",
            title="Aleja el tablero (~55–75 cm) manteniéndolo visible en L0 y R0",
            detail="Se necesita variación de distancia lejana para fijar la escala estéreo.",
            target_cells={"left0": (2, 1), "right0": (1, 1)},
            target_norm={"left0": (0.55, 0.50), "right0": (0.45, 0.50)},
            scale_hint="far",
            focus_cameras=("left0", "right0"),
        )

    # Check tilt diversity (yaw / pitch).
    if stereo_spreads["left0"][4] < 0.085 or stereo_spreads["right0"][4] < 0.085:
        return Goal(
            kind="tilt_x",
            title="Inclina el tablero hacia la izquierda o derecha (~25°) en L0 y R0",
            detail="Falta perspectiva horizontal para desacoplar distancia focal y pose.",
            tilt_hint="left_right",
            focus_cameras=("left0", "right0"),
        )
    if stereo_spreads["left0"][5] < 0.085 or stereo_spreads["right0"][5] < 0.085:
        return Goal(
            kind="tilt_y",
            title="Inclina el tablero hacia arriba o abajo (~25°) en L0 y R0",
            detail="Falta perspectiva vertical para fijar la inclinación entre cámaras.",
            tilt_hint="up_down",
            focus_cameras=("left0", "right0"),
        )

    # Encourage reinforcing R0 missing right/bottom edge before finishing if not yet covered.
    if r0_weak:
        for edge, r_cell, l_cell, l_norm, r_norm in (
            ("derecho", (3, 1), (3, 1), (0.85, 0.50), (0.82, 0.50)),
            ("inferior", (2, 2), (2, 2), (0.65, 0.80), (0.65, 0.80)),
        ):
            if edge in r0_weak and not bool(maps["right0"][r_cell[1], r_cell[0]]):
                return Goal(
                    kind="edge_r0",
                    title=f"Refuerzo R0: lleva el tablero al borde {edge} de R0",
                    detail="Cubre una zona que faltó en la calibración previa de R0 (también sirve como pose estéreo).",
                    target_cells={"right0": r_cell, "left0": l_cell},
                    target_norm={"right0": r_norm, "left0": l_norm},
                    focus_cameras=("right0",),
                )

    if not ready:
        missing_train = max(0, MIN_TRAIN - pair_train)
        missing_test = max(0, MIN_HELD_OUT - pair_test)
        return Goal(
            kind="roll",
            title="Añade poses estéreo variadas (cambia posición, distancia o giro ~20°)",
            detail=f"Faltan {missing_train} de ajuste y {missing_test} de validación en L0–R0.",
            tilt_hint="roll",
            focus_cameras=("left0", "right0"),
        )

    if mode == "stereo_rgb":
        rgb_train, _, rgb_test = totals[("left0", "rgb")]
        if rgb_train < MIN_TRAIN or rgb_test < MIN_HELD_OUT:
            return Goal(
                kind="rgb_triple",
                title="L0–R0 listo · Opcional RGB: sube el tablero (~55 cm) arriba en L0/R0 (abajo en RGB)",
                detail=(
                    f"Triples con RGB: {rgb_train}/{MIN_TRAIN} ajuste · {rgb_test}/{MIN_HELD_OUT} valid. "
                    "Ya puedes calibrar estéreo cuando quieras."
                ),
                target_cells={"left0": (2, 0), "right0": (1, 0), "rgb": (2, 2)},
                target_norm={"left0": (0.55, 0.22), "right0": (0.45, 0.22), "rgb": (0.50, 0.78)},
                focus_cameras=("left0", "right0", "rgb"),
            )

    return Goal(
        kind="ready",
        title="Cobertura completa · pulsa «Calibrar estéreo» para calcular y rectificar",
        detail=f"Pares L0–R0: {pair_train} ajuste / {pair_test} validación.",
        focus_cameras=("left0", "right0"),
    )


def _draw_badge(img, text, pos, bg_color, fg_color=(245, 250, 250), scale=0.48):
    font = cv.FONT_HERSHEY_SIMPLEX
    (tw, th), baseline = cv.getTextSize(text, font, scale, 1)
    x, y = pos
    x1 = min(img.shape[1] - 4, x + tw + 14)
    y1 = min(img.shape[0] - 4, y + th + baseline + 10)
    overlay = img.copy()
    cv.rectangle(overlay, (x, y), (x1, y1), bg_color, -1)
    cv.addWeighted(overlay, 0.78, img, 0.22, 0, img)
    cv.putText(img, text, (x + 7, y + th + 5), font, scale, fg_color, 1, cv.LINE_AA)


def render_overlay(
    image: np.ndarray,
    name: str,
    screen: ScreenResult | None,
    goal: Goal,
    session_mask: np.ndarray | None,
    prior_mask: np.ndarray | None = None,
    *,
    enhance_display: bool = False,
    stereo_state: tuple[bool, int, bool] | None = None,
    flash: tuple[str, str] | None = None,
    preview_width: int = 640,
) -> np.ndarray:
    """Render visual guidance overlays onto a display copy without mutating the input image."""
    h, w = image.shape[:2]
    target_w = min(preview_width, w)
    target_h = max(1, round(h * target_w / w))
    if image.ndim == 2:
        disp_gray = enhance_preview_gray(image) if enhance_display else image.copy()
        if w > target_w:
            disp_gray = cv.resize(disp_gray, (target_w, target_h), interpolation=cv.INTER_AREA)
        canvas = cv.cvtColor(disp_gray, cv.COLOR_GRAY2BGR)
    else:
        canvas = cv.resize(image, (target_w, target_h), interpolation=cv.INTER_AREA) if w > target_w else image.copy()

    ch, cw = canvas.shape[:2]
    cell_w = cw / COLUMNS
    cell_h = ch / ROWS

    # Subtle 4x3 coverage grid & covered cell markers.
    grid_overlay = canvas.copy()
    for r in range(1, ROWS):
        y = int(round(r * cell_h))
        cv.line(grid_overlay, (0, y), (cw, y), (110, 130, 130), 1)
    for c in range(1, COLUMNS):
        x = int(round(c * cell_w))
        cv.line(grid_overlay, (x, 0), (x, ch), (110, 130, 130), 1)
    cv.addWeighted(grid_overlay, 0.35, canvas, 0.65, 0, canvas)

    for r in range(ROWS):
        for c in range(COLUMNS):
            x0, y0 = int(round(c * cell_w)), int(round(r * cell_h))
            covered_new = session_mask is not None and bool(session_mask[r, c])
            covered_old = prior_mask is not None and bool(prior_mask[r, c])
            if covered_new:
                cv.rectangle(canvas, (x0 + 4, y0 + 4), (x0 + 14, y0 + 14), (80, 235, 130), -1)
            elif covered_old:
                cv.rectangle(canvas, (x0 + 4, y0 + 4), (x0 + 14, y0 + 14), (175, 165, 65), -1)

    # Target zone highlight.
    target_cell = goal.target_cells.get(name)
    centroid = screen.metrics.get("centroid_norm") if screen else None
    inside_target = False
    if target_cell is not None:
        tc, tr = target_cell
        if centroid is not None:
            inside_target = (tc / COLUMNS <= centroid[0] <= (tc + 1) / COLUMNS) and (
                tr / ROWS <= centroid[1] <= (tr + 1) / ROWS
            )
        tx0, ty0 = int(round(tc * cell_w)) + 3, int(round(tr * cell_h)) + 3
        tx1, ty1 = int(round((tc + 1) * cell_w)) - 3, int(round((tr + 1) * cell_h)) - 3
        zone_color = (90, 245, 130) if inside_target else (245, 220, 40)
        tint = canvas.copy()
        cv.rectangle(tint, (tx0, ty0), (tx1, ty1), zone_color, -1)
        cv.addWeighted(tint, 0.14 if inside_target else 0.18, canvas, 0.86 if inside_target else 0.82, 0, canvas)
        cv.rectangle(canvas, (tx0, ty0), (tx1, ty1), zone_color, 2, cv.LINE_AA)
        label = "EN ZONA" if inside_target else "OBJETIVO"
        if goal.scale_hint == "near":
            label = "ACERCA"
        elif goal.scale_hint == "far":
            label = "ALEJA"
        cv.putText(canvas, label, (tx0 + 6, ty0 + 20), cv.FONT_HERSHEY_SIMPLEX, 0.50, zone_color, 2, cv.LINE_AA)

    # Tilt or scale graphic cues when target_cell isn't the primary cue.
    if goal.tilt_hint in ("left_right", "up_down", "roll") and name in goal.focus_cameras:
        cx, cy = cw // 2, ch // 2
        if goal.tilt_hint == "left_right":
            pts = np.array([[cx - 48, cy - 36], [cx + 48, cy - 52], [cx + 48, cy + 52], [cx - 48, cy + 36]])
        elif goal.tilt_hint == "up_down":
            pts = np.array([[cx - 52, cy - 42], [cx + 52, cy - 42], [cx + 36, cy + 42], [cx - 36, cy + 42]])
        else:
            pts = np.array([[cx - 34, cy - 54], [cx + 50, cy - 34], [cx + 34, cy + 54], [cx - 50, cy + 34]])
        cv.polylines(canvas, [pts], True, (245, 220, 40), 2, cv.LINE_AA)

    # Detected board corners, hull, directional arrow, and hold progress.
    if screen is not None and screen.view is not None:
        scale_xy = np.asarray((cw / w, ch / h), dtype=np.float32)
        pts_disp = (screen.view.xy + 0.5) * scale_xy
        hull = cv.convexHull(pts_disp.astype(np.float32)).astype(np.int32)
        if screen.code == "stable":
            corner_color = (90, 250, 140)
        elif screen.code == "holding":
            corner_color = (255, 225, 60)
        elif screen.code in ("glare", "too_dark", "blur", "moved", "too_small", "parity"):
            corner_color = (60, 165, 255)
        else:
            corner_color = (83, 253, 151)
        cv.polylines(canvas, [hull], True, corner_color, 2, cv.LINE_AA)
        for x, y in pts_disp:
            cv.circle(canvas, (int(x), int(y)), 3, corner_color, -1, cv.LINE_AA)

        target_pt = goal.target_norm.get(name)
        if target_pt is not None and centroid is not None:
            dist = float(np.hypot(target_pt[0] - centroid[0], target_pt[1] - centroid[1]))
            if dist > 0.11:
                p0 = (int(round(centroid[0] * cw)), int(round(centroid[1] * ch)))
                p1 = (int(round(target_pt[0] * cw)), int(round(target_pt[1] * ch)))
                cv.arrowedLine(canvas, p0, p1, (20, 30, 35), 5, cv.LINE_AA, tipLength=0.25)
                cv.arrowedLine(canvas, p0, p1, (245, 225, 45), 2, cv.LINE_AA, tipLength=0.25)

        if screen.code == "holding" and screen.hold_frac > 0:
            bar_w = min(180, cw - 40)
            bx0 = max(12, min(cw - bar_w - 12, int(round(centroid[0] * cw)) - bar_w // 2)) if centroid else (cw - bar_w) // 2
            by0 = min(ch - 28, int(round(pts_disp[:, 1].max())) + 10)
            cv.rectangle(canvas, (bx0, by0), (bx0 + bar_w, by0 + 12), (24, 38, 42), -1)
            fill_w = max(2, int(round(bar_w * screen.hold_frac)))
            cv.rectangle(canvas, (bx0 + 1, by0 + 1), (bx0 + fill_w - 1, by0 + 11), (85, 240, 145), -1)
            cv.rectangle(canvas, (bx0, by0), (bx0 + bar_w, by0 + 12), (210, 235, 235), 1)

    # Top-left status pill & stereo lock badge.
    if stereo_state is not None and name in ("left0", "right0"):
        stereo_ok, common_n, rgb_ok = stereo_state
        if stereo_ok:
            badge = f"L0+R0+RGB OK ({common_n} esq.)" if rgb_ok else f"L0+R0 OK ({common_n} esq.)"
            _draw_badge(canvas, badge, (8, 8), (24, 115, 65))
        elif screen and screen.view is not None:
            _draw_badge(canvas, f"{NAMES[name]}: {len(screen.view.ids)} esq. · falta par ({common_n}/8)", (8, 8), (35, 95, 165))
        elif screen:
            _draw_badge(canvas, screen.hint, (8, 8), (45, 58, 62))
    elif screen is not None:
        bg = (24, 115, 65) if screen.code == "stable" else (35, 95, 165) if screen.code in ("glare", "too_dark", "blur", "moved") else (45, 58, 62)
        _draw_badge(canvas, screen.hint, (8, 8), bg)

    # Capture accepted / rejected flash border & message.
    if flash is not None:
        kind, text = flash
        border_color = (75, 235, 120) if kind == "accepted" else (55, 125, 245)
        bg = (20, 110, 55) if kind == "accepted" else (35, 70, 175)
        cv.rectangle(canvas, (2, 2), (cw - 3, ch - 3), border_color, 4)
        _draw_badge(canvas, text[:64], (8, max(8, ch - 34)), bg, scale=0.45)

    return canvas
