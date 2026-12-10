"""Laboratorio causal offline para regla de proximidad sobre distribución fija (ANDA V0.3.2)."""

from __future__ import annotations

import argparse
import copy
import json
from pathlib import Path
import sqlite3
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np

from anda_ar_v03.calibration import AndaCalibrationConfig, load_calibration_config
from anda_ar_v03.dev_dashboard import compose_preview_dashboard
from anda_ar_v03.lab_progressive_heading import (
    EXP_PROFILE,
    _VariantMetricsTracker,
    _build_pose_ground_truth,
    _feed_imu_until,
)
from anda_ar_v03.spatial_core import SpatialFloorCore, SpatialStatus
from anda_ar_v03.verify_v032_preview import (
    DEFAULT_DATASET_ROOT,
    STREAM_RGB,
    _load_session_streams,
)

REPO_ROOT = Path(__file__).resolve().parents[3]
NEAR_PROFILE = REPO_ROOT / "config" / "v032" / "near_proximity_exp_profile.yaml"
DEFAULT_NEAR_RESULTS = Path("/Volumes/HumanDev/ANDA/Results/V032-Near-Proximity-Lab")


def _build_before_after_variants() -> List[Tuple[str, str, AndaCalibrationConfig]]:
    c_st_before = load_calibration_config(EXP_PROFILE)
    c_st_before.spatial_dev.heading_mode = "move_aligned"
    c_st_before.spatial_dev.progressive_transition = True
    c_st_before.spatial_dev.near_proximity_enabled = False

    c_st_after = load_calibration_config(NEAR_PROFILE)
    c_st_after.spatial_dev.heading_mode = "move_aligned"
    c_st_after.spatial_dev.progressive_transition = True
    c_st_after.spatial_dev.near_proximity_enabled = True

    c_hy_before = load_calibration_config(EXP_PROFILE)
    c_hy_before.spatial_dev.heading_mode = "hybrid_preview"
    c_hy_before.spatial_dev.progressive_transition = True
    c_hy_before.spatial_dev.near_proximity_enabled = False

    c_hy_after = load_calibration_config(NEAR_PROFILE)
    c_hy_after.spatial_dev.heading_mode = "hybrid_preview"
    c_hy_after.spatial_dev.progressive_transition = True
    c_hy_after.spatial_dev.near_proximity_enabled = True

    return [
        ("01_stable_before", "ESTABLE PROGRESIVO - ANTES", c_st_before),
        ("02_stable_after", "ESTABLE PROGRESIVO - DESPUES", c_st_after),
        ("03_hybrid_before", "HIBRIDO EXP PROGRESIVO - ANTES", c_hy_before),
        ("04_hybrid_after", "HIBRIDO EXP PROGRESIVO - DESPUES", c_hy_after),
    ]


class _ProximityMetricsTracker:
    """Extiende _VariantMetricsTracker con métricas causales de proximidad y área OLED."""

    def __init__(self, variant_id: str, sname: str, pose_gt: List[Tuple[float, np.ndarray]]) -> None:
        self.base = _VariantMetricsTracker(variant_id, sname, pose_gt)
        self.prev_tid: Optional[int] = None
        self.first_d_along: List[float] = []
        self.first_d_euclid: List[float] = []
        self.first_v_norm: List[float] = []
        self.oled_near_bound_m: List[float] = []
        self.wasted_near_m: List[float] = []
        self.realign_d_along: List[float] = []
        self.realign_v_norm: List[float] = []
        self._pending_realign: bool = False

    @property
    def realign_move(self) -> int:
        return self.base.realign_move

    @property
    def realign_gaze(self) -> int:
        return self.base.realign_gaze

    def update(self, core: SpatialFloorCore, sp: SpatialStatus, t_s: float) -> None:
        self.base.update(core, sp, t_s)
        if sp.pose_status != 0 or core.track is None:
            return
        tid = core.track.track_id
        if self.prev_tid is not None and tid != self.prev_tid:
            self._pending_realign = True
        self.prev_tid = tid

        if sp.state_code == "ACTIVE_VISIBLE" and sp.first_visible_dist_m is not None:
            self.first_d_along.append(float(sp.first_visible_dist_m))
            if sp.first_visible_euclid_m is not None:
                self.first_d_euclid.append(float(sp.first_visible_euclid_m))
            if sp.first_visible_oled_v_norm is not None:
                self.first_v_norm.append(float(sp.first_visible_oled_v_norm))
            if sp.oled_near_bound_m is not None:
                self.oled_near_bound_m.append(float(sp.oled_near_bound_m))
            if sp.wasted_near_m is not None:
                self.wasted_near_m.append(float(sp.wasted_near_m))
            if self._pending_realign:
                self.realign_d_along.append(float(sp.first_visible_dist_m))
                if sp.first_visible_oled_v_norm is not None:
                    self.realign_v_norm.append(float(sp.first_visible_oled_v_norm))
                self._pending_realign = False

    def summary(self, core: SpatialFloorCore) -> Dict[str, Any]:
        out = self.base.summary(core)
        spacing = max(0.20, float(core.cfg.step_spacing_m))
        n_vis = max(1, len(self.first_v_norm))
        n_wm = max(1, len(self.wasted_near_m))
        out.update(
            {
                "near_proximity_enabled": bool(core.cfg.near_proximity_enabled),
                "near_min_dist_m": float(core.cfg.near_min_dist_m),
                "near_display_margin_frac": float(core.cfg.near_display_margin_frac),
                "active_visible_samples": len(self.first_d_along),
                "first_dist_along_median_m": round(float(np.median(self.first_d_along)) if self.first_d_along else 0.0, 3),
                "first_dist_along_p75_m": round(float(np.percentile(self.first_d_along, 75)) if self.first_d_along else 0.0, 3),
                "first_dist_along_p90_m": round(float(np.percentile(self.first_d_along, 90)) if self.first_d_along else 0.0, 3),
                "first_dist_along_max_m": round(float(max(self.first_d_along)) if self.first_d_along else 0.0, 3),
                "first_dist_euclid_median_m": round(float(np.median(self.first_d_euclid)) if self.first_d_euclid else 0.0, 3),
                "first_dist_euclid_p75_m": round(float(np.percentile(self.first_d_euclid, 75)) if self.first_d_euclid else 0.0, 3),
                "first_dist_euclid_p90_m": round(float(np.percentile(self.first_d_euclid, 90)) if self.first_d_euclid else 0.0, 3),
                "first_dist_euclid_max_m": round(float(max(self.first_d_euclid)) if self.first_d_euclid else 0.0, 3),
                "oled_bottom_empty_pct_median": round(100.0 * float(np.median(self.first_v_norm)) if self.first_v_norm else 0.0, 1),
                "oled_bottom_empty_pct_p75": round(100.0 * float(np.percentile(self.first_v_norm, 75)) if self.first_v_norm else 0.0, 1),
                "oled_bottom_empty_pct_p90": round(100.0 * float(np.percentile(self.first_v_norm, 90)) if self.first_v_norm else 0.0, 1),
                "oled_bottom_empty_pct_p95": round(100.0 * float(np.percentile(self.first_v_norm, 95)) if self.first_v_norm else 0.0, 1),
                "oled_bottom_empty_pct_max": round(100.0 * float(max(self.first_v_norm)) if self.first_v_norm else 0.0, 1),
                "oled_empty_gt25_pct_ticks": round(100.0 * sum(v > 0.25 for v in self.first_v_norm) / n_vis, 2),
                "oled_empty_gt35_pct_ticks": round(100.0 * sum(v > 0.35 for v in self.first_v_norm) / n_vis, 2),
                "wasted_usable_m_median": round(float(np.median(self.wasted_near_m)) if self.wasted_near_m else 0.0, 3),
                "wasted_usable_m_p90": round(float(np.percentile(self.wasted_near_m, 90)) if self.wasted_near_m else 0.0, 3),
                "wasted_usable_m_max": round(float(max(self.wasted_near_m)) if self.wasted_near_m else 0.0, 3),
                "wasted_gt_spacing_ticks": int(sum(w > spacing for w in self.wasted_near_m)),
                "wasted_gt_spacing_pct": round(100.0 * sum(w > spacing for w in self.wasted_near_m) / n_wm, 2),
                "realign_first_dist_median_m": round(float(np.median(self.realign_d_along)) if self.realign_d_along else 0.0, 3),
                "realign_first_dist_max_m": round(float(max(self.realign_d_along)) if self.realign_d_along else 0.0, 3),
                "realign_oled_empty_pct_median": round(100.0 * float(np.median(self.realign_v_norm)) if self.realign_v_norm else 0.0, 1),
                "realign_oled_empty_pct_max": round(100.0 * float(max(self.realign_v_norm)) if self.realign_v_norm else 0.0, 1),
            }
        )
        return out


def _fmt_prox(sp: SpatialStatus) -> str:
    d_s = f"{sp.first_visible_dist_m:.2f}m" if sp.first_visible_dist_m is not None else "N/A"
    w_pct = f"{sp.wasted_near_oled_pct:.0f}%" if sp.wasted_near_oled_pct is not None else "N/A"
    return f"1a:{d_s} ({w_pct} OLED inf libre)"


def _compose_2x2_frame(
    frames: List[np.ndarray],
    statuses: List[SpatialStatus],
    titles: List[str],
    trackers: List[_ProximityMetricsTracker],
    t_s: float,
) -> np.ndarray:
    """Cuadrícula 2x2 sincronizada 1920x1080: Estable (Antes/Después) arriba, Híbrido Exp (Antes/Después) abajo."""
    total_w, total_h = 1920, 1080
    hdr_h = 60
    cell_w, cell_h = 958, 508
    sep = 4
    sub_h = 32
    img_w, img_h = 896, 476

    canvas = np.zeros((total_h, total_w, 3), dtype=np.uint8)
    canvas[:] = (14, 16, 20)
    canvas[:hdr_h, :] = (20, 24, 30)

    ref_st = statuses[3]
    cv2.putText(
        canvas,
        f"ANDA V0.3.2 | PROXIMIDAD OLED (ANTES vs DESPUES) | t = {t_s:5.2f} s | {ref_st.motion_state:<9s} | Pitch: {ref_st.ypr_deg[1]:+5.1f} deg | v: {ref_st.v_comp_mps:.2f} m/s",
        (16, 24),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.56,
        (240, 246, 252),
        1,
        cv2.LINE_AA,
    )
    sub_txt = (
        f"Estable: {_fmt_prox(statuses[0])} -> {_fmt_prox(statuses[1])}   |   "
        f"Hibrido Exp: {_fmt_prox(statuses[2])} -> {_fmt_prox(statuses[3])}   |   "
        "Oro=OLED(44.5d) Ambar=Lim.Inf Gris=RGB(72d)"
    )
    cv2.putText(canvas, sub_txt, (16, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (175, 210, 235), 1, cv2.LINE_AA)

    panel_colors = [
        (140, 175, 155),
        (75, 240, 130),
        (145, 175, 195),
        (70, 225, 255),
    ]
    positions = [
        (0, hdr_h),
        (cell_w + sep, hdr_h),
        (0, hdr_h + cell_h + sep),
        (cell_w + sep, hdr_h + cell_h + sep),
    ]

    for idx in range(4):
        x0, y0 = positions[idx]
        st = statuses[idx]
        tr = trackers[idx]
        col = panel_colors[idx]
        is_after = idx in (1, 3)

        bg_hdr = (22, 34, 38) if is_after else (20, 24, 30)
        cv2.rectangle(canvas, (x0, y0), (x0 + cell_w, y0 + sub_h), bg_hdr, -1)
        d1_s = f"{st.first_visible_dist_m:.2f}m" if st.first_visible_dist_m is not None else "N/A"
        wp_s = f"{st.wasted_near_oled_pct:.0f}%" if st.wasted_near_oled_pct is not None else "N/A"
        ant_s = f" Ant:{int(round(st.anticipate_progress * 100)):2d}%" if st.heading_mode == "hybrid_preview" else ""
        hdr_txt = (
            f"{titles[idx]} | Pista:{st.track_heading_deg:+6.1f}d | 1a:{d1_s} ({wp_s} inf) | "
            f"Vis:{st.glasses_visible_lines}/{st.world_lines}{ant_s} | {tr.realign_move}/{tr.realign_gaze}"
        )
        cv2.putText(canvas, hdr_txt, (x0 + 10, y0 + 21), cv2.FONT_HERSHEY_SIMPLEX, 0.41, col, 1, cv2.LINE_AA)

        res = cv2.resize(frames[idx], (img_w, img_h), interpolation=cv2.INTER_AREA)
        px = x0 + (cell_w - img_w) // 2
        py = y0 + sub_h
        canvas[py : py + img_h, px : px + img_w] = res
        cv2.rectangle(canvas, (x0 + 1, y0 + 1), (x0 + cell_w - 2, y0 + cell_h - 2), col, 2 if is_after else 1)

    canvas[hdr_h : total_h, cell_w : cell_w + sep] = (55, 65, 78)
    canvas[hdr_h + cell_h : hdr_h + cell_h + sep, 0:total_w] = (55, 65, 78)
    return canvas


def _compose_pair_frame(
    mode_label: str,
    frame_before: np.ndarray,
    frame_after: np.ndarray,
    st_before: SpatialStatus,
    st_after: SpatialStatus,
    tr_before: _ProximityMetricsTracker,
    tr_after: _ProximityMetricsTracker,
    t_s: float,
) -> np.ndarray:
    """Comparación lado a lado 1920x600 (ANTES vs DESPUES) para un modo."""
    total_w, total_h = 1920, 600
    hdr_h = 56
    cell_w, cell_h = 958, 544
    sep = 4
    sub_h = 34
    img_w, img_h = 956, 508

    canvas = np.zeros((total_w if False else total_h, total_w, 3), dtype=np.uint8)
    canvas[:] = (14, 16, 20)
    canvas[:hdr_h, :] = (20, 24, 30)

    cv2.putText(
        canvas,
        f"ANDA V0.3.2 | {mode_label} | ANTES vs DESPUES | t = {t_s:5.2f} s | Pitch: {st_after.ypr_deg[1]:+5.1f} deg | {st_after.motion_state}",
        (16, 23),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.56,
        (240, 246, 252),
        1,
        cv2.LINE_AA,
    )
    cv2.putText(
        canvas,
        f"Antes: {_fmt_prox(st_before)}   ->   Despues: {_fmt_prox(st_after)}   |   Area Proyectable OLED (44.5d) vs Camara RGB (72d)",
        (16, 46),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.44,
        (175, 215, 240),
        1,
        cv2.LINE_AA,
    )

    panels = [
        (0, "ANTES (distribucion original)", frame_before, st_before, tr_before, (150, 180, 195), False),
        (cell_w + sep, "DESPUES (regla de proximidad)", frame_after, st_after, tr_after, (75, 240, 150), True),
    ]
    for x0, lbl, fr, st, tr, col, is_after in panels:
        cv2.rectangle(canvas, (x0, hdr_h), (x0 + cell_w, hdr_h + sub_h), (22, 34, 38) if is_after else (20, 24, 30), -1)
        d1_s = f"{st.first_visible_dist_m:.2f}m" if st.first_visible_dist_m is not None else "N/A"
        wp_s = f"{st.wasted_near_oled_pct:.0f}%" if st.wasted_near_oled_pct is not None else "N/A"
        cv2.putText(
            canvas,
            f"{lbl} | Pista:{st.track_heading_deg:+6.1f}d | 1a:{d1_s} ({wp_s} inf) | Vis:{st.glasses_visible_lines}/{st.world_lines} | Mov/Mir:{tr.realign_move}/{tr.realign_gaze}",
            (x0 + 10, hdr_h + 22),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.42,
            col,
            1,
            cv2.LINE_AA,
        )
        res = cv2.resize(fr, (img_w, img_h), interpolation=cv2.INTER_AREA)
        canvas[hdr_h + sub_h : hdr_h + sub_h + img_h, x0 + 1 : x0 + 1 + img_w] = res
        cv2.rectangle(canvas, (x0 + 1, hdr_h + 1), (x0 + cell_w - 2, hdr_h + cell_h - 2), col, 2 if is_after else 1)

    canvas[hdr_h:total_h, cell_w : cell_w + sep] = (55, 65, 78)
    return canvas


def _write_report(out_dir: Path, b04_rows: List[Dict[str, Any]], b01_rows: List[Dict[str, Any]]) -> None:
    by_id = {r["variant"]: r for r in b04_rows}
    sb, sa = by_id["01_stable_before"], by_id["02_stable_after"]
    hb, ha = by_id["03_hybrid_before"], by_id["04_hybrid_after"]

    lines = [
        "# ANDA V0.3.2 — Regla de Proximidad sobre Distribución Espacial Fija",
        "",
        "**Rama:** `research/near-proximity-lab` (basada en `research/progressive-heading-lab`)",
        "**Worktree:** `/Volumes/HumanDev/ANDA/worktrees/near-proximity-lab`",
        "**Resultados:** `/Volumes/HumanDev/ANDA/Results/V032-Near-Proximity-Lab`",
        "**Perfil experimental:** [`config/v032/near_proximity_exp_profile.yaml`](file:///Volumes/HumanDev/ANDA/worktrees/near-proximity-lab/config/v032/near_proximity_exp_profile.yaml)",
        "",
        "---",
        "",
        "## 1. Diagnóstico de la Causa Raíz",
        "",
        "1. **Salto sistemático de `row 0` en cada pista nueva:** Con `step_spacing_m = 0.42 m` y `start_dist_m = 0.25 m`, las filas fijas se ubican en `(r + 0.5) * 0.42 = 0.21, 0.63, 1.05... m`. Al nacer o realinearse una pista (`s_user = 0`), `0.21 m < 0.25 m` descarta `row 0` y la primera línea aparece siempre a **`0.63 m`**. Con inclinación natural de cabeza (`pitch = 75°..84°`), el límite inferior del OLED (`44.5°` HFOV, distinto del FOV RGB de `72°`) proyecta hasta `-0.32..+0.05 m`, dejando hasta **87–88% del alto inferior del OLED vacío**. Esto causaba el ~88% de los huecos excesivos en B04 (`173/197` ticks en Estable, `297/335` en Híbrido).",
        "2. **Fase fija desalineada del límite inferior proyectable OLED:** Con `pitch ≈ 58°..65°`, la rejilla rígida `0.21, 0.63, 1.05 m` podía quedar justo por debajo del borde inferior OLED (`d_bot = 0.69 m`), perdiendo casi un paso completo hasta `1.05 m`.",
        "3. **Bug de opacidad congelada en `r_idx < first_row`:** Las filas que quedaban detrás de `first_row` antes de completar su `fade_in` dejaban de sumar `dt / line_fade_in_s`, pudiendo quedar congeladas en opacidad baja.",
        "4. **Retardo de ola (`spawn_order`) en filas fuera del OLED:** Las filas por debajo del borde inferior del OLED consumían turnos del escalonamiento `0.05 s` en cambios de rumbo.",
        "",
        "---",
        "",
        "## 2. Solución Implementada (Anclaje Inmutable)",
        "",
        "- **Fase fija por pista (`SpatialTrack.phase_offset_m`):** Al crear o realinear la pista se calcula una única vez la intersección del borde inferior proyectable del OLED (con margen configurable `near_display_margin_frac = 0.05`) sobre la recta del suelo en la dirección de marcha (`display_floor_near_bound_along_track`), fijando `phase_offset_m = max(near_min_dist_m, d_lo) % step_spacing_m`. Durante toda la vida de la pista, la red `s_k = phase_offset_m + r * step_spacing_m` permanece **100% inmóvil en coordenadas mundiales**.",
        "- **Generación cercana sobre la misma red:** `first_row` usa `near_min_dist_m = 0.12 m` cuando `near_proximity_enabled = True`, permitiendo que `row 0` (y filas cercanas que entran al avanzar o inclinar la cabeza) nazcan en la misma distribución fija sin mover jamás las líneas ya existentes ni perseguir el borde de pantalla.",
        "- **Configurable y desactivable:** Controlado por `near_proximity_enabled` (default `False`), `near_min_dist_m` y `near_display_margin_frac` en `SpatialDevConfig` y `SpatialFloorCore.toggle_near_proximity()`.",
        "",
        "---",
        "",
        "## 3. Comparación Sincronizada Antes vs Después (`P01_B04_Caminata_Natural`)",
        "",
        "> **Nota de rigor:** Todas las cifras siguientes son **MEDICIONES REALES** en bucle causal sobre la grabación VITURE `P01_B04_Caminata_Natural` (`59.98 s`, `H = 2.15 m`, `42 cm / 45 cm / 1.5 cm / 14 líneas`, `display HFOV = 44.5°`, `RGB HFOV = 72.0°`). Únicamente la cota teórica de diente de sierra `[0, Δs]` por discretización de líneas ancladas es una **ESTIMACIÓN ANALÍTICA**.",
        "",
        "| Métrica | Estable ANTES | Estable DESPUÉS | Híbrido Exp ANTES | Híbrido Exp DESPUÉS |",
        "| --- | ---: | ---: | ---: | ---: |",
        f"| Deriva espacial mundo (`mm` / `°`) | `{sb['max_world_drift_mm']:.5f} / {sb['max_world_angle_drift_deg']:.5f}` | `{sa['max_world_drift_mm']:.5f} / {sa['max_world_angle_drift_deg']:.5f}` | `{hb['max_world_drift_mm']:.5f} / {hb['max_world_angle_drift_deg']:.5f}` | `{ha['max_world_drift_mm']:.5f} / {ha['max_world_angle_drift_deg']:.5f}` |",
        f"| Wipes abruptos / Jumps (>=2.0) | `{sb['abrupt_wipe_events']} / {sb['visual_jump_events']}` | `{sa['abrupt_wipe_events']} / {sa['visual_jump_events']}` | `{hb['abrupt_wipe_events']} / {hb['visual_jump_events']}` | `{ha['abrupt_wipe_events']} / {ha['visual_jump_events']}` |",
        f"| Realineaciones Mov / Mir (T/F) | `{sb['realign_move']}/{sb['realign_gaze']} ({sb['true_anticipations']}/{sb['false_anticipations']})` | `{sa['realign_move']}/{sa['realign_gaze']} ({sa['true_anticipations']}/{sa['false_anticipations']})` | `{hb['realign_move']}/{hb['realign_gaze']} ({hb['true_anticipations']}/{hb['false_anticipations']})` | `{ha['realign_move']}/{ha['realign_gaze']} ({ha['true_anticipations']}/{ha['false_anticipations']})` |",
        f"| 1ª ref. visible en pista (med / p75 / p90, m) | `{sb['first_dist_along_median_m']:.3f} / {sb['first_dist_along_p75_m']:.3f} / {sb['first_dist_along_p90_m']:.3f}` | **`{sa['first_dist_along_median_m']:.3f} / {sa['first_dist_along_p75_m']:.3f} / {sa['first_dist_along_p90_m']:.3f}`** | `{hb['first_dist_along_median_m']:.3f} / {hb['first_dist_along_p75_m']:.3f} / {hb['first_dist_along_p90_m']:.3f}` | **`{ha['first_dist_along_median_m']:.3f} / {ha['first_dist_along_p75_m']:.3f} / {ha['first_dist_along_p90_m']:.3f}`** |",
        f"| 1ª ref. en realineación (med / máx, m) | `{sb['realign_first_dist_median_m']:.3f} / {sb['realign_first_dist_max_m']:.3f}` | **`{sa['realign_first_dist_median_m']:.3f} / {sa['realign_first_dist_max_m']:.3f}`** | `{hb['realign_first_dist_median_m']:.3f} / {hb['realign_first_dist_max_m']:.3f}` | **`{ha['realign_first_dist_median_m']:.3f} / {ha['realign_first_dist_max_m']:.3f}`** |",
        f"| % altura OLED inf. vacía (med / p90 / p95 / máx) | `{sb['oled_bottom_empty_pct_median']:.1f}% / {sb['oled_bottom_empty_pct_p90']:.1f}% / {sb['oled_bottom_empty_pct_p95']:.1f}% / {sb['oled_bottom_empty_pct_max']:.1f}%` | **`{sa['oled_bottom_empty_pct_median']:.1f}% / {sa['oled_bottom_empty_pct_p90']:.1f}% / {sa['oled_bottom_empty_pct_p95']:.1f}% / {sa['oled_bottom_empty_pct_max']:.1f}%`** | `{hb['oled_bottom_empty_pct_median']:.1f}% / {hb['oled_bottom_empty_pct_p90']:.1f}% / {hb['oled_bottom_empty_pct_p95']:.1f}% / {hb['oled_bottom_empty_pct_max']:.1f}%` | **`{ha['oled_bottom_empty_pct_median']:.1f}% / {ha['oled_bottom_empty_pct_p90']:.1f}% / {ha['oled_bottom_empty_pct_p95']:.1f}% / {ha['oled_bottom_empty_pct_max']:.1f}%`** |",
        f"| Ticks con >35% del OLED inferior vacío | `{sb['oled_empty_gt35_pct_ticks']:.1f}%` | **`{sa['oled_empty_gt35_pct_ticks']:.1f}%`** | `{hb['oled_empty_gt35_pct_ticks']:.1f}%` | **`{ha['oled_empty_gt35_pct_ticks']:.1f}%`** |",
        f"| Espacio útil desaprovechado (med / p90, m) | `{sb['wasted_usable_m_median']:.3f} / {sb['wasted_usable_m_p90']:.3f}` | **`{sa['wasted_usable_m_median']:.3f} / {sa['wasted_usable_m_p90']:.3f}`** | `{hb['wasted_usable_m_median']:.3f} / {hb['wasted_usable_m_p90']:.3f}` | **`{ha['wasted_usable_m_median']:.3f} / {ha['wasted_usable_m_p90']:.3f}`** |",
        f"| Ticks con hueco > separación (`0.42 m`) | `{sb['wasted_gt_spacing_ticks']} ({sb['wasted_gt_spacing_pct']:.1f}%)` | **`{sa['wasted_gt_spacing_ticks']} ({sa['wasted_gt_spacing_pct']:.1f}%)`** | `{hb['wasted_gt_spacing_ticks']} ({hb['wasted_gt_spacing_pct']:.1f}%)` | **`{ha['wasted_gt_spacing_ticks']} ({ha['wasted_gt_spacing_pct']:.1f}%)`** |",
        "",
        "### Regresión Estática (`P01_B01_Cabeza_Estatica`)",
        "",
        "| Variante | Walk % | Drift (mm / °) | Anticipaciones T/F |",
        "| --- | ---: | ---: | --- |",
    ]
    for r in b01_rows:
        lines.append(
            f"| `{r['variant']}` | `{r['walking_pct']:.2f}` | `{r['max_world_drift_mm']:.5f} / {r['max_world_angle_drift_deg']:.5f}` | `{r['true_anticipations']}/{r['false_anticipations']}` |"
        )
    lines.extend(
        [
            "",
            "---",
            "",
            "## 4. Artefactos Generados",
            "",
            "- `P01_B04_compare_before_after_2x2_sync.mp4` (`1920x1080 @ 25 fps`)",
            "- `P01_B04_stable_before_after_sync.mp4` (`1920x600 @ 25 fps`)",
            "- `P01_B04_hybrid_before_after_sync.mp4` (`1920x600 @ 25 fps`)",
            "- `snapshots/`: capturas sincronizadas en `9.25s`, `10.50s`, `16.05s`, `17.25s`, `24.55s`, `51.75s`",
            "- `near_proximity_metrics.json`: métricas completas",
        ]
    )
    (out_dir / "REPORT.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def run_near_proximity_lab(
    dataset_root: Path,
    out_dir: Path,
    generate_videos: bool = True,
) -> Dict[str, Any]:
    variants = _build_before_after_variants()
    out_dir.mkdir(parents=True, exist_ok=True)
    snap_dir = out_dir / "snapshots"

    b01_summaries: List[Dict[str, Any]] = []
    b04_summaries: List[Dict[str, Any]] = []
    b04_video_info: Dict[str, Any] = {}

    # 1. Regresión estática rápida sin vídeo en P01_B01
    b01_db = dataset_root / "P01_B01_Cabeza_Estatica" / "session.sqlite3"
    if b01_db.is_file():
        start_ns, imu_list, pose_list, _ = _load_session_streams(b01_db)
        pose_gt = _build_pose_ground_truth(pose_list, start_ns)
        cores = [
            SpatialFloorCore(copy.deepcopy(cfg), auto_calibrate_on_lock=True, heading_mode=cfg.spatial_dev.heading_mode)
            for _, _, cfg in variants
        ]
        trackers = [_ProximityMetricsTracker(vid, "P01_B01_Cabeza_Estatica", pose_gt) for vid, _, _ in variants]
        imu_idx, prev_acc, prev_imu_ns = 0, None, None
        for hns, res, st_raw, p7 in pose_list:
            t_s = (hns - start_ns) * 1e-9
            status = st_raw if res == 0 else 1
            imu_idx, prev_acc, prev_imu_ns, agg = _feed_imu_until(imu_list, imu_idx, hns, prev_acc, prev_imu_ns)
            if agg is not None:
                for core in cores:
                    core.ingest_imu_agg(*agg, t_s)
            for idx, core in enumerate(cores):
                core.ingest_gl_pose(p7, hns, 1, status, t_s)
                sp = core.step(t_s)
                trackers[idx].update(core, sp, t_s)
        for idx in range(4):
            b01_summaries.append(trackers[idx].summary(cores[idx]))

    # 2. Evaluación y vídeos sincronizados ANTES vs DESPUÉS en P01_B04
    b04_db = dataset_root / "P01_B04_Caminata_Natural" / "session.sqlite3"
    if b04_db.is_file():
        start_ns, imu_list, pose_list, rgb_list = _load_session_streams(b04_db)
        pose_gt = _build_pose_ground_truth(pose_list, start_ns)
        cores = [
            SpatialFloorCore(copy.deepcopy(cfg), auto_calibrate_on_lock=True, heading_mode=cfg.spatial_dev.heading_mode)
            for _, _, cfg in variants
        ]
        trackers = [_ProximityMetricsTracker(vid, "P01_B04_Caminata_Natural", pose_gt) for vid, _, _ in variants]

        snap_targets = [
            (9.25, "snap_01_t09s_hybrid_gaze_near.png"),
            (10.50, "snap_02_t10s_stable_turn_near.png"),
            (16.05, "snap_03_t16s_pause_turn2.png"),
            (17.25, "snap_04_t17s_realign_near.png"),
            (24.55, "snap_05_t24s_moderate_pitch_phase.png"),
            (51.75, "snap_06_t51s_steep_pitch_near.png"),
        ]
        snap_done = [False] * len(snap_targets)

        w_2x2: Optional[cv2.VideoWriter] = None
        w_stable: Optional[cv2.VideoWriter] = None
        w_hybrid: Optional[cv2.VideoWriter] = None
        conn_rgb = sqlite3.connect(f"{b04_db.as_uri()}?mode=ro", uri=True) if generate_videos else None
        if conn_rgb is not None:
            conn_rgb.execute("PRAGMA query_only=ON")

        imu_idx, prev_acc, prev_imu_ns = 0, None, None
        rgb_idx = 0
        n_rgb = len(rgb_list)
        next_video_t = 0.0
        video_dt = 1.0 / 25.0
        frames_written = 0

        try:
            for hns, res, st_raw, p7 in pose_list:
                t_s = (hns - start_ns) * 1e-9
                status = st_raw if res == 0 else 1
                imu_idx, prev_acc, prev_imu_ns, agg = _feed_imu_until(imu_list, imu_idx, hns, prev_acc, prev_imu_ns)
                if agg is not None:
                    for core in cores:
                        core.ingest_imu_agg(*agg, t_s)

                if conn_rgb is not None:
                    while rgb_idx < n_rgb and rgb_list[rgb_idx][0] <= hns:
                        r_ns, r_seq = rgb_list[rgb_idx]
                        row = conn_rgb.execute(
                            "SELECT payload FROM events WHERE stream=? AND sequence=?",
                            (STREAM_RGB, r_seq),
                        ).fetchone()
                        if row is not None and row[0] is not None:
                            bgr = cv2.imdecode(np.frombuffer(row[0], dtype=np.uint8), cv2.IMREAD_COLOR)
                            if bgr is not None:
                                for core in cores:
                                    core.ingest_rgb_frame(bgr, r_ns)
                        rgb_idx += 1

                statuses: List[SpatialStatus] = []
                for idx, core in enumerate(cores):
                    core.ingest_gl_pose(p7, hns, 1, status, t_s)
                    sp = core.step(t_s)
                    statuses.append(sp)
                    trackers[idx].update(core, sp, t_s)

                if generate_videos and t_s >= next_video_t:
                    frames = [
                        compose_preview_dashboard(
                            cores[i],
                            statuses[i],
                            recording=False,
                            selected_param="spacing",
                            highlight_projection_area=True,
                        )
                        for i in range(4)
                    ]
                    frame_2x2 = _compose_2x2_frame(frames, statuses, [t for _, t, _ in variants], trackers, t_s)
                    frame_st = _compose_pair_frame(
                        "ESTABLE PROGRESIVO",
                        frames[0],
                        frames[1],
                        statuses[0],
                        statuses[1],
                        trackers[0],
                        trackers[1],
                        t_s,
                    )
                    frame_hy = _compose_pair_frame(
                        "HIBRIDO EXPERIMENTAL PROGRESIVO",
                        frames[2],
                        frames[3],
                        statuses[2],
                        statuses[3],
                        trackers[2],
                        trackers[3],
                        t_s,
                    )

                    if w_2x2 is None:
                        w_2x2 = cv2.VideoWriter(
                            str(out_dir / "P01_B04_compare_before_after_2x2_sync.mp4"),
                            cv2.VideoWriter_fourcc(*"mp4v"),
                            25.0,
                            (frame_2x2.shape[1], frame_2x2.shape[0]),
                        )
                    if w_stable is None:
                        w_stable = cv2.VideoWriter(
                            str(out_dir / "P01_B04_stable_before_after_sync.mp4"),
                            cv2.VideoWriter_fourcc(*"mp4v"),
                            25.0,
                            (frame_st.shape[1], frame_st.shape[0]),
                        )
                    if w_hybrid is None:
                        w_hybrid = cv2.VideoWriter(
                            str(out_dir / "P01_B04_hybrid_before_after_sync.mp4"),
                            cv2.VideoWriter_fourcc(*"mp4v"),
                            25.0,
                            (frame_hy.shape[1], frame_hy.shape[0]),
                        )

                    w_2x2.write(frame_2x2)
                    w_stable.write(frame_st)
                    w_hybrid.write(frame_hy)

                    for s_i, (s_t, s_fn) in enumerate(snap_targets):
                        if not snap_done[s_i] and t_s >= s_t:
                            snap_dir.mkdir(parents=True, exist_ok=True)
                            cv2.imwrite(str(snap_dir / s_fn), frame_2x2)
                            snap_done[s_i] = True

                    frames_written += 1
                    next_video_t += video_dt
        finally:
            for w in (w_2x2, w_stable, w_hybrid):
                if w is not None:
                    w.release()
            if conn_rgb is not None:
                conn_rgb.close()

        if generate_videos:
            b04_video_info = {
                "session": "P01_B04_Caminata_Natural",
                "fps": 25.0,
                "frames_written": frames_written,
                "duration_s": round(frames_written / 25.0, 2),
                "video_2x2": "P01_B04_compare_before_after_2x2_sync.mp4",
                "video_stable_pair": "P01_B04_stable_before_after_sync.mp4",
                "video_hybrid_pair": "P01_B04_hybrid_before_after_sync.mp4",
                "snapshots": [f"snapshots/{fn}" for _, fn in snap_targets],
            }

        for idx in range(4):
            b04_summaries.append(trackers[idx].summary(cores[idx]))

    out_obj = {
        "measured_real": {
            "b04_before_after": b04_summaries,
            "b01_static_regression": b01_summaries,
            "b04_videos": b04_video_info,
        },
        "analytical_estimates": {
            "sawtooth_discretization_note": (
                "En líneas mundialmente inmóviles con separación Δs=0.42 m, al caminar sobre una línea "
                "el espacio entre el usuario y la siguiente línea sigue un diente de sierra teórico en [0, Δs]. "
                "La regla de proximidad elimina la pérdida sistemática de row 0 y alinea la fase inicial al límite OLED."
            )
        },
    }
    (out_dir / "near_proximity_metrics.json").write_text(
        json.dumps(out_obj, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    if b04_summaries:
        _write_report(out_dir, b04_summaries, b01_summaries)
    return out_obj


def main() -> int:
    parser = argparse.ArgumentParser(description="Laboratorio ANDA V0.3.2 Near Proximity (Antes vs Despues)")
    parser.add_argument("--dataset-root", type=Path, default=DEFAULT_DATASET_ROOT)
    parser.add_argument("--out-dir", type=Path, default=DEFAULT_NEAR_RESULTS)
    parser.add_argument("--no-video", action="store_true")
    args = parser.parse_args()

    res = run_near_proximity_lab(args.dataset_root, args.out_dir, generate_videos=(not args.no_video))
    print("\n=== Resumen B04 (Antes vs Despues) ===")
    print(
        f"{'Variante':<20} | {'Drift(mm)':>9} | {'Wipes':>5} | {'1aMed(m)':>8} | {'1aP90(m)':>8} | {'Realign(m)':>10} | {'OLEDinf(med/p95)':>16} | {'>35%':>5} | {'Mov/Mir(T/F)':>12}"
    )
    print("-" * 120)
    for r in res["measured_real"]["b04_before_after"]:
        print(
            f"{r['variant']:<20} | {r['max_world_drift_mm']:9.5f} | {r['abrupt_wipe_events']:5d} | "
            f"{r['first_dist_along_median_m']:8.3f} | {r['first_dist_along_p90_m']:8.3f} | "
            f"{r['realign_first_dist_median_m']:10.3f} | "
            f"{r['oled_bottom_empty_pct_median']:6.1f}% / {r['oled_bottom_empty_pct_p95']:5.1f}% | "
            f"{r['oled_empty_gt35_pct_ticks']:4.1f}% | "
            f"{r['realign_move']:>2}/{r['realign_gaze']}({r['true_anticipations']}/{r['false_anticipations']})"
        )
    print(f"\nResultados guardados en: {args.out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
