"""Lightweight PIL + NumPy chart engine for ANDA multisensor benchmark plots."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np
from PIL import Image, ImageDraw, ImageFont

FONT_SANS_CANDIDATES = (
    "/System/Library/Fonts/Helvetica.ttc",
    "/System/Library/Fonts/Supplemental/Arial.ttf",
)
FONT_MONO_CANDIDATES = (
    "/System/Library/Fonts/Menlo.ttc",
    "/System/Library/Fonts/Courier.ttc",
)

PALETTE = {
    "blue": (37, 99, 235),
    "cyan": (8, 145, 178),
    "green": (22, 163, 74),
    "amber": (217, 119, 6),
    "red": (220, 38, 38),
    "purple": (124, 58, 237),
    "slate": (71, 85, 105),
    "dark": (15, 23, 42),
    "pink": (219, 39, 119),
    "teal": (13, 148, 136),
}


def get_font(size: int, mono: bool = False) -> ImageFont.ImageFont:
    cands = FONT_MONO_CANDIDATES if mono else FONT_SANS_CANDIDATES
    for path in cands:
        if Path(path).is_file():
            try:
                return ImageFont.truetype(path, size=size)
            except Exception:
                pass
    return ImageFont.load_default()


def _nice_ticks(vmin: float, vmax: float, target: int = 5) -> List[float]:
    if not math.isfinite(vmin) or not math.isfinite(vmax):
        return [0.0, 1.0]
    if vmax <= vmin:
        return [vmin]
    span = vmax - vmin
    raw_step = span / max(1, target)
    mag = 10.0 ** math.floor(math.log10(raw_step))
    norm = raw_step / mag
    if norm < 1.5:
        step = 1.0 * mag
    elif norm < 3.5:
        step = 2.0 * mag
    elif norm < 7.5:
        step = 5.0 * mag
    else:
        step = 10.0 * mag
    start = math.ceil(vmin / step - 1e-9) * step
    ticks: List[float] = []
    cur = start
    for _ in range(30):
        if cur > vmax + 1e-9 * step:
            break
        ticks.append(0.0 if abs(cur) < 1e-11 else cur)
        cur += step
    return ticks if ticks else [vmin, vmax]


def _fmt_tick(v: float) -> str:
    av = abs(v)
    if av >= 1000:
        return f"{v:.0f}"
    if av >= 10:
        return f"{v:.1f}".rstrip("0").rstrip(".")
    if av >= 1:
        return f"{v:.2f}".rstrip("0").rstrip(".")
    if av == 0:
        return "0"
    return f"{v:.3f}".rstrip("0").rstrip(".")


@dataclass
class _Series:
    kind: str  # "line" | "scatter" | "bar" | "shade" | "hline" | "vline"
    data: Dict[str, Any]


class PlotPanel:
    """Single rectangular axes inside a MultiPanelFigure."""

    def __init__(
        self,
        rect: Tuple[int, int, int, int],
        title: str,
        ylabel: str,
        xlabel: Optional[str] = None,
        xlim: Optional[Tuple[float, float]] = None,
        ylim: Optional[Tuple[float, float]] = None,
    ) -> None:
        self.rect = rect  # (x0, y0, w, h)
        self.title = title
        self.ylabel = ylabel
        self.xlabel = xlabel
        self.xlim = xlim
        self.ylim = ylim
        self.items: List[_Series] = []
        self.legend_entries: List[Tuple[str, Tuple[int, int, int], str]] = []
        self.legend_loc = "upper right"
        self.pad_l = 78
        self.pad_r = 22
        self.pad_t = 34
        self.pad_b = 54 if xlabel else 28

    def shade_x(
        self,
        x0: float,
        x1: float,
        color_rgba: Tuple[int, int, int, int],
        label: Optional[str] = None,
    ) -> None:
        self.items.append(_Series("shade", {"x0": float(x0), "x1": float(x1), "rgba": color_rgba}))
        if label and all(lbl != label for lbl, _, _ in self.legend_entries):
            self.legend_entries.append((label, color_rgba[:3], "box"))

    def hline(self, y: float, color: Tuple[int, int, int], width: int = 1, dashed: bool = True, label: Optional[str] = None) -> None:
        self.items.append(_Series("hline", {"y": float(y), "color": color, "width": width, "dashed": dashed}))
        if label:
            self.legend_entries.append((label, color, "line"))

    def vline(self, x: float, color: Tuple[int, int, int], width: int = 1, dashed: bool = True, label: Optional[str] = None) -> None:
        self.items.append(_Series("vline", {"x": float(x), "color": color, "width": width, "dashed": dashed}))
        if label:
            self.legend_entries.append((label, color, "line"))

    def line(
        self,
        x: Sequence[float] | np.ndarray,
        y: Sequence[float] | np.ndarray,
        color: Tuple[int, int, int],
        width: int = 2,
        label: Optional[str] = None,
        downsample_max: int = 4000,
    ) -> None:
        xa = np.asarray(x, dtype=np.float64)
        ya = np.asarray(y, dtype=np.float64)
        if len(xa) > downsample_max and downsample_max > 0:
            step = max(1, len(xa) // downsample_max)
            xa = xa[::step]
            ya = ya[::step]
        self.items.append(_Series("line", {"x": xa, "y": ya, "color": color, "width": width}))
        if label:
            self.legend_entries.append((label, color, "line"))

    def scatter(
        self,
        x: Sequence[float] | np.ndarray,
        y: Sequence[float] | np.ndarray,
        color: Tuple[int, int, int],
        radius: int = 4,
        label: Optional[str] = None,
    ) -> None:
        xa = np.asarray(x, dtype=np.float64)
        ya = np.asarray(y, dtype=np.float64)
        self.items.append(_Series("scatter", {"x": xa, "y": ya, "color": color, "radius": radius}))
        if label:
            self.legend_entries.append((label, color, "dot"))

    def bars(
        self,
        x_centers: Sequence[float] | np.ndarray,
        heights: Sequence[float] | np.ndarray,
        bar_width: float,
        color: Tuple[int, int, int],
        label: Optional[str] = None,
        x_labels: Optional[Sequence[str]] = None,
    ) -> None:
        self.items.append(
            _Series(
                "bar",
                {
                    "x": np.asarray(x_centers, dtype=np.float64),
                    "h": np.asarray(heights, dtype=np.float64),
                    "w": float(bar_width),
                    "color": color,
                    "x_labels": list(x_labels) if x_labels is not None else None,
                },
            )
        )
        if label:
            self.legend_entries.append((label, color, "box"))

    def _compute_bounds(self) -> Tuple[float, float, float, float]:
        xs: List[float] = []
        ys: List[float] = []
        for it in self.items:
            if it.kind in ("line", "scatter"):
                x, y = it.data["x"], it.data["y"]
                m = np.isfinite(x) & np.isfinite(y)
                if np.any(m):
                    xs.extend([float(np.min(x[m])), float(np.max(x[m]))])
                    ys.extend([float(np.min(y[m])), float(np.max(y[m]))])
            elif it.kind == "bar":
                x, h, w = it.data["x"], it.data["h"], it.data["w"]
                if len(x):
                    xs.extend([float(np.min(x) - w), float(np.max(x) + w)])
                    ys.extend([0.0, float(np.min(h)), float(np.max(h))])
        x0, x1 = self.xlim if self.xlim else ((min(xs), max(xs)) if xs else (0.0, 1.0))
        y0, y1 = self.ylim if self.ylim else ((min(ys), max(ys)) if ys else (0.0, 1.0))
        if x1 <= x0:
            x1 = x0 + 1.0
        if y1 <= y0:
            y0 -= 0.5
            y1 += 0.5
        if not self.ylim:
            pad = 0.08 * (y1 - y0)
            if any(it.kind == "bar" for it in self.items) and y0 >= 0.0:
                y0 = 0.0
                y1 += pad
            else:
                y0 -= pad
                y1 += pad
        return float(x0), float(x1), float(y0), float(y1)

    def render(self, base_img: Image.Image) -> None:
        draw = ImageDraw.Draw(base_img, "RGBA")
        rx, ry, rw, rh = self.rect
        # Card background
        draw.rounded_rectangle([rx, ry, rx + rw, ry + rh], radius=6, fill=(255, 255, 255, 255), outline=(203, 213, 225, 255), width=1)

        px0 = rx + self.pad_l
        py0 = ry + self.pad_t
        px1 = rx + rw - self.pad_r
        py1 = ry + rh - self.pad_b
        pw = max(10, px1 - px0)
        ph = max(10, py1 - py0)

        x0, x1, y0, y1 = self._compute_bounds()

        def map_x(xv: float) -> float:
            return px0 + (xv - x0) / (x1 - x0) * pw

        def map_y(yv: float) -> float:
            return py1 - (yv - y0) / (y1 - y0) * ph

        f_title = get_font(15)
        f_axis = get_font(12)
        f_tick = get_font(11, mono=True)
        f_leg = get_font(11)

        # Panel title
        draw.text((px0, ry + 8), self.title, fill=(15, 23, 42, 255), font=f_title)

        # Shaded regions first
        for it in self.items:
            if it.kind == "shade":
                sx0 = max(px0, min(px1, map_x(it.data["x0"])))
                sx1 = max(px0, min(px1, map_x(it.data["x1"])))
                if sx1 > sx0:
                    draw.rectangle([sx0, py0, sx1, py1], fill=it.data["rgba"])

        # Grid + ticks
        xticks = _nice_ticks(x0, x1, target=6)
        yticks = _nice_ticks(y0, y1, target=4)
        for yt in yticks:
            yy = map_y(yt)
            if py0 - 1 <= yy <= py1 + 1:
                draw.line([(px0, yy), (px1, yy)], fill=(226, 232, 240, 255), width=1)
                lbl = _fmt_tick(yt)
                tb = draw.textbbox((0, 0), lbl, font=f_tick)
                tw = tb[2] - tb[0]
                th = tb[3] - tb[1]
                draw.text((px0 - tw - 7, yy - th * 0.55), lbl, fill=(71, 85, 105, 255), font=f_tick)

        bar_labels = None
        bar_xs = None
        for it in self.items:
            if it.kind == "bar" and it.data["x_labels"] is not None:
                bar_labels = it.data["x_labels"]
                bar_xs = it.data["x"]
                break

        if bar_labels is not None and bar_xs is not None:
            for bx, blbl in zip(bar_xs, bar_labels):
                xx = map_x(float(bx))
                tb = draw.textbbox((0, 0), blbl, font=f_tick)
                tw = tb[2] - tb[0]
                draw.text((xx - tw * 0.5, py1 + 6), blbl, fill=(51, 65, 85, 255), font=f_tick)
        else:
            for xt in xticks:
                xx = map_x(xt)
                if px0 - 1 <= xx <= px1 + 1:
                    draw.line([(xx, py0), (xx, py1)], fill=(226, 232, 240, 255), width=1)
                    lbl = _fmt_tick(xt)
                    tb = draw.textbbox((0, 0), lbl, font=f_tick)
                    tw = tb[2] - tb[0]
                    draw.text((xx - tw * 0.5, py1 + 5), lbl, fill=(71, 85, 105, 255), font=f_tick)

        # Reference lines
        for it in self.items:
            if it.kind == "hline":
                yy = map_y(it.data["y"])
                if py0 <= yy <= py1:
                    col = it.data["color"] + (210,)
                    if it.data["dashed"]:
                        for sx in range(int(px0), int(px1), 10):
                            draw.line([(sx, yy), (min(px1, sx + 5), yy)], fill=col, width=it.data["width"])
                    else:
                        draw.line([(px0, yy), (px1, yy)], fill=col, width=it.data["width"])
            elif it.kind == "vline":
                xx = map_x(it.data["x"])
                if px0 <= xx <= px1:
                    col = it.data["color"] + (210,)
                    if it.data["dashed"]:
                        for sy in range(int(py0), int(py1), 10):
                            draw.line([(xx, sy), (xx, min(py1, sy + 5))], fill=col, width=it.data["width"])
                    else:
                        draw.line([(xx, py0), (xx, py1)], fill=col, width=it.data["width"])

        # Bars
        for it in self.items:
            if it.kind == "bar":
                half_w = 0.5 * it.data["w"]
                col = it.data["color"] + (235,)
                base_y = map_y(max(y0, 0.0)) if y0 <= 0.0 <= y1 else py1
                for xv, hv in zip(it.data["x"], it.data["h"]):
                    bx0 = max(px0, map_x(float(xv) - half_w))
                    bx1 = min(px1, map_x(float(xv) + half_w))
                    by = max(py0, min(py1, map_y(float(hv))))
                    top = min(base_y, by)
                    bot = max(base_y, by)
                    draw.rectangle([bx0, top, bx1, bot], fill=col, outline=(15, 23, 42, 180), width=1)
                    val_txt = _fmt_tick(float(hv))
                    tb = draw.textbbox((0, 0), val_txt, font=f_tick)
                    tw = tb[2] - tb[0]
                    draw.text((0.5 * (bx0 + bx1) - 0.5 * tw, max(py0 + 2, top - 15)), val_txt, fill=(15, 23, 42, 255), font=f_tick)

        # Lines (clip segments safely by mask)
        for it in self.items:
            if it.kind == "line":
                xa, ya = it.data["x"], it.data["y"]
                col = it.data["color"] + (255,)
                w = it.data["width"]
                pts: List[Tuple[float, float]] = []
                for xv, yv in zip(xa, ya):
                    if math.isfinite(xv) and math.isfinite(yv) and x0 <= xv <= x1:
                        sx = map_x(float(xv))
                        sy = max(py0, min(py1, map_y(float(yv))))
                        pts.append((sx, sy))
                    else:
                        if len(pts) >= 2:
                            draw.line(pts, fill=col, width=w, joint="curve")
                        pts = []
                if len(pts) >= 2:
                    draw.line(pts, fill=col, width=w, joint="curve")

        # Scatters
        for it in self.items:
            if it.kind == "scatter":
                xa, ya = it.data["x"], it.data["y"]
                col = it.data["color"] + (245,)
                r = it.data["radius"]
                for xv, yv in zip(xa, ya):
                    if math.isfinite(xv) and math.isfinite(yv) and x0 <= xv <= x1 and y0 <= yv <= y1:
                        sx = map_x(float(xv))
                        sy = map_y(float(yv))
                        draw.ellipse([sx - r, sy - r, sx + r, sy + r], fill=col, outline=(255, 255, 255, 255), width=1)

        # Frame border
        draw.rectangle([px0, py0, px1, py1], outline=(100, 116, 139, 255), width=1)

        # Y label (horizontal compact badge at top-left of axis or rotated vertically)
        y_img = Image.new("RGBA", (ph, 24), (255, 255, 255, 0))
        yd = ImageDraw.Draw(y_img)
        tb = yd.textbbox((0, 0), self.ylabel, font=f_axis)
        tw = tb[2] - tb[0]
        yd.text((max(0, (ph - tw) // 2), 2), self.ylabel, fill=(30, 41, 59, 255), font=f_axis)
        rot = y_img.rotate(90, expand=True)
        base_img.paste(rot, (rx + 6, py0), rot)

        if self.xlabel:
            tb = draw.textbbox((0, 0), self.xlabel, font=f_axis)
            tw = tb[2] - tb[0]
            draw.text((px0 + (pw - tw) * 0.5, py1 + 34), self.xlabel, fill=(30, 41, 59, 255), font=f_axis)

        # Legend
        if self.legend_entries:
            pad_x, pad_y, row_h = 8, 5, 16
            max_tw = 0
            for lbl, _, _ in self.legend_entries:
                tb = draw.textbbox((0, 0), lbl, font=f_leg)
                max_tw = max(max_tw, tb[2] - tb[0])
            lw = 24 + max_tw + 2 * pad_x
            lh = len(self.legend_entries) * row_h + 2 * pad_y
            if "left" in self.legend_loc:
                lx0 = px0 + 8
            else:
                lx0 = px1 - lw - 8
            if "lower" in self.legend_loc:
                ly0 = py1 - lh - 8
            else:
                ly0 = py0 + 8
            draw.rounded_rectangle([lx0, ly0, lx0 + lw, ly0 + lh], radius=4, fill=(255, 255, 255, 230), outline=(203, 213, 225, 255), width=1)
            for idx, (lbl, col, sym) in enumerate(self.legend_entries):
                cy = ly0 + pad_y + idx * row_h + row_h * 0.5
                if sym == "box":
                    draw.rectangle([lx0 + 8, cy - 5, lx0 + 20, cy + 5], fill=col + (180,), outline=col + (255,))
                elif sym == "dot":
                    draw.ellipse([lx0 + 10, cy - 4, lx0 + 18, cy + 4], fill=col + (255,))
                else:
                    draw.line([(lx0 + 7, cy), (lx0 + 21, cy)], fill=col + (255,), width=3)
                draw.text((lx0 + 26, cy - 7), lbl, fill=(15, 23, 42, 255), font=f_leg)


class BevPanel:
    """Equal-aspect 2D top-down trajectory panel."""

    def __init__(
        self,
        rect: Tuple[int, int, int, int],
        title: str,
        segments: List[Dict[str, Any]],
        markers: Optional[List[Dict[str, Any]]] = None,
    ) -> None:
        self.rect = rect
        self.title = title
        self.segments = segments  # [{"x": arr, "y": arr, "color": rgb, "width": 2, "label": str}]
        self.markers = markers or []

    def render(self, base_img: Image.Image) -> None:
        draw = ImageDraw.Draw(base_img, "RGBA")
        rx, ry, rw, rh = self.rect
        draw.rounded_rectangle([rx, ry, rx + rw, ry + rh], radius=6, fill=(255, 255, 255, 255), outline=(203, 213, 225, 255), width=1)

        px0, py0 = rx + 62, ry + 34
        px1, py1 = rx + rw - 18, ry + rh - 38
        pw, ph = max(10, px1 - px0), max(10, py1 - py0)

        xs, ys = [], []
        for s in self.segments:
            xa = np.asarray(s["x"], dtype=np.float64)
            ya = np.asarray(s["y"], dtype=np.float64)
            m = np.isfinite(xa) & np.isfinite(ya)
            if np.any(m):
                xs.extend([float(np.min(xa[m])), float(np.max(xa[m]))])
                ys.extend([float(np.min(ya[m])), float(np.max(ya[m]))])
        if not xs:
            xs, ys = [-1.0, 1.0], [-1.0, 1.0]
        cx = 0.5 * (min(xs) + max(xs))
        cy = 0.5 * (min(ys) + max(ys))
        span = max(max(xs) - min(xs), max(ys) - min(ys), 0.6) * 1.18
        scale = min(pw / span, ph / span)

        def map_pt(xv: float, yv: float) -> Tuple[float, float]:
            # ROS +X forward -> up (-sy), +Y left -> left (-sx)
            sx = (px0 + px1) * 0.5 - (yv - cy) * scale
            sy = (py0 + py1) * 0.5 - (xv - cx) * scale
            return sx, sy

        # Compute world bounds in view
        half_x = (ph * 0.5) / scale
        half_y = (pw * 0.5) / scale
        x_lo, x_hi = cx - half_x, cx + half_x
        y_lo, y_hi = cy - half_y, cy + half_y

        f_title = get_font(15)
        f_tick = get_font(11, mono=True)
        f_leg = get_font(11)

        draw.text((px0, ry + 8), self.title, fill=(15, 23, 42, 255), font=f_title)

        for xt in _nice_ticks(x_lo, x_hi, target=5):
            _, sy = map_pt(xt, cy)
            if py0 <= sy <= py1:
                draw.line([(px0, sy), (px1, sy)], fill=(226, 232, 240, 255), width=1)
                lbl = _fmt_tick(xt)
                tb = draw.textbbox((0, 0), lbl, font=f_tick)
                draw.text((px0 - (tb[2] - tb[0]) - 6, sy - 6), lbl, fill=(71, 85, 105, 255), font=f_tick)

        for yt in _nice_ticks(y_lo, y_hi, target=5):
            sx, _ = map_pt(cx, yt)
            if px0 <= sx <= px1:
                draw.line([(sx, py0), (sx, py1)], fill=(226, 232, 240, 255), width=1)
                lbl = _fmt_tick(yt)
                tb = draw.textbbox((0, 0), lbl, font=f_tick)
                draw.text((sx - (tb[2] - tb[0]) * 0.5, py1 + 5), lbl, fill=(71, 85, 105, 255), font=f_tick)

        seen_labels: List[Tuple[str, Tuple[int, int, int]]] = []
        for s in self.segments:
            xa = np.asarray(s["x"], dtype=np.float64)
            ya = np.asarray(s["y"], dtype=np.float64)
            col = s["color"] + (255,)
            w = int(s.get("width", 2))
            pts: List[Tuple[float, float]] = []
            for xv, yv in zip(xa, ya):
                if math.isfinite(xv) and math.isfinite(yv):
                    pts.append(map_pt(float(xv), float(yv)))
                else:
                    if len(pts) >= 2:
                        draw.line(pts, fill=col, width=w, joint="curve")
                    pts = []
            if len(pts) >= 2:
                draw.line(pts, fill=col, width=w, joint="curve")
            lbl = s.get("label")
            if lbl and all(l != lbl for l, _ in seen_labels):
                seen_labels.append((lbl, s["color"]))

        for m in self.markers:
            sx, sy = map_pt(float(m["x"]), float(m["y"]))
            r = int(m.get("radius", 5))
            col = m["color"] + (255,)
            draw.ellipse([sx - r, sy - r, sx + r, sy + r], fill=col, outline=(255, 255, 255, 255), width=1)
            if m.get("text"):
                draw.text((sx + r + 4, sy - 6), str(m["text"]), fill=(15, 23, 42, 255), font=f_tick)

        draw.rectangle([px0, py0, px1, py1], outline=(100, 116, 139, 255), width=1)
        draw.text((rx + 8, py0 + 4), "X(m)", fill=(71, 85, 105, 255), font=f_tick)
        draw.text((px0 + pw * 0.5 - 32, py1 + 20), "Y left (m)", fill=(71, 85, 105, 255), font=f_tick)

        if seen_labels:
            lw = max(draw.textbbox((0, 0), l, font=f_leg)[2] for l, _ in seen_labels) + 34
            lh = len(seen_labels) * 16 + 10
            lx0, ly0 = px1 - lw - 8, py0 + 8
            draw.rounded_rectangle([lx0, ly0, lx0 + lw, ly0 + lh], radius=4, fill=(255, 255, 255, 230), outline=(203, 213, 225, 255))
            for i, (lbl, col) in enumerate(seen_labels):
                cy_l = ly0 + 13 + i * 16
                draw.line([(lx0 + 8, cy_l), (lx0 + 22, cy_l)], fill=col + (255,), width=3)
                draw.text((lx0 + 27, cy_l - 7), lbl, fill=(15, 23, 42, 255), font=f_leg)


class MultiPanelFigure:
    """High-resolution multi-panel scientific figure."""

    def __init__(self, width: int, height: int, title: str, subtitle: Optional[str] = None) -> None:
        self.width = int(width)
        self.height = int(height)
        self.title = title
        self.subtitle = subtitle
        self.panels: List[Any] = []

    def add_panel(
        self,
        rect: Tuple[int, int, int, int],
        title: str,
        ylabel: str,
        xlabel: Optional[str] = None,
        xlim: Optional[Tuple[float, float]] = None,
        ylim: Optional[Tuple[float, float]] = None,
    ) -> PlotPanel:
        p = PlotPanel(rect, title, ylabel, xlabel=xlabel, xlim=xlim, ylim=ylim)
        self.panels.append(p)
        return p

    def add_bev_panel(
        self,
        rect: Tuple[int, int, int, int],
        title: str,
        segments: List[Dict[str, Any]],
        markers: Optional[List[Dict[str, Any]]] = None,
    ) -> BevPanel:
        p = BevPanel(rect, title, segments, markers=markers)
        self.panels.append(p)
        return p

    def save(self, out_path: str | Path) -> Path:
        img = Image.new("RGBA", (self.width, self.height), (248, 250, 252, 255))
        draw = ImageDraw.Draw(img, "RGBA")
        f_main = get_font(22)
        f_sub = get_font(14)
        draw.text((24, 14), self.title, fill=(15, 23, 42, 255), font=f_main)
        if self.subtitle:
            draw.text((24, 42), self.subtitle, fill=(71, 85, 105, 255), font=f_sub)
        for p in self.panels:
            p.render(img)
        dest = Path(out_path)
        dest.parent.mkdir(parents=True, exist_ok=True)
        img.convert("RGB").save(str(dest), format="PNG", optimize=True)
        return dest
