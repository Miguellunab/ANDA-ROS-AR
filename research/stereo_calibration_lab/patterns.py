"""Create vector, dimensioned ChArUco print masters."""
import argparse
from pathlib import Path

import numpy as np
from reportlab.lib.pagesizes import A3, A4, LETTER
from reportlab.lib.units import mm
from reportlab.pdfgen.canvas import Canvas

from .boards import MARKER_RATIO, SQUARES, SQUARE_MM, board


def draw_pattern(out, paper, size, variant):
    square = SQUARE_MM[variant]
    columns, rows = SQUARES
    width, height = size
    left = (width - columns*square*mm)/2
    bottom = (height - rows*square*mm)/2
    canvas = Canvas(str(out / f"Charuco-{paper}-{variant}.pdf"), pagesize=size)
    canvas.setTitle(f"ANDA ChArUco {paper} {variant}")
    canvas.setFont("Helvetica-Bold", 16)
    canvas.drawCentredString(width/2, height-22*mm, f"ANDA   /   ChArUco {paper}")
    canvas.setFont("Helvetica", 10)
    canvas.drawCentredString(width/2, height-29*mm,
        f"5 × 7 cuadros de {square:g} mm   |   Marcadores de {square*MARKER_RATIO:g} mm   |   DICT_4X4_50")
    canvas.drawCentredString(width/2, height-35*mm, "Imprimir al 100 % · Tamaño real · Sin ajuste de página")
    raster = board(square).generateImage((columns*60, rows*60))
    unit = square*mm/60
    for y, row in enumerate(raster):
        boundaries = np.flatnonzero(np.diff(np.r_[False, row == 0, False]))
        for start, stop in boundaries.reshape(-1, 2):
            canvas.rect(left+start*unit, bottom+(len(raster)-1-y)*unit, (stop-start)*unit, unit,
                        stroke=0, fill=1)
    start = width/2-50*mm
    y = 24*mm
    canvas.setLineWidth(.5)
    canvas.line(start, y, start+100*mm, y)
    for tick in range(0, 101, 10):
        x = start+tick*mm
        canvas.line(x, y-2*mm, x, y+2*mm)
    canvas.drawCentredString(width/2, 17*mm, "100 mm entre las marcas extremas · Verificar con regla")
    canvas.save()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    out = parser.parse_args().out
    out.mkdir(parents=True, exist_ok=True)
    for name, size, variant in [("Carta", LETTER, "compacto"), ("A4", A4, "compacto"),
                                ("A3", A3, "grande")]:
        draw_pattern(out, name, size, variant)
