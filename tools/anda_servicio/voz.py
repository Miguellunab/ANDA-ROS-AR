#!/usr/bin/env python3
"""Frases del asistente de voz. Se generan en el Mac al instalar; la placa solo reproduce los WAV (no necesita red ni sintetizador).

  voz.py DIR [VOZ]     crea DIR/<clave>.wav    (voz por defecto: Paulina)

Para usar una voz grabada por una persona basta con dejar aquí los mismos nombres: WAV mono, 48 kHz, 16 bits.
"""
from pathlib import Path
import subprocess as sp
import sys

RITMO = "150"            # palabras por minuto: pausado, para personas mayores
PAUSA = "[[slnc 350]]"
FRASES = {
    "inicio": f"Hola. {PAUSA} Quédate de pie, sin moverte, y mira hacia el piso.",
    "mira": "Sigue mirando hacia el piso, sin moverte.",
    "quieto": f"No camines todavía. {PAUSA} Quédate en tu sitio, mirando hacia el piso.",
    "gafas": f"Acomódate las gafas {PAUSA} y mira hacia el piso.",
    "ayuda": f"Está tardando un poco. {PAUSA} Si lo necesitas, pide ayuda a tu acompañante.",
    "anclado": f"Anclado. {PAUSA} Ya puedes caminar, siguiendo las líneas verdes.",
    "perdido": f"Detente un momento {PAUSA} y mira hacia el piso.",
    "sigue": f"Listo. {PAUSA} Ya puedes seguir.",
    "fin": f"Sesión finalizada. {PAUSA} Detente con calma. Muy bien hecho.",
    "fin_sin_anclar": "Sesión finalizada.",
}


def main(destino, voz="Paulina"):
    destino = Path(destino)
    destino.mkdir(parents=True, exist_ok=True)
    for clave, texto in FRASES.items():
        sp.run(["say", "-v", voz, "-r", RITMO, "-o", str(destino / f"{clave}.wav"), "--file-format=WAVE", "--data-format=LEI16@48000", texto], check=True)


if __name__ == "__main__":
    main(*sys.argv[1:]) if len(sys.argv) in (2, 3) else sys.exit(__doc__)
