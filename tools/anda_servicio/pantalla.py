"""Lo que se ve en las gafas cuando ANDA no está dibujando líneas. Escribe directo en /dev/fb0: no abre las gafas ni compite con ANDA.

ANDA toma la pantalla al iniciar y, al cerrarse, vuelve a verse lo último que hay aquí. Fondo negro = transparente en las gafas.
  pantalla.py --png DIR     dibuja todas en archivos para verlas en el ordenador
"""
from pathlib import Path
import sys
import threading
import time

from PIL import Image, ImageDraw, ImageFont

VERDE, BLANCO, GRIS, AMBAR = (70, 255, 140), (255, 255, 255), (170, 180, 175), (255, 190, 70)
FUENTES = "/usr/share/fonts/truetype/dejavu/"
TEXTOS = {
    "cargando": ("Preparando ANDA", "Un momento", GRIS),
    "bluetooth": ("Encendiendo Bluetooth", "Un momento", GRIS),
    "espera": ("Abre la app en tu teléfono", "y conéctate a ANDA", BLANCO),
    "conectado": ("Teléfono conectado", "Pulsa iniciar en la app", VERDE),
    "iniciando": ("Iniciando", "De pie, quieto y mirando al suelo", VERDE),
    "guardando": ("Guardando tu sesión", "Un momento", BLANCO),
    "problema": ("ANDA se cerró", "Vuelve a pulsar iniciar en la app", AMBAR),
}


def _fuente(nombre, tam):
    try:
        return ImageFont.truetype(FUENTES + nombre, tam)
    except OSError:
        return ImageFont.load_default(tam)


def dibujar(cual, ancho=1920, alto=1080):
    """Imagen RGB. Todo queda en el centro, donde las gafas se ven nítidas."""
    titulo, detalle, color = TEXTOS[cual]
    e = min(ancho / 1920, alto / 1080)
    im = Image.new("RGB", (ancho, alto))
    d = ImageDraw.Draw(im)
    cx, cy = ancho / 2, alto / 2
    d.text((cx, cy - 190 * e), "ANDA", font=_fuente("DejaVuSans-Bold.ttf", int(150 * e)), fill=BLANCO, anchor="mm")
    for i, medio in enumerate((120, 165, 220)):      # las líneas del suelo, acercándose
        y, g = cy + (-70 + 38 * i) * e, (5 + 3 * i) * e
        d.rounded_rectangle((cx - medio * e, y - g / 2, cx + medio * e, y + g / 2), g / 2, fill=VERDE)
    d.text((cx, cy + 130 * e), titulo, font=_fuente("DejaVuSans-Bold.ttf", int(58 * e)), fill=color, anchor="mm")
    d.text((cx, cy + 205 * e), detalle, font=_fuente("DejaVuSans.ttf", int(40 * e)), fill=GRIS, anchor="mm")
    return im


class Pantalla:
    """Pinta en un hilo aparte: dibujar tarda y las órdenes no esperan. Si algo borra la imagen, la repone."""

    def __init__(self, fb="/dev/fb0", sys_fb="/sys/class/graphics/fb0", log=print):
        self.fb, self.sys, self.log = Path(fb), Path(sys_fb), log
        self.cual = None
        self.muestra = None             # (posición, bytes) de varias filas, para saber si sigue ahí
        self.hay_cambio, self.avisado = threading.Event(), None
        threading.Thread(target=self._hilo, name="pantalla", daemon=True).start()

    def mostrar(self, cual):
        if cual != self.cual:
            self.cual = cual
            self.hay_cambio.set()

    def _hilo(self):
        while True:
            cambio = self.hay_cambio.wait(2.0)
            self.hay_cambio.clear()
            try:
                if self.cual and (cambio or not self.intacta()):
                    self.pintar(self.cual)
                self.avisado = None
            except (OSError, ValueError) as e:      # sin gafas no hay pantalla: se reintenta
                self.muestra = None
                if str(e) != self.avisado:
                    self.avisado = str(e)
                    self.log(f"[PANTALLA] sin imagen por ahora: {e}")

    def geometria(self):
        ancho, alto = map(int, (self.sys / "virtual_size").read_text().split(","))
        if int((self.sys / "bits_per_pixel").read_text()) != 32:
            raise ValueError("la pantalla no es de 32 bits")
        return ancho, alto, int((self.sys / "stride").read_text())

    def pintar(self, cual):
        ancho, alto, paso = self.geometria()
        datos = dibujar(cual, ancho, alto).tobytes("raw", "BGRX", paso)
        with self.fb.open("r+b", buffering=0) as f:
            vista = memoryview(datos)
            while vista:
                vista = vista[f.write(vista):]
        # Filas repartidas, incluida la esquina donde escribe la consola.
        self.muestra = [(y * paso, datos[y * paso:(y + 1) * paso]) for y in (*range(0, 64, 4), *range(64, alto, 40))]

    def intacta(self):
        if not self.muestra:
            return False
        with self.fb.open("rb", buffering=0) as f:
            for pos, esperado in self.muestra:
                f.seek(pos)
                leido = f.read(len(esperado))
                # El cuarto byte de cada píxel no se usa y puede volver distinto.
                if any(leido[c::4] != esperado[c::4] for c in range(3)):
                    return False
        return True


ESTABLE_S = 1.0


class Visible:
    """¿Puede encontrarnos el teléfono? Adaptador encendido, anuncio aceptado por BlueZ y servicio ANDA registrado, todo sin cortes un momento."""

    def __init__(self, reloj=time.monotonic):
        self.reloj = reloj
        self.encendido = self.anuncio = self.registrado = False
        self.desde = None

    def poner(self, **cambios):
        if cambios.get("encendido") is False:
            self.anuncio = self.registrado = False
        for nombre, valor in cambios.items():
            setattr(self, nombre, bool(valor))
        if not (self.encendido and self.anuncio and self.registrado):
            self.desde = None
        elif self.desde is None:
            self.desde = self.reloj()

    def __bool__(self):
        return self.desde is not None and self.reloj() - self.desde >= ESTABLE_S


def cual_toca(estado, error, telefono, visible):
    """Estado del servicio -> pantalla."""
    import protocolo as P
    if estado in (P.INICIANDO, P.ANCLANDO, P.CAMINANDO):
        return "iniciando"
    if estado == P.GUARDANDO:
        return "guardando"
    if error in (P.ANDA_SE_CERRO, P.FALLO_INTERNO):
        return "problema"
    if estado == P.PREPARANDO:
        return "cargando"
    if telefono:
        return "conectado"
    return "espera" if visible else "bluetooth"      # «conéctate» solo si el teléfono puede encontrarla


if __name__ == "__main__":
    for nombre in TEXTOS:
        dibujar(nombre).save(Path(sys.argv[2]) / f"{nombre}.png")
