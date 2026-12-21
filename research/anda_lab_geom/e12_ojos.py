"""Cuánto importa la posición de los ojos respecto al punto del motor (centro de cámaras): desplazamiento aparente de una
línea del suelo al girar o inclinar la cabeza si el brazo no se corrige. Sin datos: geometría con brazos posibles."""
import numpy as np
h = 1.40
for back, down in ((20, 10), (30, 20), (40, 30)):
    b, d = back / 1e3, down / 1e3
    yaw = 1e3 * 2 * b * np.sin(np.radians(45) / 2)
    dz = lambda p: b * np.sin(np.radians(p)) + d * (1 - np.cos(np.radians(p)))
    print(f"ojos {back} mm atrás y {down} mm abajo: girar la cabeza 45° mueve las líneas {yaw:.0f} mm; "
          f"altura equivocada al mirar a 70°: {1e3*dz(70):.0f} mm = {100*dz(70)/h:.1f} cm por metro andado")
