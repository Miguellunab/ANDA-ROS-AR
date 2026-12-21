#!/usr/bin/env python3
"""Pruebas con gafas guiadas por voz desde el Mac. Cambia de versión mientras la persona mira al frente (líneas ocultas) y
no dice cuál es: la opinión es a ciegas. La clave queda en Results/anda-lab-geometria-20261215/fisicas/.

    guia.py completa|anclaje|cabeza|giros|lateral|pasillo|quieto|separacion|marcha [--ojos 1.62] [--ojos-mm D A T] [--persona Miguel] [--orden ABBA]
"""
import argparse, json, random, signal, subprocess, sys, time
from pathlib import Path
OUT = Path("/Volumes/HumanDev/ANDA/Results/anda-lab-geometria-20261215/fisicas"); OUT.mkdir(exist_ok=True)
SSH = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", "-o", "ControlMaster=auto", "-o", "ControlPath=/tmp/anda-guia-%C", "-o", "ControlPersist=300", "anda-unoq"]
M4 = ("postura", "rejilla", "rumbo", "mirada")
def ssh(c, **k): return subprocess.run([*SSH, c], capture_output=True, text=True, **k)
def di(t): print(time.strftime("%T"), t, flush=True); subprocess.run(["say", "-v", "Paulina", "-r", "175", t])
class Guia:
    def __init__(self, a): self.a, self.log = a, []
    def orden(self, *cmds, etiqueta=None):
        cmds = [*cmds, {"cmd": "mark_incident"}] if etiqueta else cmds
        r = ssh("python3 -c 'import socket,sys,json,time\ns=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)\nfor c in json.loads(sys.argv[1]): s.sendto(json.dumps(c).encode(),(\"127.0.0.1\",50054))\nprint(time.monotonic_ns())' " + repr(json.dumps(cmds)))
        self.log.append(dict(etiqueta=etiqueta, cmds=cmds, mono_ns=int(r.stdout or 0), hora=time.strftime("%T"))); 
        if r.returncode: print("ERROR ssh", r.stderr)
    def version(self, v, sep=None):
        on = v == "B"; c = [{"cmd": "lab_mejora", "name": n, "on": on} for n in M4]
        if sep: c.append({"cmd": "lab_spacing", "m": sep / 100})
        self.orden(*c, etiqueta=f"version {v}" + (f" sep {sep}" if sep else ""))
    def paso(self, texto, s, etiqueta): self.orden(etiqueta=etiqueta); di(texto); time.sleep(s)
    def oculto(self): di("Mira al frente."); time.sleep(2.2)
    def inicia(self, sep):
        a = self.a; extra = f" --ojos-mm {' '.join(map(str, a.ojos_mm))}" if a.ojos_mm else ""
        if a.intro: di("Hola. Soy el asistente de ANDA. Yo te digo cada paso. No hace falta que hables. Si te mareas o algo estorba, para y quítate las gafas."); time.sleep(1)
        di(INTRO[a.prueba]); time.sleep(1)
        di("Ponte las gafas. Párate en un extremo del espacio libre, con tres metros despejados al frente. Quédate quieto, mirando al piso, hasta que te avise.")
        c = f"~/ANDA-LAB/anda-lab start --participante {a.persona} --prueba {a.prueba} --ojos {a.ojos} --separacion {sep} --sin-subir{extra}"
        for intento in range(2):
            p = subprocess.Popen([*SSH, c], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True); ok = False
            for l in p.stdout: print("  ", l.rstrip()); ok |= l.startswith("ANCLADO")
            if ok: break
            di("Todavía no ancla. Mueve un poco la cabeza y quédate quieto."); self.orden({"cmd": "recenter"}); time.sleep(6)
            if '"armed": true' in ssh("cat ~/ANDA-LAB/sesiones/$(cat ~/ANDA-LAB/ultima)/status.json").stdout: break
            di("No ancló. Paro aquí."); self.fin(); sys.exit(1)
        self.nombre = ssh("cat ~/ANDA-LAB/ultima").stdout.strip(); di("Listo, anclado.")
    def fin(self):
        self.orden(etiqueta="fin"); di("Terminamos. Ya puedes quitarte las gafas."); print(ssh("~/ANDA-LAB/anda-lab stop").stdout)
        n = ssh("cat ~/ANDA-LAB/ultima").stdout.strip(); (OUT / f"{n}.clave.json").write_text(json.dumps(dict(args=vars(self.a), pasos=self.log), indent=1, ensure_ascii=False)); print("SESION", n)
INTRO = dict(completa="Es una sola ronda de unos seis minutos, en cuatro partes. No te quites las gafas hasta que yo diga: terminamos.", anclaje="Prueba uno: anclaje. Fíjate si cada línea se queda pegada al piso, o si se va contigo cuando caminas. Son cuatro rondas.",
    cabeza="Prueba dos: cabeza. No vas a caminar. Fíjate si las líneas suben, bajan o cambian de tamaño cuando mueves la cabeza. Son cuatro rondas.",
    giros="Prueba tres: giros. Fíjate si las líneas se mueven solo cuando giras el cuerpo, y no cuando giras la cabeza. Son dos rondas.",
    lateral="Prueba corta para saber cuándo se mueven las líneas hacia los lados. Son cuatro movimientos. Recuerda en cuáles se mueve la línea respecto al piso, y hacia qué lado.",
    pasillo="Es una sola prueba de unos cuatro minutos, en dos partes. Primero, cuatro movimientos quieto. Después, caminar recto por el pasillo. No te quites las gafas hasta que yo diga: terminamos.",
    quieto="Son dos rondas iguales, de un minuto y medio cada una. Al final me dices en cuál se quedaron más quietas las líneas, la uno o la dos. No te quites las gafas hasta que yo diga: terminamos.",
    separacion="Prueba cuatro: separación. Son cuatro opciones. Escoge con cuál caminas más natural.",
    marcha="Última prueba: caminata normal, un poco más de un minuto.")
NUM = ("Uno", "Dos", "Tres", "Cuatro", "Cinco", "Seis")
def anclaje(g):
    g.inicia(36)
    for i, v in enumerate(g.a.orden or random.choice(("ABBA", "BAAB"))):
        g.oculto(); g.version(v)
        g.paso(f"{NUM[i]}. Baja la vista, escoge una junta del piso junto a una línea, y camina hacia ella despacio.", 8, f"ida {v}")
        g.oculto(); g.paso("Date la vuelta, baja la vista y regresa igual.", 9, f"vuelta {v}")
def cabeza(g):
    g.inicia(36)
    for i, v in enumerate(g.a.orden or random.choice(("ABBA", "BAAB"))):
        g.oculto(); g.version(v)
        g.paso(f"{NUM[i]}. Sin caminar: baja la vista al piso, a un paso de ti.", 3, f"aparece {v}")
        g.paso("Ahora mírate los pies, despacio.", 3, f"pies {v}"); g.paso("Sube otra vez hasta un paso de ti.", 3, f"sube {v}")
        g.oculto(); g.paso("Baja la vista otra vez.", 3, f"aparece2 {v}")
def giros(g):
    g.inicia(36)
    for i, v in enumerate(g.a.orden or random.choice(("AB", "BA"))):
        g.oculto(); g.version(v); g.paso(f"Versión {NUM[i]}. Baja la vista al piso.", 2, f"base {v}")
        g.paso("Sin mover los pies, mira un segundo a tu derecha, y vuelve.", 4, f"vistazo der {v}")
        g.paso("Ahora un segundo a tu izquierda, y vuelve.", 4, f"vistazo izq {v}")
        g.paso("Sin avanzar, gira todo el cuerpo a la derecha, y quédate ahí.", 5, f"giro der {v}"); g.paso("Vuelve a mirar hacia el pasillo.", 5, f"regreso der {v}")
        g.paso("Sin avanzar, gira todo el cuerpo a la izquierda, y quédate ahí.", 5, f"giro izq {v}"); g.paso("Vuelve a mirar hacia el pasillo.", 5, f"regreso izq {v}")
        g.paso("Da media vuelta y camina recto. Mientras caminas, mira un momento a un lado y vuelve.", 9, f"marcha vistazo {v}")
def lateral(g):
    """Pasillo, unos 2 min, una sola versión: separa traslación, guiñada, ladeo y avance como causa del movimiento lateral."""
    g.inicia(33); g.oculto(); g.version("B", 33)
    g.paso("Baja la vista. Escoge una línea a un paso de ti, y fíjate en qué punto del piso cae su punta derecha.", 5, "base")
    g.paso("Uno. Sin girar la cabeza, pasa el peso del cuerpo de un pie al otro, despacio, varias veces.", 9, "balanceo")
    g.paso("Dos. Cuerpo quieto. Gira la cabeza un poco a la derecha y un poco a la izquierda, despacio, sin dejar de ver la línea.", 10, "guiñada")
    g.paso("Tres. Inclina la cabeza hacia un hombro, y luego hacia el otro, despacio.", 10, "ladeo")
    g.paso("Cuatro. Camina recto y despacio hacia el fondo, mirando las puntas de las líneas.", 8, "ida")
    g.oculto(); g.paso("Date la vuelta, baja la vista, y regresa igual.", 9, "vuelta")
def pasillo(g):
    """P02, unos 4 min, versión instalada: cuándo se sueltan las líneas al girar y cuándo se rehacen en diagonal andando recto."""
    g.inicia(33); g.oculto(); g.version("B", 33)
    di("Parte uno: quieto. Fíjate si la línea se mueve respecto al piso, y hacia qué lado.")
    g.paso("Baja la vista. Escoge una línea a un paso de ti, y mira en qué punto del piso cae su punta derecha.", 5, "base")
    g.paso("Uno. Sin girar la cabeza, pasa el peso de un pie al otro, despacio, varias veces.", 8, "balanceo")
    g.paso("Dos. Cuerpo quieto. Gira la cabeza un poco a la derecha, y un poco a la izquierda, despacio, sin dejar de ver la línea.", 10, "guiñada")
    g.paso("Tres. Inclina la cabeza hacia un hombro, y luego hacia el otro, despacio.", 9, "ladeo")
    g.paso("Cuatro. Sin avanzar, gira todo el cuerpo a la derecha, espera, y vuelve.", 9, "giro der")
    g.paso("Ahora gira todo el cuerpo a la izquierda, espera, y vuelve.", 9, "giro izq")
    di("Parte dos: camina recto por el pasillo. Si las líneas se van en diagonal, párate y quédate quieto dos segundos. Luego sigue.")
    for i in range(3):
        g.oculto(); g.paso("Baja la vista y camina hasta el fondo." if i == 0 else "Otra vez. Baja la vista y camina hasta el fondo.", 10, f"ida {i+1}")
        g.oculto(); g.paso("Date la vuelta, baja la vista, y regresa.", 11, f"vuelta {i+1}")
    g.paso("Última. Ve y vuelve a tu ritmo normal, mirando las líneas.", 20, "libre")
def quieto(g):
    """A = versión validada; B = además «quieto» y «firme». A ciegas, pasillo."""
    g.inicia(33)
    for i, v in enumerate(g.a.orden or random.choice(("AB", "BA"))):
        g.oculto(); g.version("B", 33); g.orden(*({"cmd": "lab_mejora", "name": n, "on": v == "B"} for n in ("quieto", "firme")), etiqueta=f"ronda {v}")
        g.paso(f"Ronda {NUM[i]}. Baja la vista al piso, a un paso de ti.", 2, f"base {v}")
        g.paso("Sin mover el cuerpo, gira la cabeza a la derecha, espera dos segundos, y vuelve.", 6, f"cabeza der {v}")
        g.paso("Ahora a la izquierda, espera dos segundos, y vuelve.", 6, f"cabeza izq {v}")
        g.paso("Camina hasta el fondo, mirando las líneas.", 9, f"ida {v}")
        g.paso("Da media vuelta sin levantar la vista, y regresa.", 12, f"vuelta {v}")
        g.paso("Da media vuelta otra vez, y camina hasta el fondo.", 12, f"ida2 {v}")
        g.oculto(); g.paso("Date la vuelta, baja la vista, y regresa.", 12, f"vuelta2 {v}")
def separacion(g):
    S = [33, 36, 42, 30]; random.shuffle(S); g.inicia(S[0])
    for i, s in enumerate(S):
        g.oculto(); g.version("B", s); g.paso(f"Opción {NUM[i]}. Baja la vista y camina pisando las líneas.", 9, f"ida {s}")
        g.oculto(); g.paso("Date la vuelta y regresa igual.", 9, f"vuelta {s}")
def completa(g):
    """Una sola sesión de unos 6 min: anclaje, cabeza, giros y separación. Orden de versiones al azar y a ciegas."""
    g.inicia(36); o = list(g.a.orden or random.choice(("AB", "BA")))
    di("Parte uno: anclaje. Fíjate si las líneas se quedan pegadas al piso.")
    for i, v in enumerate(o):
        g.oculto(); g.version(v); g.paso(f"Ronda {NUM[i]}. Baja la vista y camina despacio hacia una junta del piso.", 8, f"ida {v}")
        g.oculto(); g.paso("Date la vuelta, baja la vista y regresa igual.", 9, f"vuelta {v}")
    di("Parte dos: cabeza. Sin caminar. Fíjate si las líneas suben o bajan.")
    for i, v in enumerate(o):
        g.oculto(); g.version(v); g.paso(f"Ronda {NUM[i]}. Baja la vista al piso, a un paso de ti.", 3, f"aparece {v}")
        g.paso("Mírate los pies, despacio.", 3, f"pies {v}"); g.paso("Sube otra vez hasta un paso de ti.", 3, f"sube {v}")
    di("Parte tres: giros. Las líneas deben moverse solo cuando giras el cuerpo.")
    for i, v in enumerate(o):
        g.oculto(); g.version(v); g.paso(f"Ronda {NUM[i]}. Baja la vista al piso.", 2, f"base {v}")
        g.paso("Sin mover los pies, mira un segundo a tu derecha, y vuelve.", 4, f"vistazo der {v}")
        g.paso("Ahora un segundo a tu izquierda, y vuelve.", 4, f"vistazo izq {v}")
        g.paso("Sin avanzar, gira todo el cuerpo a la derecha, y quédate ahí.", 5, f"giro der {v}"); g.paso("Vuelve a mirar hacia el pasillo.", 5, f"regreso der {v}")
        g.paso("Sin avanzar, gira todo el cuerpo a la izquierda, y quédate ahí.", 5, f"giro izq {v}"); g.paso("Vuelve a mirar hacia el pasillo.", 5, f"regreso izq {v}")
    S = [33, 36, 42]; random.shuffle(S); di("Parte cuatro: separación. Son tres opciones. Escoge con cuál caminas más natural.")
    for i, s in enumerate(S):
        g.oculto(); g.version("B", s); g.paso(f"Opción {NUM[i]}. Baja la vista y camina pisando las líneas.", 8, f"ida {s}")
        g.oculto(); g.paso("Date la vuelta y regresa igual.", 9, f"vuelta {s}")
def marcha(g):
    g.inicia(33); g.oculto(); g.version("B", 33)
    for i in range(5): g.paso("Camina normal, ve y vuelve, mirando las líneas." if i == 0 else "Sigue.", 14, f"marcha {i}")
if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("prueba", choices=("completa", "anclaje", "cabeza", "giros", "lateral", "pasillo", "quieto", "separacion", "marcha")); ap.add_argument("--ojos", default="1.62"); ap.add_argument("--ojos-mm", nargs=3, type=float); ap.add_argument("--persona", default="Miguel"); ap.add_argument("--orden"); ap.add_argument("--intro", action="store_true")
    g = Guia(ap.parse_args())
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))   # si se cancela, la placa también se detiene
    try: globals()[g.a.prueba](g)
    finally:
        if hasattr(g, "nombre"): g.fin()
