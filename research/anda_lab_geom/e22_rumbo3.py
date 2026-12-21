"""Ajuste fino del rumbo tras e18. La sesión física de P02 (15-dic) no se usó para elegir: es la comprobación."""
import glob
from e8_rumbo import *
from e14_historicas import good
from e11_candidata import cfg, MEJORAS_POR_DEFECTO as M, MEJORAS
from banco import OUT, Session
B = "/Volumes/HumanDev/ANDA/"; OFF = {k: v[0] for n in MEJORAS for k, v in MEJORAS[n].items()}
if __name__ == "__main__":
    C = cfg(M, .33); V = {"d2ee535": OFF, "actual": C}
    for a, h, m in ((50, .9, 180), (50, 1.2, 180), (50, 1.2, 60), (60, 1.2, 60), (50, .9, 60)): V[f"mirada<{a} {h}s duda<{m}"] = dict(C, gaze_small_turn_deg=float(a), gaze_small_hold_s=h, heading_head_doubt_max_deg=float(m))
    N = Session(OUT / "fisicas/sesiones/2026-12-15_09-08-58_P02_anclaje"); N.flat_end = N.poses[-1]["mono_ns"] * 1e-9 - 4
    H = [s for s in map(good, sorted(sum((glob.glob(B + x + "/session_*") for x in ("ANDA-V034-Recordings", "ANDA-V036-Recordings", "ANDA-RobustHeading-Recordings", "Arduino Recordings")), []))) if s]
    with X(5) as ex:
        for n, S in (("NUEVA P02", [N]), ("14-DIC", [s for s in sessions() if not s.stairs]), ("MAC", [s for s in H if s.who == "Mac"]), ("UNOQ", [s for s in H if s.who == "UNOQ"])): print(n, flush=True); table(S, V, ex)
