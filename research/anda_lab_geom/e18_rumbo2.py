"""Regresión del rumbo en las históricas: ¿la duda de la cabeza retrasa giros reales? Se separan ajuste (14-dic) e históricas."""
import glob
from e8_rumbo import *
from e14_historicas import good
from e11_candidata import cfg, MEJORAS_POR_DEFECTO as M
B = "/Volumes/HumanDev/ANDA/"
if __name__ == "__main__":
    C = cfg(M, .33); V = {"d2ee535": {}, "actual": C}
    for m in (45., 60., 90.): V[f"duda hasta {m:.0f}"] = dict(C, heading_head_doubt_max_deg=m)
    V |= {"duda hasta 60 conj 0": dict(C, heading_head_doubt_max_deg=60., heading_head_joint_dev_deg=0.), "solo conj": dict(C, heading_head_doubt_s=0.), "duda .5 hasta 60": dict(C, heading_head_doubt_max_deg=60., heading_head_doubt_s=.5), "rumbo, mirada .55": dict(C, gaze_small_turn_deg=0.), "mirada<50 .9, hasta 60": dict(C, gaze_small_turn_deg=50., gaze_small_hold_s=.9, heading_head_doubt_max_deg=60.)}
    L = sorted(sum((glob.glob(B + x + "/session_*") for x in ("ANDA-V034-Recordings", "ANDA-V036-Recordings", "ANDA-RobustHeading-Recordings", "Arduino Recordings")), []))
    H = [s for s in map(good, L) if s]
    with X(5) as ex:
        for n, S in (("14-DIC", [s for s in sessions() if not s.stairs]), ("MAC", [s for s in H if s.who == "Mac"]), ("UNOQ", [s for s in H if s.who == "UNOQ"])): print(n); table(S, V, ex)
