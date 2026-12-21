"""Rumbo en grabaciones históricas (9–11 dic, otros motores de pose: Carina en Mac y UNO Q): datos jamás usados al ajustar."""
import json, glob
from pathlib import Path
from e8_rumbo import *
from banco import jl, sessions
class Hist:
    def __init__(self, d):
        self.d = Path(d); self.name = self.d.name; self.hms = self.name[-11:]; self.who = "Mac" if "ANDA-" in d else "UNOQ"; self.stairs = False
        self.poses = jl(self.d / "poses.jsonl"); self.states = [s for s in jl(self.d / "states.jsonl")]
        self.poses = [p for p in self.poses if p.get("imu_agg") and p.get("imu")]
        self.T0 = self.states[0]["mono_ns"] * 1e-9; self.arm = self.T0 + 2; self.flat_end = 1e12; self.H = 1.62; self.calib = CAL
CAL = sessions(["14-41"])[0].calib
def good(d):
    try: s = Hist(d); return s if len(s.poses) > 900 and len(s.states) > 900 else None
    except Exception as e: print("omitida", d[-30:], repr(e)[:80]); return None
if __name__ == "__main__":
    B = "/Volumes/HumanDev/ANDA/"; L = sorted(glob.glob(B + "ANDA-V034-Recordings/session_*") + glob.glob(B + "ANDA-V036-Recordings/session_*") + glob.glob(B + "ANDA-RobustHeading-Recordings/session_*") + glob.glob(B + "Arduino Recordings/session_*"))
    S = [s for s in map(good, L) if s]; print(len(S), "sesiones", sum(len(s.states) for s in S) / 30 / 60, "min aprox")
    from e11_candidata import cfg, MEJORAS_POR_DEFECTO as M
    V = {"d2ee535": {}, "candidata": cfg(M, .33)}
    for w in ("Mac", "UNOQ"):
        print(w)
        with X(4) as ex: table([s for s in S if s.who == w], V, ex)
