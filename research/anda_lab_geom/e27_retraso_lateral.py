"""Cuánto se mueven las líneas sobre el piso, de lado y de frente, si la predicción del render no iguala el retraso real (gafas incluidas).
Predicción como en lite_pose: posición con velocidad y giro constantes. También: error propio de la predicción con retraso conocido."""
import sys, json, numpy as np
from banco import OUT, Session, jl
from e2_estereo import qmat
def main(n):
    d = OUT / "fisicas/sesiones" / n; s = Session(d); m = [r for r in jl(d / "motor.jsonl") if r.get("k") == "p" and r["valid"]]; t = np.array([r["t"] for r in m]) * 1e-9; p = np.array([r["p"] for r in m]); R = np.array([qmat(r["q"]) for r in m])
    lt = np.array([x["mono_ns"] for x in s.lines]) * 1e-9; vis = np.array([bool(x["quads"]) for x in s.lines]); hh = np.array([x.get("h_above_floor_m") or np.nan for x in s.lines], float)
    g = np.arange(t[0] + 1, t[-1] - 1, 1 / 60.); g = g[vis[np.clip(np.searchsorted(lt, g) - 1, 0, None)]]; i = np.searchsorted(t, g); ok = np.abs(t[np.minimum(i, len(t) - 1)] - g) < .01; g, i = g[ok], i[ok]
    v = np.array([(p[a] - p[b]) / (t[a] - t[b]) for a, b in zip(i, np.maximum(0, i - 8))]); walk = np.convolve(np.hypot(*v[:, :2].T), np.ones(30) / 30, "same") > .25; h = np.interp(g, lt[np.isfinite(hh)], hh[np.isfinite(hh)])
    # rayo central de la imagen: punto del piso que se mira; se compara dónde cae con la pose vieja y con la actual
    def floor(R, p, h): f = -R[:, :, 1]; k = h / np.maximum(-f[:, 2], .2); return p[:, :2] + f[:, :2] * k[:, None]
    J = lambda dt: np.minimum(np.searchsorted(t, g + dt), len(t) - 1)
    l = np.cross(np.cross(R[i][:, :, 0], [0, 0, 1.]), [0, 0, 1.])[:, :2]; l /= np.linalg.norm(l, axis=1)[:, None]; fw = np.c_[-l[:, 1], l[:, 0]]; pd = np.degrees(np.arcsin(np.clip(R[i][:, 2, 1], -1, 1))); use = (pd > 40) & (pd < 85)
    for nm, w in (("andando", walk & use), ("parado", ~walk & use)):
        print(n[11:], nm, f"{w.sum()} cuadros, inclinación med {np.median(pd[w]):.0f}°")
        for dt in (.01, .02, .03):
            j = J(dt); A = floor(R[i], p[i], h); B = floor(R[j], p[j], h); D = B - A; a = (D * l).sum(1)[w] * 100; b = (D * fw).sum(1)[w] * 100; b = b - 0
            q = lambda x: f"med {np.median(abs(x)):.1f} p90 {np.percentile(abs(x),90):.1f}"
            print(f"   {1e3*dt:.0f} ms de desfase: de lado {q(a)} cm | de frente {q(b)} cm")
main(sys.argv[1])
