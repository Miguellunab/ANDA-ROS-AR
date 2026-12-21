"""Vista cenital del suelo a partir de la cámara izquierda y la pose del motor."""
import sys
from comun import *
K = np.array([232.3267957, 231.9951451, 327.3745138, 248.9407089]); D = np.array([0.01171610279, -0.0003634849853, 0.003902234773, -0.004086087854])
T = np.array([[-0.983232, -0.181122, -0.021221, 0.05699], [0.018773, 0.015221, -0.999708, -0.000738], [0.181392, -0.983343, -0.011566, -0.009512]])

def proyectar(X, R, p):
    """Puntos del mundo (...,3) -> pixeles; R cuerpo->mundo, p posición de la IMU."""
    c = ((X - p) @ R) @ T[:, :3].T + T[:, 3]
    r = np.hypot(c[..., 0], c[..., 1]); th = np.arctan2(r, c[..., 2])
    f = th * (1 + D[0]*th**2 + D[1]*th**4 + D[2]*th**6 + D[3]*th**8) / np.maximum(r, 1e-9)
    u = K[0]*f*c[..., 0] + K[2]; v = K[1]*f*c[..., 1] + K[3]
    bad = th > 1.45; u = np.where(bad, -1, u); v = np.where(bad, -1, v); return u.astype(np.float32), v.astype(np.float32)

class Toma:
    def __init__(s, n):
        s.n = n; s.d, s.s = tomas()[n]; s.t, s.p, s.q = motor(s.d)
        L = [x for x in jl(s.d + "/lines.jsonl") if x.get("h_above_floor_m")]
        tl = np.array([x["mono_ns"] for x in L]) * 1e-9; h = np.array([x["h_above_floor_m"] for x in L])
        z = np.interp(tl, s.t, s.p[:, 2]) - h; k = tl > s.t[0] + 4 if (tl > s.t[0] + 4).sum() > 20 else tl > 0
        s.zs = lambda tt: np.interp(tt, tl[k], z[k])
        g = np.arange(s.t[0], s.t[-1], .01); P = np.stack([np.interp(g, s.t, s.p[:, i]) for i in (0, 1)], 1)
        w = np.hanning(81); w /= w.sum(); P = np.stack([np.convolve(np.pad(P[:, i], 40, "edge"), w, "valid") for i in (0, 1)], 1)
        v = np.gradient(P, .01, axis=0); s.g, s.v = g, np.hypot(*v.T); s.S = np.cumsum(s.v) * .01
        s.Pg = P; mv = s.v > .15; s.dir = np.unwrap(np.arctan2(v[:, 1], v[:, 0])[mv]) if mv.any() else None
        s.gd = g[mv]
    def en(s, tt):
        i = min(np.searchsorted(s.t, tt), len(s.t) - 1); return qmat(s.q[i]), s.p[i]
    def rumbo(s, tt): return np.interp(tt, s.gd, s.dir)

def kimografo(T, t0, t1, out, ancho=.22, res=.01, alto=5):
    """Eje x: distancia sobre la recta media del tramo; eje y: tiempo (hacia abajo). Mínimo lateral = zapato oscuro."""
    a = [np.interp(t0, T.g, T.Pg[:, i]) for i in (0, 1)]; b = [np.interp(t1, T.g, T.Pg[:, i]) for i in (0, 1)]
    a, b = np.array(a), np.array(b); L = np.linalg.norm(b - a); f = (b - a) / L; l = np.array([-f[1], f[0]])
    xs = np.arange(-.2, L + 1.2, res); ys = np.arange(-ancho, ancho, res); filas = []
    for tt, _, jpg, _ in cuadros(T.s):
        if tt < t0 or tt > t1: continue
        im = cv2.imdecode(np.frombuffer(jpg, np.uint8), 0); R, p = T.en(tt)
        X = a + xs[None, :, None]*f + ys[:, None, None]*l; X = np.dstack([X, np.full(X.shape[:2], T.zs(tt) + .03)])
        u, v = proyectar(X, R, p); bev = cv2.remap(im, u, v, cv2.INTER_LINEAR, borderValue=0)
        filas.append((tt, bev))
    return xs, ys, filas
