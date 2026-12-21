"""Referencia de pasos por cámara: punta de cada zapato en el suelo (vista cenital) cuadro a cuadro.

Salida por toma: Results/marcha-20261216/pies/<toma>.json con apoyos {t, lado, xy, adelante, calidad}."""
import sys
from suelo import *
PX = 200; ADE = 1.0; ATR = -.05; LAT = .36      # m
FW = np.arange(ADE, ATR, -1/PX); LA = np.arange(LAT, -LAT, -1/PX)   # fila 0 = más adelante; columna 0 = izquierda

def rumbo_tramo(T, tt):
    i = np.interp(tt, T.g, np.arange(len(T.g))); a, b = int(max(0, i-90)), int(min(len(T.g)-1, i+90)); d = T.Pg[b] - T.Pg[a]
    return np.arctan2(d[1], d[0]) if np.hypot(*d) > .2 else None

def cenital(T, tt, im, r, alto=.04):
    R, p = T.en(tt); f = np.array([np.cos(r), np.sin(r)]); l = np.array([-f[1], f[0]])
    X = p[:2] + FW[:, None, None]*f + LA[None, :, None]*l; X = np.dstack([X, np.full(X.shape[:2], T.zs(tt) + alto)])
    u, v = proyectar(X, R, p); ok = (u > 2) & (v > 2) & (u < 637) & (v < 477)
    return cv2.remap(im, u, v, cv2.INTER_LINEAR, borderValue=0), ok, p[:2], f, l

def puntas(b, ok):
    """Zapatos: manchas muy oscuras frente al suelo local que llegan desde abajo. Devuelve [(adelante, lateral, calidad)]."""
    g = cv2.GaussianBlur(b, (0, 0), 1.2).astype(np.float32); m = np.where(ok, g, np.nan); piso = np.nanmedian(m[:140]) if ok[:140].any() else 0
    if piso < 18: return []
    loc = cv2.blur(g, (61, 61)); osc = ((g < .42*np.maximum(loc, .6*piso)) | (g < .22*piso)) & ok
    osc = cv2.morphologyEx(osc.astype(np.uint8), cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9)))
    n, lab, st, _ = cv2.connectedComponentsWithStats(osc); r = []
    for k in range(1, n):
        x, y, w, h, a = st[k]
        if y + h < len(FW) - 45 or a < 250: continue        # debe llegar a menos de 18 cm de los pies
        # columnas: cada pico hacia delante dentro de la mancha es una punta
        top = np.where((lab[y:y+h, x:x+w] == k).any(0), (lab[y:y+h, x:x+w] == k).argmax(0) + y, 10**6).astype(float)
        s = np.convolve(np.pad(top, 4, "edge"), np.ones(9)/9, "valid")
        for j in range(len(s)):
            v = s[max(0, j-14):j+15]
            if s[j] == v.min() and s[j] < len(FW) - 8 and (not r or abs(r[-1][3] - (x+j)) > 14):
                i0 = int(min(len(FW)-1, s[j] + 12)); fila = lab[i0] == k; c = x + j; a0 = c
                while a0 > 0 and fila[a0-1]: a0 -= 1
                a1 = c
                while a1 < len(fila)-1 and fila[a1+1]: a1 += 1
                an = (a1 - a0 + 1)/PX                        # ancho a 6 cm de la punta: un zapato mide 6–12 cm
                if .035 <= an <= .15: r.append((FW[int(s[j])], LA[min(len(LA)-1, c)], an, c))
    return [q[:3] for q in r if q[0] < .75 and abs(q[1]) < .32]

def seguir(T):
    L = []
    for tt, _, jpg, _ in cuadros(T.s):
        if not T.t[0] < tt < T.t[-1] or np.interp(tt, T.g, T.v) < .08: continue
        r = rumbo_tramo(T, tt)
        if r is None: continue
        b, ok, o, f, l = cenital(T, tt, cv2.imdecode(np.frombuffer(jpg, np.uint8), 0), r)
        for a, la, an in puntas(b, ok): L.append((tt, a, la, an, *(o + a*f + la*l), r))
    return np.array(L)

def apoyos(L, radio=.055, minimo=3):
    """Un pie apoyado deja la punta quieta en el mundo durante varios cuadros: agrupa puntas por cercanía en el suelo."""
    G = []
    for x in L:
        for g in reversed(G):
            if x[0] - g[-1][0] > .35: continue
            if np.hypot(*(np.mean([q[4:6] for q in g[-3:]], 0) - x[4:6])) < radio: g.append(x); break
        else: G.append([x])
    A = []
    for g in G:
        g = np.array(g)
        if len(g) < minimo or g[:, 1].max() < .08: continue
        xy = np.median(g[:, 4:6], 0); A.append(dict(t=float(g[0, 0]), fin=float(g[-1, 0]), n=len(g), x=float(xy[0]), y=float(xy[1]),
                 adelante=float(g[:, 1].max()), lado="I" if np.median(g[:, 2]) > 0 else "D", lat=float(np.median(g[:, 2])), rumbo=float(g[0, 6]), disp=float(np.std(g[:, 4:6], 0).max())))
    return sorted(A, key=lambda a: a["t"])

if __name__ == "__main__":
    os.makedirs(OUT + "pies", exist_ok=True)
    for n, (d, s) in tomas().items():
        if not s or (len(sys.argv) > 1 and sys.argv[1] not in n) or motor(d) is None: continue
        T = Toma(n); L = seguir(T); np.save(OUT + f"pies/{n}.npy", L); A = apoyos(L) if len(L) else []
        json.dump(A, open(OUT + f"pies/{n}.json", "w")); print(f"{n[:60]:60s} puntas {len(L):5d} apoyos {len(A):4d} lados {''.join(a['lado'] for a in A)[:90]}", flush=True)
