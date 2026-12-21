"""Compara detectores de pasos (solo pose del motor) con los apoyos vistos por cámara."""
import sys; from comun import *
sys.path.insert(0, A + "worktrees/agent-claude-anda-go/src/anda_ar_v03")
from anda_ar_v03.gait_cadence import GaitCadenceTracker
FS = 60.
def banda(x, lo, hi, fs=FS):
    n = len(x); m = int(4*fs); y = np.pad(x - x.mean(), m, "reflect"); F = np.fft.rfft(y); f = np.fft.rfftfreq(len(y), 1/fs)
    g = 1/np.sqrt(1 + (f/hi)**8); g = g*(1 - 1/np.sqrt(1 + (f/lo)**8)) if lo else g
    return np.fft.irfft(F*g, len(y))[m:m+n]
def picos(x, dmin, prom, fs=FS):
    """Máximos locales con prominencia >= prom y separados dmin s (gana el más alto)."""
    c = np.where((x[1:-1] > x[:-2]) & (x[1:-1] >= x[2:]))[0] + 1; r = []
    for i in c:
        l = i
        while l > 0 and x[l-1] <= x[i]: l -= 1
        h = i
        while h < len(x)-1 and x[h+1] <= x[i]: h += 1
        p = x[i] - max(x[l:i+1].min(), x[i:h+1].min())
        if p >= prom: r.append((x[i], i, p))
    ok = []
    for v, i, p in sorted(r, reverse=True):
        if all(abs(i - j) >= dmin*fs for j, _ in ok): ok.append((i, p))
    return sorted(ok)
def remuestrear(n):
    t, p, q = motor(tomas()[n][0]); g = np.arange(t[0], t[-1], 1/FS); P = np.stack([np.interp(g, t, p[:, i]) for i in range(3)], 1)
    B = np.stack([banda(P[:, i], 0, .45) for i in (0, 1)], 1); V = np.gradient(B, 1/FS, axis=0); v = np.hypot(*V.T)
    S = np.stack([banda(P[:, i], 0, .25) for i in (0, 1)], 1); D = np.gradient(S, 1/FS, axis=0); nD = np.maximum(np.hypot(*D.T), .02); D = D/nD[:, None]
    lat = -P[:, 0]*0; R = P[:, :2] - S; lat = R[:, 1]*D[:, 0] - R[:, 0]*D[:, 1]; ade = (np.gradient(P[:, :2], 1/FS, axis=0)*D).sum(1)
    return dict(t=g, P=P, v=v, lat=lat, vade=ade, q=np.stack([np.interp(g, t, q[:, i]) for i in range(4)], 1))
def d_actual(s):
    tr = GaitCadenceTracker(60); r = []
    for i in range(len(s["t"])):
        e = tr.push_pose(s["t"][i], int(s["t"][i]*1e9), s["P"][i, 2], bool(s["v"][i] > .15), True, float(s["v"][i]))
        if e: r.append(e.t_s)
    return np.array(r)
def d_z(s, lo=.6, hi=2.2, prom=.004, dmin=.4, vmin=.12, signo=-1):
    x = signo*banda(s["P"][:, 2], lo, hi); return np.array([s["t"][i] for i, p in picos(x, dmin, prom) if s["v"][i] > vmin])
def d_lat(s, lo=.25, hi=1.2, prom=.008, dmin=.4, vmin=.12):
    x = banda(s["lat"], lo, hi); return np.sort([s["t"][i] for sg in (1, -1) for i, p in picos(sg*x, dmin*1.5, prom) if s["v"][i] > vmin])
def d_vade(s, lo=.6, hi=2.2, prom=.04, dmin=.4, vmin=.12, signo=1):
    x = signo*banda(s["vade"], lo, hi); return np.array([s["t"][i] for i, p in picos(x, dmin, prom) if s["v"][i] > vmin])
def referencia(n):
    return json.load(open(OUT + f"pies/{n}.json"))
def pares(R):
    return [(a, b) for a, b in zip(R, R[1:]) if a["lado"] != b["lado"] and .45 < b["t"] - a["t"] < 1.7]
def puntuar(det, R):
    """Entre dos apoyos seguidos de pies distintos debe haber exactamente un paso detectado por ciclo."""
    c = [((det > a["t"]) & (det <= b["t"])).sum() for a, b in pares(R)]; return np.bincount(np.minimum(c, 3), minlength=4) if c else np.zeros(4, int)
DET = dict(actual=d_actual, z_min=d_z, z_max=lambda s: d_z(s, signo=1), lateral=d_lat, vel_max=d_vade, vel_min=lambda s: d_vade(s, signo=-1))
if __name__ == "__main__":
    tot = {}; fase = {}
    for n in sorted(tomas()):
        if not os.path.exists(OUT + f"pies/{n}.json"): continue
        R = referencia(n)
        if len(pares(R)) < 6 or "escalera" in n: continue
        s = remuestrear(n); quien = "P01" if ("Miguel" in n or "P01" in n) else n.split("_")[2]; lin = f"{n[5:48]:44s} pares {len(pares(R)):3d} "
        for k, f in DET.items():
            d = f(s); c = puntuar(d, R); tot.setdefault((quien, k), np.zeros(4, int)); tot[quien, k] += c; lin += f"{k} {100*c[1]/c.sum():3.0f} "
            if len(d): fase.setdefault((quien, k), []).extend([d[np.argmin(abs(d - a["t"]))] - a["t"] for a in R])
        print(lin)
    for (w, k), c in sorted(tot.items()): f = np.array(fase[w, k]); f = f[abs(f) < .45]; print(f"{w} {k:8s} 1 paso {100*c[1]/c.sum():3.0f}%  perdidos {100*c[0]/c.sum():3.0f}%  dobles {100*c[2:].sum()/c.sum():3.0f}%  desfase {np.median(f)*1e3:4.0f} ms (sd {f.std()*1e3:3.0f})  n={c.sum()}")
