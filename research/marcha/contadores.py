"""Los tres contadores de pasos frente a los apoyos vistos por cámara, y su coste de CPU (un núcleo)."""
import time
from filtro import *
sys.path.append(A + "worktrees/agent-claude-pruebas-oficina/research/anda_lab_adaptativo")
from cadencia_imu import ImuStepTracker
cpu = {"v0.3.4 (pose, en vivo)": 0., "IMU del adaptativo (en vivo)": 0., "anda-go (pose, al final)": 0.}; seg = 0.; C = conjunto(); D = {k: [] for k in cpu}
def medido(k, f):
    a = time.process_time(); r = f(); cpu[k] += time.process_time()-a; return np.asarray(r, float)
for n, s, R in C:
    I = imu(tomas()[n][1]); seg += I[-1, 0]-I[0, 0]; L = I[:, [0, 5, 6, 7]].tolist()
    def f_imu():
        t = ImuStepTracker(); return [e for e in (t.push_imu(*x) for x in L) if e]
    def f_go():
        import validar; return [x["t"] for x in validar.toma(n)["pasos"]]
    for k, f in zip(cpu, (lambda: d_actual(s), f_imu, f_go)): D[k].append((n, medido(k, f), R))
for k, v in D.items():
    for w in ("P01", "P02-P04", "todos"):
        z = [x for x in v if w == "todos" or (quien(x[0]) == "P01") == (w == "P01")]; c = sum(puntuar_tol(d, R) for _, d, R in z); e = []
        for _, d, R in z:
            for a, b in pares(R):   # cadencia local: intervalo del contador frente al de la cámara
                q = np.diff(d[(d > a["t"]-2.5) & (d < b["t"]+2.5)]); ref = [y["t"]-x["t"] for x, y in pares(R) if abs(x["t"]-a["t"]) < 2.5]
                q = q[(q > .34) & (q < 1.75)]
                if len(q) >= 2 and len(ref) >= 2: e.append(60/np.median(q) - 60/np.median(ref))
        e = np.array(e); print(f"{k:30s} {w:8s} bien {100*c[1]/c.sum():5.1f} %  perdidos {100*c[0]/c.sum():4.1f}  dobles {100*c[2:].sum()/c.sum():4.1f} | cadencia local: error mediano {np.median(abs(e)):.1f} pasos/min, p90 {np.percentile(abs(e), 90):.0f}")
    print(f"    CPU {cpu[k]:.2f} s para {seg:.0f} s de sesión = {100*cpu[k]/seg:.2f} % de un núcleo del Mac")
for n in tomas():
    if any(k in n for k in ("Estabilidad", "Rotacion-cabeza")) and tomas()[n][1]:
        t = ImuStepTracker(); print("quieto", n[17:45], "IMU", sum(bool(t.push_imu(*x)) for x in imu(tomas()[n][1])[:, [0, 5, 6, 7]].tolist()))
