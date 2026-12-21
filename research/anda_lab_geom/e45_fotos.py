"""Mosaico de cámaras de una sesión en instantes dados (s desde la primera pose del motor)."""
import sys
from e40_suelo import *
d = Path(sys.argv[1]); t0 = next(r["t"] for r in jl(d / "motor.jsonl") if r.get("k") == "p"); q = [float(x) for x in sys.argv[3].split(",")]; T = []
for t, L, R in frames("", 1, d / "sensores_1.bin"):
    x = (t - t0) * 1e-9
    if q and x >= q[0]:
        q.pop(0); c = cv2.cvtColor(np.hstack([L, R])[::2, ::2], cv2.COLOR_GRAY2BGR); cv2.putText(c, f"{x:.1f}s", (6, 22), 0, .7, (0, 255, 255), 2); T.append(c)
if len(T) % 2: T.append(T[-1] * 0)
cv2.imwrite(sys.argv[2], np.vstack([np.hstack(T[i:i + 2]) for i in range(0, len(T), 2)]))
