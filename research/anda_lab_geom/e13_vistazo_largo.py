"""Variantes del aval de la cabeza ante miradas laterales largas (60°, 3 s). heading_head_blend se evaluó y se retiró del
núcleo: las variantes con mezcla solo se pueden repetir en el commit 48625b9."""
from e10_vistazos import *
H = dict(P, heading_head_support=True, gaze_small_turn_deg=75., gaze_small_hold_s=1.2)
V = {"actual": H, "ventana 2": dict(H, heading_head_window_s=2.), "conj 0": dict(H, heading_head_joint_dev_deg=0.), "sin tirón": dict(H, heading_head_blend=0.), "conj0 sin tirón": dict(H, heading_head_blend=0., heading_head_joint_dev_deg=0.),
     "duda .5": dict(H, heading_head_doubt_s=.5), "v2 conj0": dict(H, heading_head_window_s=2., heading_head_joint_dev_deg=0.)}
if __name__ == "__main__":
    S = [s for s in sessions() if not s.stairs]
    with X(6) as ex:
        for k, v in V.items():
            Q = list(ex.map(one, [(s, v, 60, 3.) for s in S])); d = np.concatenate([q[1] for q in Q])
            J = []; [J.extend(judge(*run(s, v), s)) for s in ()]
            print(f"60° 3 s {k:18s} pista desviada >20°: {100*np.mean(d>20):4.1f} %  p90 {np.percentile(d,90):.0f}°  realineaciones {sum(q[2] for q in Q)} → {sum(q[3] for q in Q)}", flush=True)
    from e8_rumbo import table
    with X(6) as ex: table(S, V, ex)
