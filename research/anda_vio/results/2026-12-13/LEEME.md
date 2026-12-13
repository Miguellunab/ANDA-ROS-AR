# Barridos de la consolidación (13 dic 2026)

Copia de los `summary.md` de `Cache/vio/runs/final/` (las corridas completas, con `engine.jsonl`, quedan fuera de Git). Ryzen 7 5700, simulador ×2, 4 corridas en paralelo con un núcleo cada una, 2 repeticiones por celda.

| Archivo | Variante |
|---|---|
| `base.md` | Lite tras fusionar unoq (punto de partida) |
| `vi.md` | Primera versión del arranque en movimiento (`vi`) y con `lost_reset_s=3` (`vils3`, descartada) |
| `vi4.md` | Arranque en movimiento solo con movimiento claro y límite de sesgo de 0,3 rad/s |
| `vi5.md` | **Versión final** (criterio de quietud por desplazamiento visual) |
| `abl.md` | Ablaciones sobre vi4: sin detección de poses dudosas (`nosus`) y sin arranque en movimiento (`novi`) |

Reproducir una fila: `sweep.py NOMBRE -v var@lite: --data room1,room2,room3,room5,mh01,room2+faults,mh01+faults --reps 2 --jobs 4 --root runs/final` con los datasets de `research/vio_lab/fetch.sh`.
