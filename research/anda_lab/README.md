# Análisis de ANDA LAB (sesiones del 14-dic)

Scripts que respaldan la «Versión rápida» de `docs/ANDA_LAB.md`. Leen las copias de las sesiones de Drive
en `/Volumes/HumanDev/ANDA/Results/anda-lab-20261214/sesiones` (rutas al principio de `load.py` y `banco.sh`).
Python del entorno pixi (numpy, cv2).

| Script | Qué mide |
|---|---|
| `load.py` | carga poses, IMU, estados y eventos; caché npz |
| `a1_timeline.py` | arranque: app, primera pose válida, núcleo listo, anclaje |
| `a2_stalls.py` | huecos en hilos (app y núcleo) frente a la validez del motor |
| `a3_jitter.py` | saltos de orientación/posición en cada actualización visual |
| `a4_traj.py` | trayectoria, deriva vertical, correcciones de relocalización, tramos de marcha |
| `a5_arranque.py` | inclinación y altura durante la espera inicial |
| `a6_giros.py` | velocidad angular de la cabeza y desplazamiento esperado por latencia |
| `a7_visibles.py` | % de tiempo con líneas tras anclar y huecos en los giros de 180° |
| `a8_gate_sim.py` | simula la compuerta de anclaje real (ArmGate) con parámetros viejos y nuevos |
| `banco.sh` + `a9_banco.py` | reproduce `sensores_1.bin` en el motor del UNO Q (`sync=1`) con variantes de argumentos y compara |

Conclusiones y números: `docs/ANDA_LAB.md`, sección «Versión rápida».
