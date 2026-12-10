# Barrido del estimador de rumbo (tramos sanos de todas las grabaciones)

| Variante | Marcha min | Realin./min | Innecesarias/min | Vaivenes/min | Error rms ° | Giros | Resp. mediana s | Resp. p90 s |
|---|---|---|---|---|---|---|---|---|
| legacy (ventana 0.45 s) | 7.5 | 28.8 | 3.73 | 12.0 | 28.9 | 86 | 0.76 | 3.73 |
| gait_cycle previo (sin guardas) | 7.5 | 27.07 | 1.6 | 6.27 | 30.9 | 86 | 0.88 | 2.86 |
| gait_cycle + guardas (nuevo) | 7.5 | 26.14 | 1.2 | 5.47 | 30.9 | 86 | 0.94 | 2.77 |
| guardas + apoyo de cabeza 18 grados | 7.5 | 32.54 | 4.4 | 9.07 | 30.3 | 86 | 0.99 | 2.77 |
| guardas + umbral fino 20 grados | 7.5 | 30.27 | 2.93 | 7.73 | 30.1 | 86 | 0.98 | 2.81 |
| guardas + confirmacion 0.25 s | 7.5 | 26.27 | 1.2 | 5.6 | 30.8 | 86 | 0.94 | 2.77 |
| guardas + k_sigma 2.0 | 7.5 | 26.8 | 1.33 | 6.13 | 30.6 | 86 | 0.93 | 2.64 |
