# Salud del tracker: resultados offline

## Sesiones fisicas

| Sesion | Duracion s | Primera perdida s | Perdido % | Oculto extra por guarda % | Episodios |
|---|---|---|---|---|---|
| V033/261209_114823 | 83.4 | 35.2 | 25.9 | 2.8 | 0.0s DEGRADED; 57.3s RECOVERED |
| V033/261209_120354 | 48.4 | 35.4 | 27.0 | 1.7 | 34.6s DEGRADED |
| V033/261209_120707 | 109.2 | None | 0.0 | 2.4 | 100.4s DEGRADED; 103.1s RECOVERED |
| V034/261209_161436 (limpia) | 38.0 | None | 0.0 | 0.0 | - |
| V034/261209_161855 | 35.2 | 25.7 | 26.9 | 0.0 | 25.7s DEGRADED |
| V034/261210_081807 (limpia) | 42.1 | None | 0.0 | 0.0 | - |
| V034/261210_081917 | 49.4 | 2.0 | 14.1 | 0.0 | 0.0s DEGRADED |
| V034/261210_090021 (limpia) | 47.5 | None | 0.0 | 0.0 | - |
| V034/261210_090137 | 58.6 | 2.0 | 19.0 | 0.3 | 0.0s DEGRADED |
| V034/261210_093711 | 43.4 | 41.0 | 5.8 | 1.9 | 40.1s DEGRADED |
| V034/261210_101643 | 72.6 | 43.9 | 7.4 | 5.9 | 43.5s DEGRADED; 46.1s RECOVERED; 48.4s DEGRADED; 55.5s RECOVERED |
| V034/261210_101825 | 77.2 | 36.8 | 2.6 | 4.2 | 0.0s DEGRADED; 36.7s RECOVERED; 36.8s DEGRADED; 39.6s RECOVERED |
| RobustHeading/261210_140707 | 63.5 | 49.1 | 22.7 | 15.0 | 23.4s DEGRADED; 25.5s RECOVERED; 34.5s DEGRADED; 41.4s RECOVERED; 48.6s DEGRADED |

## Inyeccion de fallos sobre sesiones limpias

| Sesion | Escenario | Resultado |
|---|---|---|
| 261209_161436 | control (sin fallo) | {'false_alarms': 0} |
| 261209_161436 | deriva vertical 0.35 m/s x 3 s | {'detected_after_s': 0.98, 'recovered_after_s': 4.41, 'height_guard_m': 2.18, 'height_noguard_m': 2.94, 'target_height_m': 2.15} |
| 261209_161436 | salto de pose 0.6 m | {'detected_after_s': -0.01, 'recovered_after_s': 1.68, 'height_guard_m': 2.14, 'height_noguard_m': 1.89, 'target_height_m': 2.15} |
| 261209_161436 | rafaga de velocidad 2.5 m/s x 1.5 s | {'detected_after_s': 0.45, 'recovered_after_s': 3.0, 'height_guard_m': 2.16, 'height_noguard_m': 1.89, 'target_height_m': 2.15} |
| 261209_161436 | perdida 2.5 s + marco nuevo girado +70 deg | {'heading_err_guard_deg': 1.4, 'heading_err_noguard_deg': 6.3, 'how': 'episodio=3.7s marco=nuevo mirada (hueco 4.4s, rumbo previo a 82deg) suelo -2.35->-2.45 H=2.15m'} |
| 261209_161436 | perdida 2.5 s + marco nuevo girado -110 deg | {'heading_err_guard_deg': 1.4, 'heading_err_noguard_deg': 6.3, 'how': 'episodio=3.7s marco=nuevo mirada (hueco 4.4s, rumbo previo a 82deg) suelo -2.35->-2.45 H=2.15m'} |
| 261210_081807 | control (sin fallo) | {'false_alarms': 0} |
| 261210_081807 | deriva vertical 0.35 m/s x 3 s | {'detected_after_s': 1.18, 'recovered_after_s': 4.32, 'height_guard_m': 2.14, 'height_noguard_m': 3.22, 'target_height_m': 2.15} |
| 261210_081807 | salto de pose 0.6 m | {'detected_after_s': 0.03, 'recovered_after_s': 1.71, 'height_guard_m': 2.18, 'height_noguard_m': 2.17, 'target_height_m': 2.15} |
| 261210_081807 | rafaga de velocidad 2.5 m/s x 1.5 s | {'detected_after_s': 0.49, 'recovered_after_s': 3.0, 'height_guard_m': 2.15, 'height_noguard_m': 2.17, 'target_height_m': 2.15} |
| 261210_081807 | perdida 2.5 s + marco nuevo girado +70 deg | {'heading_err_guard_deg': 8.3, 'heading_err_noguard_deg': 62.0, 'how': 'episodio=3.7s marco=nuevo mirada (hueco 4.4s, rumbo previo a 54deg) suelo -2.16->-2.17 H=2.15m'} |
| 261210_081807 | perdida 2.5 s + marco nuevo girado -110 deg | {'heading_err_guard_deg': 8.3, 'heading_err_noguard_deg': 62.0, 'how': 'episodio=3.7s marco=nuevo mirada (hueco 4.4s, rumbo previo a 54deg) suelo -2.16->-2.17 H=2.15m'} |
| 261210_090021 | control (sin fallo) | {'false_alarms': 0} |
| 261210_090021 | deriva vertical 0.35 m/s x 3 s | {'detected_after_s': 1.11, 'recovered_after_s': 4.25, 'height_guard_m': 2.14, 'height_noguard_m': 3.33, 'target_height_m': 2.15} |
| 261210_090021 | salto de pose 0.6 m | {'detected_after_s': 0.03, 'recovered_after_s': 1.21, 'height_guard_m': 2.17, 'height_noguard_m': 2.28, 'target_height_m': 2.15} |
| 261210_090021 | rafaga de velocidad 2.5 m/s x 1.5 s | {'detected_after_s': 0.52, 'recovered_after_s': 2.93, 'height_guard_m': 2.15, 'height_noguard_m': 2.28, 'target_height_m': 2.15} |
| 261210_090021 | perdida 2.5 s + marco nuevo girado +70 deg | {'heading_err_guard_deg': 2.6, 'heading_err_noguard_deg': 16.9, 'how': 'episodio=3.7s marco=nuevo mirada (hueco 4.3s, rumbo previo a 153deg) suelo -2.12->-2.08 H=2.15m'} |
| 261210_090021 | perdida 2.5 s + marco nuevo girado -110 deg | {'heading_err_guard_deg': 2.6, 'heading_err_noguard_deg': 16.9, 'how': 'episodio=3.7s marco=nuevo mirada (hueco 4.3s, rumbo previo a 153deg) suelo -2.12->-2.08 H=2.15m'} |
