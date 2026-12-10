"""Ensayo determinista de anclaje planar y sensibilidad métrica."""
import json
import math

import cv2
import numpy as np


def sensibilidad():
    altura = 1.60
    casos = []
    for distancia in (1.0, 2.0, 3.0, 5.0):
        angulo = math.atan2(altura, distancia)
        casos.append({
            "distancia_m": distancia,
            "error_por_altura_mas_5_cm_en_cm": round(100 * (0.05 / math.tan(angulo)), 2),
            "error_inclinacion_mas_1_grado_cm": round(
                100 * (altura / math.tan(angulo + math.radians(1)) - distancia), 2
            ),
        })
    return casos


def seguir(imagen0, imagen1, mascara, referencia_px, esperado_px):
    puntos0 = cv2.goodFeaturesToTrack(
        imagen0, maxCorners=300, qualityLevel=0.01, minDistance=9, mask=mascara
    )
    puntos1, estado1, _ = cv2.calcOpticalFlowPyrLK(imagen0, imagen1, puntos0, None)
    retorno, estado0, _ = cv2.calcOpticalFlowPyrLK(imagen1, imagen0, puntos1, None)
    error_retorno = np.linalg.norm((retorno - puntos0).reshape(-1, 2), axis=1)
    validos = estado1.ravel().astype(bool) & estado0.ravel().astype(bool)
    validos &= error_retorno < 1.0
    assert np.count_nonzero(validos) >= 4

    homografia, inliers = cv2.findHomography(puntos0[validos], puntos1[validos], cv2.RANSAC, 2.0)
    assert homografia is not None
    estimado_px = cv2.perspectiveTransform(referencia_px, homografia)
    errores = np.linalg.norm((estimado_px - esperado_px).reshape(-1, 2), axis=1)
    return {
        "pistas_validas": int(validos.sum()),
        "inliers": int(inliers.sum()),
        "error_mediano_extremos_px": round(float(np.median(errores)), 3),
        "error_p95_extremos_px": round(float(np.percentile(errores, 95)), 3),
    }


def anclaje():
    rng = np.random.default_rng(7)
    tamano = (640, 480)
    textura = np.full((480, 640), 70, dtype=np.uint8)
    for x, y in rng.integers((6, 6), (634, 474), size=(1200, 2)):
        cv2.circle(textura, (int(x), int(y)), 3, int(rng.integers(90, 130)), -1)

    esquinas = np.float32([[0, 0], [639, 0], [639, 479], [0, 479]])
    suelo0 = np.float32([[148, 205], [497, 205], [635, 474], [5, 474]])
    suelo1 = np.float32([[130, 186], [487, 201], [630, 468], [-20, 451]])
    vista0 = cv2.getPerspectiveTransform(esquinas, suelo0)
    vista1 = cv2.getPerspectiveTransform(esquinas, suelo1)
    imagen0 = cv2.warpPerspective(textura, vista0, tamano)
    imagen1 = cv2.warpPerspective(textura, vista1, tamano)

    extremos = np.float32(
        [[x, y] for y in (100, 190, 280, 370, 430) for x in (185, 455)]
    ).reshape(-1, 1, 2)
    referencia_px = cv2.perspectiveTransform(extremos, vista0)
    esperado_px = cv2.perspectiveTransform(extremos, vista1)
    limpio = seguir(imagen0, imagen1, None, referencia_px, esperado_px)

    # Un segundo plano texturado ocupa gran parte de la escena y se mueve 5 píxeles a la derecha.
    textura_vertical = rng.integers(0, 256, (192, 555), dtype=np.uint8)
    textura_vertical = cv2.GaussianBlur(textura_vertical, (3, 3), 0.7)
    imagen0[4:196, 18:573] = textura_vertical
    imagen1[4:196, 23:578] = textura_vertical
    mascara = np.zeros_like(imagen0)
    cv2.fillConvexPoly(mascara, suelo0.astype(np.int32), 255)
    mascara = cv2.erode(mascara, np.ones((11, 11), dtype=np.uint8))
    sin_mascara = seguir(imagen0, imagen1, None, referencia_px, esperado_px)
    con_mascara = seguir(imagen0, imagen1, mascara, referencia_px, esperado_px)

    assert limpio["error_p95_extremos_px"] < 2
    assert con_mascara["error_p95_extremos_px"] < 2
    assert sin_mascara["error_mediano_extremos_px"] > 10
    return {
        "solo_suelo": limpio,
        "segundo_plano_sin_mascara": sin_mascara,
        "segundo_plano_con_mascara_suelo": con_mascara,
    }


if __name__ == "__main__":
    cv2.setNumThreads(1)
    cv2.setRNGSeed(7)
    resultado = {
        "opencv": cv2.__version__,
        "numpy": np.__version__,
        "altura_camara_m": 1.60,
        "sensibilidad_distancia": sensibilidad(),
        "anclaje_planar": anclaje(),
    }
    print(json.dumps(resultado, indent=2))
