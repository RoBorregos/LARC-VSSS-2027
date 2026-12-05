"""Detectores de visión: ArUco, color y forma.

Funciones puras: reciben una imagen y regresan resultados. No dependen de ROS.
"""
import numpy as np
import cv2 as cv

# Diccionario del reglamento VSSS y IDs de marcadores permitidos
DICCIONARIO_ARUCO = cv.aruco.DICT_ARUCO_ORIGINAL
IDS_PERMITIDOS = {256, 272, 273, 955, 771, 939}

KERNEL = np.ones((5, 5), np.uint8)


def _crear_detector_aruco():
    """Devuelve una función detectar(gris) -> (corners, ids).

    Soporta la API nueva (OpenCV >= 4.7) y la vieja (4.6, la de ROS 2 Jazzy).
    """
    if hasattr(cv.aruco, "ArucoDetector"):
        dic = cv.aruco.getPredefinedDictionary(DICCIONARIO_ARUCO)
        detector = cv.aruco.ArucoDetector(dic, cv.aruco.DetectorParameters())

        def detectar(gris):
            corners, ids, _ = detector.detectMarkers(gris)
            return corners, ids
    else:
        dic = cv.aruco.Dictionary_get(DICCIONARIO_ARUCO)
        params = cv.aruco.DetectorParameters_create()

        def detectar(gris):
            corners, ids, _ = cv.aruco.detectMarkers(gris, dic, parameters=params)
            return corners, ids
    return detectar


def detectar_aruco(detector, gris):
    """Regresa lista de (x0, y0, x1, y1, id) solo para IDs permitidos."""
    corners, ids = detector(gris)
    resultados = []
    if ids is None:
        return resultados
    for esquinas, marcador_id in zip(corners, ids.flatten()):
        if int(marcador_id) not in IDS_PERMITIDOS:
            continue
        pts = esquinas.reshape(4, 2)
        x0, y0 = pts.min(axis=0)
        x1, y1 = pts.max(axis=0)
        resultados.append((int(x0), int(y0), int(x1), int(y1), int(marcador_id)))
    return resultados


def mascara_hsv(hsv, umbrales):
    """Máscara binaria con limpieza morfológica (quita ruido y rellena huecos)."""
    bajo = np.array([umbrales['hmin'], umbrales['smin'], umbrales['vmin']], np.uint8)
    alto = np.array([umbrales['hmax'], umbrales['smax'], umbrales['vmax']], np.uint8)
    mask = cv.inRange(hsv, bajo, alto)
    mask = cv.morphologyEx(mask, cv.MORPH_OPEN, KERNEL)
    return cv.morphologyEx(mask, cv.MORPH_CLOSE, KERNEL)


def contornos_externos(mask):
    contornos, _ = cv.findContours(mask, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)
    return contornos


def clasificar_forma(contorno, circularidad_min):
    """Devuelve 'cuadrado', 'circulo' o None según la forma del contorno."""
    perimetro = cv.arcLength(contorno, True)
    if perimetro == 0:
        return None
    area = cv.contourArea(contorno)

    # Cuadrado: 4 vértices tras aproximar el polígono, convexo y con lados parecidos
    aprox = cv.approxPolyDP(contorno, 0.04 * perimetro, True)
    if len(aprox) == 4 and cv.isContourConvex(aprox):
        _, _, w, h = cv.boundingRect(aprox)
        if h > 0 and 0.8 <= w / h <= 1.25:
            return 'cuadrado'

    # Círculo: circularidad 4πA/P² cercana a 1 (un cuadrado perfecto da ~0.785)
    circularidad = 4 * np.pi * area / (perimetro ** 2)
    if circularidad >= circularidad_min:
        return 'circulo'
    return None


def detectar_color(mask, area_min, etiqueta):
    """Regresa lista de (x0, y0, x1, y1, etiqueta) para cada objeto de color."""
    resultados = []
    for c in contornos_externos(mask):
        if cv.contourArea(c) >= area_min:
            x, y, w, h = cv.boundingRect(c)
            resultados.append((x, y, x + w, y + h, etiqueta))
    return resultados


def detectar_formas(mask, area_min, circularidad_min):
    """Regresa lista de (x0, y0, x1, y1, forma) para cada forma reconocida."""
    resultados = []
    for c in contornos_externos(mask):
        if cv.contourArea(c) < area_min:
            continue
        forma = clasificar_forma(c, circularidad_min)
        if forma is not None:
            x, y, w, h = cv.boundingRect(c)
            resultados.append((x, y, x + w, y + h, forma))
    return resultados
