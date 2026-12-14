"""Pipeline de visión completo en un solo programa.

Cámara -> HSV/gris -> ArUco + color + forma -> ventana con las detecciones.

Controles en la ventana:
  p  guardar los umbrales actuales en thresholds.yaml
  q  salir
"""
from pathlib import Path

import cv2 as cv
import yaml

from detectores import (
    _crear_detector_aruco,
    detectar_aruco,
    detectar_color,
    detectar_formas,
    mascara_hsv,
)

CARPETA = Path(__file__).resolve().parent
ARCHIVO_CONFIG = CARPETA / 'thresholds-vision.yaml'

VENTANA = 'Vision'

if __name__ == '__main__':
    main()

VENTANA_MASCARA = 'Mascara'

# Color de dibujo (BGR) por fuente de detección
COLORES = {'aruco': (255, 0, 0), 'color': (0, 165, 255), 'shape': (255, 0, 255)}

# (clave en el YAML, etiqueta de la trackbar, máximo)
CLAVES_HSV = [
    ('hmin', 'H min', 179), ('hmax', 'H max', 179),
    ('smin', 'S min', 255), ('smax', 'S max', 255),
    ('vmin', 'V min', 255), ('vmax', 'V max', 255),
]

def detectar_objetos(frame, umbrales, config, detectar_marcadores):
    """Devuelve (lista de (x0, y0, x1, y1, fuente, texto), mascara). Sin GUI."""
    hsv = cv.cvtColor(frame, cv.COLOR_BGR2HSV)
    gris = cv.cvtColor(frame, cv.COLOR_BGR2GRAY)
    mask = mascara_hsv(hsv, umbrales)

    objetos = []
    for x0, y0, x1, y1, id_marcador in detectar_aruco(detectar_marcadores, gris):
        objetos.append((x0, y0, x1, y1, 'aruco', str(id_marcador)))
    for det in detectar_color(mask, config['area_min'], config['label']):
        objetos.append((*det[:4], 'color', det[4]))
    for det in detectar_formas(mask, config['area_min'], config['circularidad_min']):
        objetos.append((*det[:4], 'shape', det[4]))
    return objetos, mask


def cargar_config():
    with open(ARCHIVO_CONFIG) as f:
        return yaml.safe_load(f)


def guardar_config(config):
    with open(ARCHIVO_CONFIG, 'w') as f:
        yaml.safe_dump(config, f, sort_keys=False)
    print(f'Umbrales guardados en {ARCHIVO_CONFIG}')


def crear_trackbars(config):
    for clave, etiqueta, maximo in CLAVES_HSV:
        cv.createTrackbar(etiqueta, VENTANA, config[clave], maximo, lambda _: None)


def leer_umbrales():
    return {clave: cv.getTrackbarPos(etiqueta, VENTANA) for clave, etiqueta, _ in CLAVES_HSV}

def dibujar(frame, deteccion, fuente, texto):
    x0, y0, x1, y1 = deteccion[:4]
    color = COLORES[fuente]
    cv.rectangle(frame, (x0, y0), (x1, y1), color, 2)
    cv.putText(frame, f'{fuente}:{texto}', (x0, max(y0 - 6, 12)),
               cv.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)


def main():
    config = cargar_config()
    cap = cv.VideoCapture(config['camera_id'])
    cap.set(cv.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv.CAP_PROP_FRAME_HEIGHT, 480)
    
    if not cap.isOpened():
        raise RuntimeError(f"No se pudo abrir la cámara {config['camera_id']}")

    detectar_marcadores = _crear_detector_aruco()

    cv.namedWindow(VENTANA, cv.WINDOW_NORMAL)
    cv.namedWindow(VENTANA_MASCARA, cv.WINDOW_NORMAL)
    crear_trackbars(config)

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                print('Frame no disponible; saliendo.')
                break

            hsv = cv.cvtColor(frame, cv.COLOR_BGR2HSV)
            gris = cv.cvtColor(frame, cv.COLOR_BGR2GRAY)

            umbrales = leer_umbrales()
            mask = mascara_hsv(hsv, umbrales)

            for x0, y0, x1, y1, id_marcador in detectar_aruco(detectar_marcadores, gris):
                dibujar(frame, (x0, y0, x1, y1), 'aruco', str(id_marcador))

            for det in detectar_color(mask, config['area_min'], config['label']):
                dibujar(frame, det[:4], 'color', det[4])

            for det in detectar_formas(mask, config['area_min'], config['circularidad_min']):
                dibujar(frame, det[:4], 'shape', det[4])

            cv.imshow(VENTANA, frame)
            cv.imshow(VENTANA_MASCARA, mask)

            tecla = cv.waitKey(1) & 0xFF
            if tecla == ord('q'):
                break
            if tecla == ord('p'):
                config.update(umbrales)
                guardar_config(config)
    finally:
        cap.release()
        cv.destroyAllWindows()


if __name__ == '__main__':
    main()
