import cv2 as cv
import numpy as np

NARANJA_BAJO = np.array([5, 120, 120], dtype=np.uint8)
NARANJA_ALTO = np.array([25, 255, 255], dtype=np.uint8)
AREA_MINIMA = 500  # píxeles; descarta ruido

cap = cv.VideoCapture(2)
if not cap.isOpened():
    raise RuntimeError("No se pudo abrir la cámara 2")

kernel = np.ones((5, 5), np.uint8)

try:
    while True:
        ret, frame = cap.read()
        if not ret:
            break

        hsv = cv.cvtColor(frame, cv.COLOR_BGR2HSV)
        mask = cv.inRange(hsv, NARANJA_BAJO, NARANJA_ALTO)

        # Quita ruido pequeño y rellena huecos dentro del objeto
        mask = cv.morphologyEx(mask, cv.MORPH_OPEN, kernel)
        mask = cv.morphologyEx(mask, cv.MORPH_CLOSE, kernel)

        # OpenCV 4 devuelve (contornos, jerarquía); en OpenCV 3 devuelve 3 valores
        contornos, _ = cv.findContours(mask, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)

        for c in contornos:
            if cv.contourArea(c) < AREA_MINIMA:
                continue
            x, y, w, h = cv.boundingRect(c)
            cv.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 3)

            # Centroide: el punto que usaría un controlador
            M = cv.moments(c)
            if M["m00"] != 0:
                cx, cy = int(M["m10"] / M["m00"]), int(M["m01"] / M["m00"])
                cv.circle(frame, (cx, cy), 5, (0, 0, 255), -1)

        cv.imshow("Frame", frame)
        cv.imshow("Mascara", mask)  # útil para calibrar
        if cv.waitKey(1) & 0xFF == ord('q'):
            break
finally:
    cap.release()
    cv.destroyAllWindows()