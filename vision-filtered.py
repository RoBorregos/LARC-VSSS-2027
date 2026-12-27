import cv2 as cv
import numpy as np

# --- Calibración ---
CAMERA_ID = 0
MEDIAN_KSIZE = 7                          
MIN_AREA = 600
CIRCULATY_THRESHOLD = 0.7
PERIMETER_PERCENTAGE_THRESHOLD = 0.02
CALIB_WINDOW = "Calibracion HSV"

video = cv.VideoCapture(CAMERA_ID)


def nothing(_):
    pass


cv.namedWindow(CALIB_WINDOW)
cv.createTrackbar("H min", CALIB_WINDOW, 0, 179, nothing)
cv.createTrackbar("H max", CALIB_WINDOW, 179, 179, nothing)
cv.createTrackbar("S min", CALIB_WINDOW, 0, 255, nothing)
cv.createTrackbar("S max", CALIB_WINDOW, 255, 255, nothing)
cv.createTrackbar("V min", CALIB_WINDOW, 0, 255, nothing)
cv.createTrackbar("V max", CALIB_WINDOW, 255, 255, nothing)


def classify(contour):
    perimeter = cv.arcLength(contour, True)
    approx = cv.approxPolyDP(contour, PERIMETER_PERCENTAGE_THRESHOLD * perimeter, True)
    vertices = len(approx)
    area = cv.contourArea(contour)

    if vertices == 3:
        return "Triangulo"
    if vertices == 4:
        _, _, w, h = cv.boundingRect(approx)
        return "Cuadrado" if 0.9 <= w / h <= 1.1 else "Rectangulo"

    circularity = 4 * np.pi * area / (perimeter ** 2)
    if vertices >= 7 and circularity > CIRCULATY_THRESHOLD:
        return "Circulo"
    return "Poligono"


while True:
    ret, img = video.read()
    if not ret:
        break

    h, w = img.shape[:2]

    # --- Filtro HSV (calibrado con los trackbars) ---
    h_min = cv.getTrackbarPos("H min", CALIB_WINDOW)
    h_max = cv.getTrackbarPos("H max", CALIB_WINDOW)
    s_min = cv.getTrackbarPos("S min", CALIB_WINDOW)
    s_max = cv.getTrackbarPos("S max", CALIB_WINDOW)
    v_min = cv.getTrackbarPos("V min", CALIB_WINDOW)
    v_max = cv.getTrackbarPos("V max", CALIB_WINDOW)

    hsv = cv.cvtColor(img, cv.COLOR_BGR2HSV)
    mask = cv.inRange(hsv, np.array([h_min, s_min, v_min]), np.array([h_max, s_max, v_max]))
    hsv_filtered = cv.bitwise_and(img, img, mask=mask)

    # --- Limpieza de ruido sobre la máscara binaria ---
    thresh = cv.medianBlur(mask, MEDIAN_KSIZE)

    contours, _ = cv.findContours(thresh, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)

    result = img.copy()
    for c in contours:
        if cv.contourArea(c) < MIN_AREA:
            continue

        name = classify(c)
        cv.drawContours(result, [c], -1, (0, 255, 0), 2)

        m = cv.moments(c)
        if m["m00"] == 0:
            continue
        cx = int(m["m10"] / m["m00"])
        cy = int(m["m01"] / m["m00"])
        cv.putText(result, name, (cx - 50, cy), cv.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

    # Vistas en una cuadrícula 2x3
    views = [
        ("Original", img),
        ("Filtro HSV", hsv_filtered),
        ("Mascara", cv.cvtColor(mask, cv.COLOR_GRAY2BGR)),
        ("Median blur", cv.cvtColor(thresh, cv.COLOR_GRAY2BGR)),
        ("Resultado", result),
    ]
    panels = []
    for name, view in views:
        panel = cv.resize(view, (w // 2, h // 2))
        cv.putText(panel, name, (10, 25), cv.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
        panels.append(panel)

    while len(panels) < 6:
        panels.append(np.zeros_like(panels[0]))

    grid = np.vstack([np.hstack(panels[:3]), np.hstack(panels[3:6])])
    cv.imshow("Vistas", grid)

    if cv.waitKey(1) & 0xFF == ord("q"):
        break

video.release()
cv.destroyAllWindows()