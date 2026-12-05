import cv2 as cv
import numpy as np

name = "Hola"

def pelota():
    return True

def inicializacion_calibration(name):
    cv.namedWindow(name)
    cv.createTrackbar("lowerH", name, 0, 179, lambda x: None)
    cv.createTrackbar("upperH", name, 0, 179, lambda x: None)

def valor_slider(name):
    return cv.getTrackbarPos("lowerH", name), cv.getTrackbarPos("upperH", name)

def get_frame_naranja(frameHSV):
    #naranja harcodeado
    naranja = np.uint8([[[0, 128, 255]]])
    hsv_naranja = cv.cvtColor(naranja, cv.COLOR_BGR2HSV)

    lowerH, upperH = valor_slider(name)
    hsv_naranja_lower_bound = (np.uint8([lowerH, 100, 100]))
    hsv_naranja_upper_bound = (np.uint8([upperH, 255, 255]))

    frame_naranja = cv.inRange(frameHSV, hsv_naranja_lower_bound, hsv_naranja_upper_bound)

    return frame_naranja


video = cv.VideoCapture(0)
inicializacion_calibration(name)

while (True):
    
    ret, frame = video.read()
    #condicion de cierre
    if not ret or (cv.waitKey(1) & 0xFF == ord('q')):
            break

    frame_hsv = cv.cvtColor(frame, cv.COLOR_BGR2HSV)

    
    frame_naranja = get_frame_naranja(frame_hsv)
    #colores con rango
    
    cv.imshow(name, frame)
    cv.imshow('Frame', frame_naranja)

video.release()
cv.destroyAllWindows()