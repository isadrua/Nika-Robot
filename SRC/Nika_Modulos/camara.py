"""
camara.py  -  LA CAMARA Y SU GEOMETRIA
=======================================
1) Enciende la camara IMX219 y entrega un frame (imagen) cada vez que se le pide.
2) Convierte entre "fila de la imagen" y "distancia en cm en el suelo" usando las dos medidas
   de calibracion CAL_DIST del config.py (la perspectiva del suelo).
"""
from picamera2 import Picamera2
from libcamera import Transform

from config import TAMANO_IMAGEN, CAL_DIST

cam = None


def iniciar():
    """Enciende la camara. Se llama una sola vez desde main.py."""
    global cam
    cam = Picamera2()
    cam.configure(cam.create_preview_configuration(
        main={"format": "RGB888", "size": TAMANO_IMAGEN},
        transform=Transform(hflip=0, vflip=0)))
    cam.start()


def capturar():
    """Devuelve el frame actual (imagen de numpy, 480x640x3)."""
    return cam.capture_array()


# ---------- Perspectiva del suelo: fila de la imagen <-> distancia en cm ----------
(_y1, _d1), (_y2, _d2) = CAL_DIST
HORIZ_Y = (_d2 * _y2 - _d1 * _y1) / (_d2 - _d1)     # fila del "horizonte"
K_DIST = _d1 * (_y1 - HORIZ_Y)                      # distancia = K_DIST / (fila - HORIZ_Y)


def fila_a_cm(fila):
    if fila <= HORIZ_Y + 1:
        return 999.0
    return K_DIST / (fila - HORIZ_Y)


def cm_a_fila(cm):
    return int(HORIZ_Y + K_DIST / max(cm, 1.0))
