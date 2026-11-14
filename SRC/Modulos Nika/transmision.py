"""
transmision.py  -  LA TRANSMISION EN VIVO DEL VIDEO
====================================================
Toma cada frame ya dibujado, lo comprime a JPG y lo deja guardado. La pagina web lo pide
por /video y este modulo le va entregando el ultimo frame disponible (formato MJPEG).
"""
import threading
import time

import cv2

from config import TAMANO_VIDEO_WEB

ultimo_jpg = None
lock = threading.Lock()


def publicar(frame):
    """Guarda el frame (comprimido en JPG) como el 'ultimo' para la transmision."""
    global ultimo_jpg
    if (frame.shape[1], frame.shape[0]) != tuple(TAMANO_VIDEO_WEB):     # el video web puede ser mas chico que el de analisis
        frame = cv2.resize(frame, tuple(TAMANO_VIDEO_WEB), interpolation=cv2.INTER_AREA)
    ok, buffer = cv2.imencode(".jpg", frame)
    if ok:
        with lock:
            ultimo_jpg = buffer.tobytes()


def generar_frames():
    """Generador que usa el servidor web: entrega el ultimo frame unas 20 veces por segundo."""
    while True:
        with lock:
            jpg = ultimo_jpg
        if jpg is not None:
            yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n"
        time.sleep(0.05)
