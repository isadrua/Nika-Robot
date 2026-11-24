"""
transmision.py  -  LA TRANSMISION EN VIVO DEL VIDEO
====================================================
El ciclo del robot le entrega aqui el ultimo frame (limpio, sin dibujos) y SIGUE con lo suyo.
Un hilo aparte se encarga de lo lento: pintar la informacion sobre el frame, bajarle el tamano,
comprimirlo a JPG con poca calidad y dejarlo listo. La pagina web lo pide por /video (formato MJPEG).
Asi el video NUNCA retrasa las decisiones de Nika, y como solo el streaming va en baja calidad,
el analisis sigue viendo la imagen completa.
"""
import threading
import time

import cv2

import vision
from config import STREAM_ANCHO, STREAM_CALIDAD_JPG, STREAM_FPS_MAX

ultimo_jpg = None
contador = 0                     # sube cada vez que hay un frame nuevo para enviar
lock = threading.Lock()
_pendiente = None                # (frame, info) mas reciente que dejo el ciclo del robot
_hay_nuevo = threading.Event()


def publicar(frame, info):
    """Lo llama el ciclo del robot: deja el frame para el hilo del video y regresa al instante."""
    global _pendiente
    _pendiente = (frame, info)
    _hay_nuevo.set()


def _hilo_video():
    """Pinta, reduce y comprime los frames, como mucho STREAM_FPS_MAX por segundo (descarta los que sobran)."""
    global ultimo_jpg, contador
    periodo = 1.0 / max(1, STREAM_FPS_MAX)
    t_ultimo = 0.0
    while True:
        _hay_nuevo.wait()
        _hay_nuevo.clear()
        item = _pendiente
        ahora = time.time()
        if item is None or ahora - t_ultimo < periodo:
            continue
        t_ultimo = ahora
        frame, info = item
        try:
            frame = vision.dibujar(frame, info)
            if STREAM_ANCHO and frame.shape[1] > STREAM_ANCHO:
                alto = int(frame.shape[0] * STREAM_ANCHO / frame.shape[1])
                frame = cv2.resize(frame, (STREAM_ANCHO, alto), interpolation=cv2.INTER_AREA)
            ok, buffer = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, STREAM_CALIDAD_JPG])
        except Exception as e:
            print("Error en el video:", e)
            continue
        if ok:
            with lock:
                ultimo_jpg = buffer.tobytes()
                contador += 1


def iniciar():
    """Arranca el hilo del video. Se llama una sola vez desde main.py."""
    threading.Thread(target=_hilo_video, daemon=True).start()


def generar_frames():
    """Generador que usa el servidor web: entrega cada frame nuevo una sola vez (sin repetir)."""
    ultimo_enviado = -1
    while True:
        with lock:
            jpg, n = ultimo_jpg, contador
        if jpg is not None and n != ultimo_enviado:
            ultimo_enviado = n
            yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n"
        else:
            time.sleep(0.015)
