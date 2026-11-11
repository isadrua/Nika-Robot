"""
vision.py  -  EL DIRECTOR DE LA VISION
=======================================
No hace calculos propios: recibe un frame, le pide el trabajo a los modulos de vision
(carril, tags, obstaculos), junta todo en un diccionario "info" y dibuja el resultado.

    info = {"carril": bool, "lineas": texto, "error": px, "rumbo": px, "tags": {id: tamano_px},
            "obst_frac": 0-1, "obst_cm": cm o None, "obst_eval": bool}
      error > 0  -> el carril esta a la derecha del centro (cerca del robot)
      rumbo > 0  -> el carril se curva hacia la derecha (lejos menos cerca)
"""
import cv2

from config import KERNEL, FUENTE, C_VERDE
import vision_carril
import vision_tags
import vision_obstaculos
from memoria import mem


def procesar(frame, calibrar_suelo=False):
    """Analiza el frame y devuelve (frame_dibujado, info)."""
    alto, ancho = frame.shape[:2]

    # ---------- 1) ANALISIS (sobre la imagen limpia, sin dibujos) ----------
    gris = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    seg = vision_carril.segmentar(frame)
    rojo, azul = seg["rojo"], seg["azul"]

    car = vision_carril.analizar_carril(rojo, azul, ancho, alto)
    info = {"carril": car["valido"], "lineas": car["lineas"], "error": car["error"], "rumbo": car["rumbo"],
            "tags": {}, "obst_frac": 0.0, "obst_cm": None, "obst_eval": False}
    corredor = vision_carril.crear_corredor(car, ancho, alto)

    tags = vision_tags.detectar_tags(gris)
    excluir = cv2.dilate(cv2.bitwise_or(rojo, azul), KERNEL, iterations=2)   # zonas que no cuentan como "no suelo"
    for id_tag, puntos, tamano in tags:
        info["tags"][id_tag] = tamano
        cv2.fillPoly(excluir, [puntos.reshape(-1, 1, 2)], 255)

    obst_frac, obst_cm, obst_eval, y_stop = vision_obstaculos.evaluar(frame, corredor, excluir, calibrar_suelo)
    info["obst_frac"], info["obst_cm"], info["obst_eval"] = obst_frac, obst_cm, obst_eval

    # ---------- 2) DIBUJO sobre el video ----------
    frame = vision_carril.dibujar_segmentacion(frame, seg)
    frame = vision_carril.dibujar_carril(frame, car, ancho, alto)
    frame = vision_tags.dibujar_tags(frame, tags)
    frame = vision_obstaculos.dibujar_obstaculos(frame, info, y_stop)
    if mem.estado.startswith("TERMINADO"):
        cv2.rectangle(frame, (0, 0), (ancho - 1, alto - 1), C_VERDE, 8)
        cv2.putText(frame, "LLEGUE A LA BASE", (ancho // 2 - 190, alto // 2), FUENTE, 1.2, C_VERDE, 3)
    return frame, info
