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

from config import KERNEL, FUENTE, C_VERDE, TAMANO_IMAGEN, px_x
import vision_carril
import vision_tags
import vision_obstaculos
from memoria import mem


def procesar(captura, calibrar_suelo=False):
    """Analiza el frame y devuelve (frame_dibujado, info).
    'captura' viene a TAMANO_CAPTURA (puede ser grande). Para lineas y obstaculos se reduce a
    TAMANO_IMAGEN (800x600); los tags se buscan en la captura y sus medidas se
    expresan tambien en pixeles de analisis. Se conserva la relacion de aspecto."""
    ancho_a, alto_a = TAMANO_IMAGEN
    escala = captura.shape[1] / float(ancho_a)
    if abs(captura.shape[0] / float(alto_a) - escala) > 0.01:
        raise ValueError("La captura debe conservar la relacion 4:3 de la calibracion")
    if captura.shape[1] != ancho_a or captura.shape[0] != alto_a:
        frame = cv2.resize(captura, (ancho_a, alto_a), interpolation=cv2.INTER_AREA)
    else:
        frame = captura
    alto, ancho = frame.shape[:2]

    # ---------- 1) ANALISIS (sobre la imagen limpia, sin dibujos) ----------
    gris_tags = cv2.cvtColor(captura, cv2.COLOR_BGR2GRAY)
    seg = vision_carril.segmentar(frame)
    rojo, azul = seg["rojo"], seg["azul"]
    # La compuerta temporal se aplica a candidatos completos en el selector.
    # No cortar componentes ni repetir analisis que modifiquen dos veces la memoria.
    car = vision_carril.analizar_carril(rojo, azul, ancho, alto)
    vision_carril.actualizar_compuerta(car)
    elegidas = car["mascaras_lineas"]
    seg["fuera"] = cv2.bitwise_and(cv2.bitwise_or(rojo, azul),
                                cv2.bitwise_not(cv2.bitwise_or(elegidas["rojo"], elegidas["azul"])))
    seg["rojo"], seg["azul"] = elegidas["rojo"], elegidas["azul"]
    compuerta = vision_carril.crear_compuerta(ancho, alto)
    if compuerta is not None:
        seg["compuerta"] = cv2.bitwise_or(compuerta["roja"], compuerta["azul"])
    info = {"carril": car["valido"], "lineas": car["lineas"], "error": car["error"], "rumbo": car["rumbo"],
            "tags": {}, "obst_frac": 0.0, "obst_cm": None, "obst_eval": False,
            "confianza_carril": car["confianza"], "motivo_carril": car["motivo"]}
    corredor = vision_carril.crear_corredor(car, ancho, alto)

    tags = vision_tags.detectar_tags(gris_tags, escala)
    # Excluir solo las cintas elegidas: un objeto rojo/azul dentro del camino
    # sigue siendo visible para el detector de obstaculos.
    excluir = cv2.dilate(cv2.bitwise_or(elegidas["rojo"], elegidas["azul"]), KERNEL, iterations=2)
    for id_tag, puntos, tamano in tags:
        info["tags"][id_tag] = tamano
        cv2.fillPoly(excluir, [puntos.reshape(-1, 1, 2)], 255)

    obst_frac, obst_cm, obst_eval, y_stop = vision_obstaculos.evaluar(
        frame, corredor, excluir, calibrar_suelo and car["valido"])
    info["obst_frac"], info["obst_cm"], info["obst_eval"] = obst_frac, obst_cm, obst_eval

    # ---------- 2) DIBUJO sobre el video ----------
    frame = vision_carril.dibujar_segmentacion(frame, seg)
    frame = vision_carril.dibujar_carril(frame, car, ancho, alto)
    frame = vision_tags.dibujar_tags(frame, tags)
    frame = vision_tags.dibujar_estado_meta(frame)
    frame = vision_obstaculos.dibujar_obstaculos(frame, info, y_stop)
    if mem.estado.startswith("TERMINADO"):
        cv2.rectangle(frame, (0, 0), (ancho - 1, alto - 1), C_VERDE, 8)
        cv2.putText(frame, "LLEGUE A LA BASE", (ancho // 2 - px_x(190), alto // 2), FUENTE, 1.2, C_VERDE, 3)
    return frame, info
