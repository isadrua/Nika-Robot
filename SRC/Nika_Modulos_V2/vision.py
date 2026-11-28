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
import config as _cfg

from memoria import mem
from config import FRANJAS, ZONA_INICIO, KERNEL, TAMANO_IMAGEN, RESCATE_SIN_COMPUERTA
import vision_carril
import vision_tags
import vision_obstaculos


# Límites relativos al cuadro de cámara: izquierda, arriba, derecha, abajo.
ROI_QR_ESTACION = getattr(_cfg, "ROI_QR_ESTACION", (0.81, 0.14, 0.99, 0.40))


def _roi_qr_en_pixeles(ancho, alto):
    izquierda, arriba, derecha, abajo = ROI_QR_ESTACION
    return (round(izquierda * ancho), round(arriba * alto),
            min(ancho - 1, round(derecha * ancho)), min(alto - 1, round(abajo * alto)))


def procesar(captura, calibrar_suelo=False):
    """Analiza el frame y devuelve (frame_dibujado, info).
    'captura' viene a TAMANO_CAPTURA (puede ser grande). Para lineas y obstaculos se reduce a
    TAMANO_IMAGEN (640x480, donde estan calibrados todos los ajustes); los tags se buscan en la
    imagen grande (se ven desde mas lejos) y sus medidas se pasan a unidades de 640x480."""
    ancho_a, alto_a = TAMANO_IMAGEN
    escala = captura.shape[1] / float(ancho_a)
    if captura.shape[1] != ancho_a or captura.shape[0] != alto_a:
        frame = cv2.resize(captura, (ancho_a, alto_a), interpolation=cv2.INTER_AREA)
    else:
        frame = captura
    alto, ancho = frame.shape[:2]

    # ---------- 1) ANALISIS (sobre la imagen limpia, sin dibujos) ----------
    gris_tags = cv2.cvtColor(captura, cv2.COLOR_BGR2GRAY)
    seg = vision_carril.segmentar(frame)
    rojo_sin, azul_sin = seg["rojo"].copy(), seg["azul"].copy()     # por si hay que reintentar sin compuerta
    seg = vision_carril.aplicar_compuerta(seg, vision_carril.crear_compuerta(ancho, alto))   # ignora lo de fuera de la pista
    rojo, azul = seg["rojo"], seg["azul"]

    car = vision_carril.analizar_carril(rojo, azul, ancho, alto)
    if RESCATE_SIN_COMPUERTA and not car["valido"] and seg["compuerta"] is not None:
        # La compuerta se comio las lineas (la pista se movio mas de lo esperado): reintenta en este
        # mismo frame con todo lo que se ve, en vez de quedar ciega varios frames.
        car_r = vision_carril.analizar_carril(rojo_sin, azul_sin, ancho, alto)
        if car_r["valido"]:
            car, rojo, azul = car_r, rojo_sin, azul_sin
            seg["rojo"], seg["azul"], seg["fuera"], seg["compuerta"] = rojo_sin, azul_sin, None, None
    vision_carril.actualizar_compuerta(car)
    info = {"carril": car["valido"], "lineas": car["lineas"], "error": car["error"], "rumbo": car["rumbo"],
            "rumbo_cerca": car["rumbo_cerca"],      # v10.4: faltaba. Sin esto todo el ajuste de rumbo cercano estaba inactivo
            "error_recta": car["error_recta"], "rumbo_recta": car["rumbo_recta"],
            "tags": {}, "obst_frac": 0.0, "obst_cm": None, "obst_eval": False}
    # Comprobar donde estan las franjas validas: las dos ultimas disponibles
    # tambien podrian estar lejos del robot. Con un solo borde pedimos que
    # su separacion ya haya sido medida en esa misma franja.
    y_inicio = int(alto * ZONA_INICIO)
    paso = (alto - y_inicio) // FRANJAS
    rojas = []
    cercanas = 0
    for (x_der, y), tipo in zip(car["der"], car["tipos"]):
        i = (y - y_inicio) // paso
        if i >= FRANJAS // 3 and tipo in ("ambas", "roja"):
            rojas.append(x_der / ancho)
        if i >= FRANJAS - 4 and (tipo == "ambas" or mem.semi[i] is not None):
            cercanas += 1
    info["referencia_cercana"] = cercanas >= 2
    # Dos franjas deben confirmar el borde. Con solo azul, la roja es inferida.
    if len(rojas) >= 2:
        rojas.sort()
        info["extremos_roja"] = (rojas[1], rojas[-2])
    corredor = vision_carril.crear_corredor(car, ancho, alto)

    tags = vision_tags.detectar_tags(gris_tags, escala)
    excluir = cv2.dilate(cv2.bitwise_or(rojo, azul), KERNEL, iterations=2)   # zonas que no cuentan como "no suelo"
    x1, y1, x2, y2 = _roi_qr_en_pixeles(ancho, alto)
    info["tags_roi_estacion"] = {}
    for id_tag, puntos, tamano in tags:
        info["tags"][id_tag] = tamano
        if _cfg.TAGS[id_tag][1] == "IDENTIFICACION":
            x, y = puntos.mean(axis=0)
            if x1 <= x <= x2 and y1 <= y <= y2:
                info["tags_roi_estacion"][id_tag] = tamano
        cv2.fillPoly(excluir, [puntos.reshape(-1, 1, 2)], 255)

    obst_frac, obst_cm, obst_eval, y_stop = vision_obstaculos.evaluar(frame, corredor, excluir, calibrar_suelo)
    info["obst_frac"], info["obst_cm"], info["obst_eval"] = obst_frac, obst_cm, obst_eval

    # El dibujo NO se hace aqui: se hace despues de decidir, en el hilo del video (ver dibujar y transmision.py).
    # Asi Nika decide con lo que acaba de ver sin esperar a que se pinte nada.
    info["_dib"] = {"seg": seg, "car": car, "tags": tags, "y_stop": y_stop, "ancho": ancho, "alto": alto}
    return frame, info


def dibujar(frame, info):
    """Pinta sobre el frame lo que Nika vio (lo que se muestra depende de VIDEO_INFO en config.py).
    Se llama desde el hilo de la transmision, NUNCA desde el ciclo de decision."""
    d = info["_dib"]
    ancho, alto = d["ancho"], d["alto"]
    frame = vision_carril.dibujar_segmentacion(frame, d["seg"])
    frame = vision_carril.dibujar_carril(frame, d["car"], ancho, alto)
    frame = vision_tags.dibujar_tags(frame, d["tags"])
    frame = vision_tags.dibujar_estado_meta(frame)
    frame = vision_obstaculos.dibujar_obstaculos(frame, info, d["y_stop"])
    x1, y1, x2, y2 = _roi_qr_en_pixeles(ancho, alto)
    color = _cfg.C_CELESTE
    cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
    cv2.putText(frame, "QR ESTACION", (x1, max(14, y1 - 5)), _cfg.FUENTE, 0.43, color, 1, cv2.LINE_AA)
    return frame
