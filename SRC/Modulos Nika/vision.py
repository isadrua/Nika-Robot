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

from config import KERNEL, FUENTE, C_VERDE, TAMANO_IMAGEN, RESCATE_SIN_COMPUERTA, REF_ANCHO, ESC, px, fs
import vision_carril
import vision_tags
import vision_obstaculos
from memoria import mem


def procesar(captura, calibrar_suelo=False):
    """Analiza el frame y devuelve (frame_dibujado, info).
    'captura' viene a TAMANO_CAPTURA. Si TAMANO_IMAGEN es distinto, se reduce a ese tamano para
    lineas y obstaculos; los tags se buscan en la imagen de captura (se ven desde mas lejos).
    Todos los ajustes en px del config estan escritos para 640 de ancho y se escalan solos (ESC);
    error, rumbo y tamano de tags se entregan SIEMPRE en esas unidades de 640."""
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
    # error y rumbo salen en UNIDADES DE 640 (px reales / ESC): el control (ganancias, zonas muertas,
    # CURVA_*_PX...) esta calibrado asi y funciona igual con cualquier resolucion de analisis.
    info = {"carril": car["valido"], "lineas": car["lineas"], "error": car["error"] / ESC, "rumbo": car["rumbo"] / ESC,
            "tags": {}, "obst_frac": 0.0, "obst_cm": None, "obst_eval": False}
    corredor = vision_carril.crear_corredor(car, ancho, alto)

    tags = vision_tags.detectar_tags(gris_tags, escala, captura.shape[1] / float(REF_ANCHO))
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
    frame = vision_tags.dibujar_estado_meta(frame)
    frame = vision_obstaculos.dibujar_obstaculos(frame, info, y_stop)
    if mem.estado.startswith("TERMINADO"):
        cv2.rectangle(frame, (0, 0), (ancho - 1, alto - 1), C_VERDE, px(8))
        cv2.putText(frame, "LLEGUE A LA BASE", (ancho // 2 - px(190), alto // 2), FUENTE, fs(1.2), C_VERDE, px(3))
    return frame, info
