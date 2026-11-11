"""
vision_carril.py  -  VER LAS LINEAS DE LA PISTA Y CALCULAR EL CARRIL
=====================================================================
Recibe la imagen y contesta: "donde esta el centro del carril, cuanto me he desviado y
cuanto se curva". Hace tres cosas:
  1) segmentar():      separa los pixeles rojos y azules (y borra bloques gruesos como el robot azul)
  2) analizar_carril():mide el centro del carril franja por franja
  3) dibujar_*():      pinta lo que ve sobre el video
"""
import cv2
import numpy as np

from config import (ROJO_1, ROJO_2, AZUL_CLARO, KERNEL, FUENTE, C_ROJO, C_CELESTE, C_VERDE, C_AZUL,
                    C_BLANCO, C_GRIS, C_MAGENTA, AREA_MINIMA, FRANJAS, ZONA_INICIO, ROJA_A_LA_DERECHA,
                    ROJA_MARGEN_IZQ_PX, IGNORAR_AZUL_EN_CURVA, COMPENSAR_CENTRO, CENTRO_A_FRENTE_CM,
                    ANCHO_CARRIL_CM, FRANJAS_AJUSTE, ANCHO_MIN_PX, MIN_PX_UNA_LINEA, FILTRAR_BLOQUES,
                    GROSOR_MAX_PX, DEPURAR)
from memoria import mem
from camara import fila_a_cm


# =====================================================================
#  1) Segmentacion por color
# =====================================================================
def limpiar(mascara):
    """Quita puntitos sueltos (OPEN) y tapa huecos pequenos (CLOSE)."""
    mascara = cv2.morphologyEx(mascara, cv2.MORPH_OPEN, KERNEL)
    return cv2.morphologyEx(mascara, cv2.MORPH_CLOSE, KERNEL)


def quitar_bloques(mascara):
    """Borra de la mascara las zonas GRUESAS (un robot, una caja): las lineas de la pista son delgadas.
    Devuelve (mascara_sin_bloques, zona_borrada o None, grosor_de_las_lineas_en_px)."""
    if not FILTRAR_BLOQUES:
        return mascara, None, 0.0
    dist = cv2.distanceTransform(mascara, cv2.DIST_L2, 3)        # a cuantos px del borde esta cada pixel
    nucleo = (dist > GROSOR_MAX_PX / 2.0).astype(np.uint8) * 255  # solo queda el centro de lo que es muy grueso
    if cv2.countNonZero(nucleo) > 0:
        lado = GROSOR_MAX_PX + 10
        bloques = cv2.dilate(nucleo, np.ones((lado, lado), np.uint8))   # se agranda para cubrir todo el bloque
        limpia = cv2.bitwise_and(mascara, cv2.bitwise_not(bloques))
    else:
        bloques = None
        limpia = mascara
    grosor = float(dist[limpia > 0].max() * 2) if cv2.countNonZero(limpia) > 0 else 0.0
    return limpia, bloques, grosor


def segmentar(frame):
    """Devuelve un diccionario con las mascaras rojo/azul ya limpias y lo que se descarto."""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    rojo = limpiar(cv2.inRange(hsv, *ROJO_1) | cv2.inRange(hsv, *ROJO_2))
    azul = limpiar(cv2.inRange(hsv, *AZUL_CLARO))
    rojo, bloques_r, grosor_r = quitar_bloques(rojo)    # quita robots/objetos gruesos rojos
    azul, bloques_a, grosor_a = quitar_bloques(azul)    # quita el robot azul y cosas gruesas azules
    return {"rojo": rojo, "azul": azul, "bloques_r": bloques_r, "bloques_a": bloques_a,
            "grosor_r": grosor_r, "grosor_a": grosor_a}


# =====================================================================
#  2) Analisis del carril
# =====================================================================
def centro_x(mascara, y1, y2):
    m = cv2.moments(mascara[y1:y2, :], binaryImage=True)
    if m["m00"] < 50:
        return None
    return int(m["m10"] / m["m00"])


def centro_x_desde(mascara, y1, y2, x_min):
    """Como centro_x, pero solo mira las columnas desde x_min hacia la derecha."""
    x_min = max(0, int(x_min))
    m = cv2.moments(mascara[y1:y2, x_min:], binaryImage=True)
    if m["m00"] < 50:
        return None
    return int(m["m10"] / m["m00"]) + x_min


def semi_estimada(i):
    """Separacion aprendida para la franja i (o la de la franja mas cercana que la tenga)."""
    semi = mem.semi
    if semi[i] is not None:
        return semi[i]
    for d in range(1, FRANJAS):
        for j in (i - d, i + d):
            if 0 <= j < FRANJAS and semi[j] is not None:
                return semi[j]
    return None


def error_en_centro(centros, ancho, y_inicio, alto_franja):
    """El desvio que mide la camara es el de un punto ADELANTE del robot. Aqui se pasa cada
    franja a centimetros del suelo (la separacion roja-azul da la escala), se traza la recta
    del centro del carril y se mira donde pasa por el CENTRO FISICO del robot.
    Devuelve el desvio en 'pixeles equivalentes' (igual que antes) o None si no se puede."""
    puntos = []
    escala_cerca = None
    for c, ym in centros[-FRANJAS_AJUSTE:]:
        i = min(FRANJAS - 1, max(0, (ym - y_inicio) // alto_franja))
        ref = semi_estimada(i)
        if ref is None or abs(ref) < 5:
            continue
        escala = (ANCHO_CARRIL_CM / 2.0) / abs(ref)          # cm por pixel en esa franja
        x_cm = (c - ancho / 2.0) * escala                    # lado: + = carril a la derecha
        d_cm = fila_a_cm(ym) + CENTRO_A_FRENTE_CM            # distancia desde el CENTRO del robot
        puntos.append((d_cm, x_cm))
        escala_cerca = escala                                # la ultima es la franja mas cercana
    if len(puntos) < 2 or max(d for d, _ in puntos) - min(d for d, _ in puntos) < 3:
        return None
    ds = np.array([d for d, _ in puntos])
    xs = np.array([x for _, x in puntos])
    pendiente, x_en_centro = np.polyfit(ds, xs, 1)           # x = pendiente * d + x_en_centro
    x_en_centro = max(-ANCHO_CARRIL_CM, min(ANCHO_CARRIL_CM, float(x_en_centro)))
    return x_en_centro / escala_cerca


def analizar_carril(rojo, azul, ancho, alto):
    """Busca el centro del carril franja por franja:
       - se ven las dos lineas  -> el centro es el punto medio (y se aprende la separacion)
       - se ve solo una          -> el centro se calcula con la separacion aprendida
    Devuelve un diccionario con los puntos, el desvio (error) y la curva (rumbo)."""
    semi = mem.semi
    y_inicio = int(alto * ZONA_INICIO)
    alto_franja = (alto - y_inicio) // FRANJAS
    centros, izq, der, tipos = [], [], [], []
    n = {"ambas": 0, "roja": 0, "azul": 0}
    for i in range(FRANJAS):
        y1 = y_inicio + i * alto_franja
        y2 = y1 + alto_franja
        ym = (y1 + y2) // 2
        xa = centro_x(azul, y1, y2)
        if mem.modo_curva and IGNORAR_AZUL_EN_CURVA:
            xa = None               # en curva la linea azul (interna) se ignora
        if ROJA_A_LA_DERECHA:
            # solo cuenta la roja que esta a la derecha de la azul (la del otro carril queda fuera)
            x_min_roja = (xa + ANCHO_MIN_PX // 2) if xa is not None else (ancho // 2 - ROJA_MARGEN_IZQ_PX)
        else:
            x_min_roja = 0
        xr = centro_x_desde(rojo, y1, y2, x_min_roja)
        c = None
        tipo = None
        mitad = 0.0
        if xr is not None and xa is not None and abs(xr - xa) >= ANCHO_MIN_PX:
            nuevo = (xr - xa) / 2.0
            if ROJA_A_LA_DERECHA:
                nuevo = abs(nuevo)
            semi[i] = nuevo if semi[i] is None else 0.9 * semi[i] + 0.1 * nuevo
            c, tipo, mitad = (xr + xa) / 2.0, "ambas", abs(xr - xa) / 2.0
        elif xr is not None and xa is None and cv2.countNonZero(rojo[y1:y2, x_min_roja:]) >= MIN_PX_UNA_LINEA:
            ref = semi_estimada(i)
            if ref is not None:
                if ROJA_A_LA_DERECHA:
                    ref = abs(ref)  # la roja es el borde derecho: el centro queda a la izquierda de ella
                c, tipo, mitad = xr - ref, "roja", abs(ref)
        elif xa is not None and xr is None and cv2.countNonZero(azul[y1:y2, :]) >= MIN_PX_UNA_LINEA:
            ref = semi_estimada(i)
            if ref is not None:
                if ROJA_A_LA_DERECHA:
                    ref = abs(ref)  # la azul es el borde izquierdo: el centro queda a la derecha de ella
                c, tipo, mitad = xa + ref, "azul", abs(ref)
        if c is not None:
            centros.append((c, ym))
            izq.append((c - mitad, ym))
            der.append((c + mitad, ym))
            tipos.append(tipo)
            n[tipo] += 1

    res = {"valido": len(centros) >= 2, "centros": centros, "izq": izq, "der": der,
           "tipos": tipos, "lineas": "ninguna", "error": 0.0, "error_camara": 0.0, "rumbo": 0.0}
    if not res["valido"]:
        return res
    if n["ambas"] >= n["roja"] + n["azul"]:
        res["lineas"] = "ambas"
    elif n["roja"] >= n["azul"]:
        res["lineas"] = "solo roja"
    else:
        res["lineas"] = "solo azul"
    cercanos = centros[-3:]                                   # las franjas mas cercanas al robot
    res["error"] = sum(c for c, _ in cercanos) / len(cercanos) - ancho / 2.0
    res["error_camara"] = res["error"]                         # lo que ve la camara (punto adelante)
    if COMPENSAR_CENTRO:
        e_centro = error_en_centro(centros, ancho, y_inicio, alto_franja)
        if e_centro is not None:
            res["error"] = e_centro                            # desvio en el centro fisico del robot
    if len(centros) >= 3:                                     # curva = cuanto se corre el carril hacia un lado
        xs = np.array([c for c, _ in centros], dtype=float)
        ys = np.array([y for _, y in centros], dtype=float)
        pendiente = np.polyfit(ys, xs, 1)[0]
        res["rumbo"] = float(-pendiente * (ys.max() - ys.min()))
    else:
        res["rumbo"] = float(centros[0][0] - centros[-1][0])
    return res


def crear_corredor(car, ancho, alto):
    """Zona de la imagen por donde va a pasar Nika (la usa el modulo de obstaculos)."""
    corredor = np.zeros((alto, ancho), np.uint8)
    if car["valido"]:
        # el corredor sigue al carril, tambien en las curvas, y baja hasta el borde de la imagen
        cerca_izq, cerca_der = car["izq"][-1], car["der"][-1]
        pts = car["izq"] + [(cerca_izq[0], alto), (cerca_der[0], alto)] + car["der"][::-1]
        cv2.fillPoly(corredor, [np.array(pts, np.int32)], 255)
    else:
        corredor[:, int(0.25 * ancho):int(0.75 * ancho)] = 255
    return corredor


# =====================================================================
#  3) Dibujo sobre el video
# =====================================================================
def dibujar_segmentacion(frame, seg):
    """DEPURAR, bloques ignorados y contornos de las lineas roja y azul. Devuelve el frame."""
    rojo, azul = seg["rojo"], seg["azul"]
    if DEPURAR:
        frame = cv2.bitwise_and(frame, frame, mask=cv2.bitwise_or(rojo, azul))
        cv2.putText(frame, "grosor linea: roja " + str(int(seg["grosor_r"])) + " px, azul " + str(int(seg["grosor_a"])) +
                    " px (limite " + str(GROSOR_MAX_PX) + ")", (10, 80), FUENTE, 0.55, C_BLANCO, 2)

    # lo que se ignora se marca en gris con la palabra IGNORADO
    for bloques in (seg["bloques_r"], seg["bloques_a"]):
        if bloques is not None:
            zonas, _ = cv2.findContours(bloques, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for z in zonas:
                if cv2.contourArea(z) < AREA_MINIMA:
                    continue
                cv2.drawContours(frame, [z], -1, C_GRIS, 3)
                zx, zy, zw, zh = cv2.boundingRect(z)
                cv2.putText(frame, "IGNORADO", (zx, max(zy - 8, 20)), FUENTE, 0.6, C_GRIS, 2)

    # --- Lineas roja y azul ---
    for mascara, color, nombre in ((rojo, C_ROJO, "Linea roja"),
                                   (azul, C_CELESTE, "Linea azul")):
        contornos, _ = cv2.findContours(mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in contornos:
            if cv2.contourArea(c) < AREA_MINIMA:
                continue
            cv2.drawContours(frame, [c], -1, color, 3)
            x, y, w, h = cv2.boundingRect(c)
            cv2.putText(frame, nombre, (x, max(y - 8, 20)), FUENTE, 0.6, color, 2)
    return frame


def dibujar_carril(frame, car, ancho, alto):
    """Marca central, poligono verde del carril, linea de centros y texto. Devuelve el frame."""
    cv2.line(frame, (ancho // 2, alto - 40), (ancho // 2, alto - 10), C_BLANCO, 2)
    if car["valido"]:
        poligono = np.array(car["izq"] + car["der"][::-1], np.int32)
        capa = frame.copy()
        cv2.fillPoly(capa, [poligono], C_VERDE)
        frame = cv2.addWeighted(capa, 0.3, frame, 0.7, 0)
        cv2.polylines(frame, [np.array(car["centros"], np.int32)], False, C_AZUL, 3)
        for (cx, cy), tipo in zip(car["centros"], car["tipos"]):
            cv2.circle(frame, (int(cx), int(cy)), 5, C_AZUL if tipo == "ambas" else C_MAGENTA, -1)
        cv2.putText(frame, ("CURVA " if mem.modo_curva else "") + "Carril (" + car["lineas"] + "): desvio centro " +
                    str(int(car["error"])) + " px (camara " + str(int(car["error_camara"])) + "), curva " +
                    str(int(car["rumbo"])), (10, 30), FUENTE, 0.55, C_VERDE, 2)
    else:
        cv2.putText(frame, "Carril NO detectado", (10, 30), FUENTE, 0.7, C_ROJO, 2)
    return frame
