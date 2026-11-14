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
                    C_BLANCO, C_GRIS, C_MAGENTA, AREA_MINIMA, FRANJAS, ZONA_INICIO,
                    COMPENSAR_CENTRO, CENTRO_A_FRENTE_CM, ANCHO_CARRIL_CM, FRANJAS_AJUSTE,
                    FILTRAR_BLOQUES, GROSOR_MAX_PX, DEPURAR, AREA_MIN_ANALISIS,
                    FILTRAR_FUERA_DE_PISTA, COMPUERTA_MARGEN_REL, COMPUERTA_MARGEN_MIN_PX,
                    COMPUERTA_FRAMES_PERDIDO, C_AMARILLO, LARGO_MIN_PX, COMPUERTA_MARGEN_CURVA,
                    TAMANO_IMAGEN, px_x, px_y)
from memoria import mem
from camara import fila_a_cm, HORIZ_Y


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
        lado = GROSOR_MAX_PX + px_x(10)
        bloques = cv2.dilate(nucleo, np.ones((lado, lado), np.uint8))   # se agranda para cubrir todo el bloque
        limpia = cv2.bitwise_and(mascara, cv2.bitwise_not(bloques))
    else:
        bloques = None
        limpia = mascara
    grosor = float(dist[limpia > 0].max() * 2) if cv2.countNonZero(limpia) > 0 else 0.0
    return limpia, bloques, grosor


def quitar_manchas_chicas(mascara):
    """Borra las manchas pequenas o CORTAS (ruido, cubos, objetos sueltos). Una linea de la pista
    es larga: si la mancha mide menos de LARGO_MIN_PX en su lado mas largo, no es una linea."""
    if AREA_MIN_ANALISIS <= 0 and LARGO_MIN_PX <= 0:
        return mascara
    n, etiquetas, stats, _ = cv2.connectedComponentsWithStats(mascara, connectivity=8)
    area = stats[1:, cv2.CC_STAT_AREA]
    largo = np.maximum(stats[1:, cv2.CC_STAT_WIDTH], stats[1:, cv2.CC_STAT_HEIGHT])
    chicas = np.where((area < AREA_MIN_ANALISIS) | (largo < LARGO_MIN_PX))[0] + 1
    if len(chicas) == 0:
        return mascara
    mascara = mascara.copy()
    mascara[np.isin(etiquetas, chicas)] = 0
    return mascara


def segmentar(frame):
    """Devuelve un diccionario con las mascaras rojo/azul ya limpias y lo que se descarto."""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    rojo = limpiar(cv2.inRange(hsv, *ROJO_1) | cv2.inRange(hsv, *ROJO_2))
    azul = limpiar(cv2.inRange(hsv, *AZUL_CLARO))
    rojo, bloques_r, grosor_r = quitar_bloques(rojo)    # quita robots/objetos gruesos rojos
    azul, bloques_a, grosor_a = quitar_bloques(azul)    # quita el robot azul y cosas gruesas azules
    rojo = quitar_manchas_chicas(rojo)                  # quita puntitos y objetos pequenos sueltos
    azul = quitar_manchas_chicas(azul)
    return {"rojo": rojo, "azul": azul, "bloques_r": bloques_r, "bloques_a": bloques_a,
            "grosor_r": grosor_r, "grosor_a": grosor_a, "compuerta": None, "fuera": None}


# =====================================================================
#  1b) "Compuerta": ignorar lo que esta fuera de la pista
# =====================================================================
def _banda_vertical(xs, ys, margen, ancho, alto):
    """Franja de la imagen alrededor de UNA linea (xs = su posicion en cada franja), +- margen."""
    ys_ext = np.concatenate(([0.0], ys, [alto - 1.0]))            # de arriba a abajo de la imagen
    centro = np.concatenate(([xs[0]], xs, [xs[-1]]))
    m = np.concatenate(([margen[0]], margen, [margen[-1]]))
    puntos = list(zip(centro - m, ys_ext)) + list(zip(centro + m, ys_ext))[::-1]
    banda = np.zeros((alto, ancho), np.uint8)
    cv2.fillPoly(banda, [np.array(puntos, np.int32)], 255)
    return banda


def crear_compuerta(ancho, alto):
    """Bandas de diagnostico alrededor de la ultima trayectoria confirmada.
    La seleccion temporal se aplica en seguimiento_carril, sin cortar componentes.
    """
    c = mem.compuerta
    if not FILTRAR_FUERA_DE_PISTA or c is None or mem.estado == "BUSCANDO":
        return None
    margen = COMPUERTA_MARGEN_REL * (c["xd"] - c["xi"]) + COMPUERTA_MARGEN_MIN_PX   # margen en cada franja
    if mem.modo_curva:
        margen = margen * COMPUERTA_MARGEN_CURVA          # en curva la pista se corre mas entre frames
    return {"azul": _banda_vertical(c["xi"], c["ys"], margen, ancho, alto),
            "roja": _banda_vertical(c["xd"], c["ys"], margen, ancho, alto)}


def actualizar_compuerta(car):
    """Guarda el carril de este frame para filtrar el siguiente. Si se pierde el carril varios
    frames seguidos, olvida la zona (para poder volver a encontrarlo en cualquier parte)."""
    if not FILTRAR_FUERA_DE_PISTA:
        return
    if car["valido"]:
        mem.compuerta = {"ys": np.array([y for _, y in car["izq"]], dtype=float),
                         "xi": np.array([x for x, _ in car["izq"]], dtype=float),
                         "xd": np.array([x for x, _ in car["der"]], dtype=float)}
        mem.compuerta_perdido = 0
    else:
        mem.compuerta_perdido += 1
        if mem.compuerta_perdido > COMPUERTA_FRAMES_PERDIDO:
            mem.compuerta = None


# =====================================================================
#  2) Analisis del carril
# =====================================================================
def semi_estimada(i):
    """Separacion aprendida para la franja i (o la de la franja mas cercana que la tenga)."""
    semi = mem.semi
    if semi[i] is not None:
        return semi[i]
    for d in range(1, FRANJAS):
        for j in (i - d, i + d):
            if 0 <= j < FRANJAS and semi[j] is not None:
                alto = TAMANO_IMAGEN[1]
                inicio = alto * ZONA_INICIO
                paso = (alto - inicio) / FRANJAS
                yi, yj = inicio + (i + 0.5) * paso, inicio + (j + 0.5) * paso
                return semi[j] * max(yi - HORIZ_Y, 1.0) / max(yj - HORIZ_Y, 1.0)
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
        if ref is None or abs(ref) < px_x(5):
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
    """Selecciona una trayectoria completa y confirmada; nunca promedia objetos sueltos."""
    from seguimiento_carril import analizar
    res = analizar(rojo, azul, ancho, alto, HORIZ_Y)
    if res["valido"] and COMPENSAR_CENTRO:
        y_inicio = int(alto * ZONA_INICIO)
        alto_franja = (alto - y_inicio) // FRANJAS
        error = error_en_centro(res["centros"], ancho, y_inicio, alto_franja)
        if error is not None:
            res["error"] = error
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
                    " px (limite " + str(GROSOR_MAX_PX) + ")", (px_x(10), px_y(80)), FUENTE, 0.55, C_BLANCO, 2)

    # lo que se ignora se marca en gris con la palabra IGNORADO
    for bloques in (seg["bloques_r"], seg["bloques_a"]):
        if bloques is not None:
            zonas, _ = cv2.findContours(bloques, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for z in zonas:
                if cv2.contourArea(z) < AREA_MINIMA:
                    continue
                cv2.drawContours(frame, [z], -1, C_GRIS, 3)
                zx, zy, zw, zh = cv2.boundingRect(z)
                cv2.putText(frame, "IGNORADO", (zx, max(zy - px_y(8), px_y(20))), FUENTE, 0.6, C_GRIS, 2)

    # zona de pista esperada (amarillo) y lo de afuera que se ignora (gris)
    if seg["compuerta"] is not None:
        zonas, _ = cv2.findContours(seg["compuerta"], cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(frame, zonas, -1, C_AMARILLO, 1)
    if seg["fuera"] is not None:
        zonas, _ = cv2.findContours(seg["fuera"], cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for z in zonas:
            if cv2.contourArea(z) < AREA_MINIMA:
                continue
            cv2.drawContours(frame, [z], -1, C_GRIS, 2)
            zx, zy, zw, zh = cv2.boundingRect(z)
            cv2.putText(frame, "NO ES LINEA", (zx, max(zy - px_y(8), px_y(20))), FUENTE, 0.5, C_GRIS, 2)

    # --- Lineas roja y azul ---
    for mascara, color, nombre in ((rojo, C_ROJO, "Linea roja"),
                                   (azul, C_CELESTE, "Linea azul")):
        contornos, _ = cv2.findContours(mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in contornos:
            if cv2.contourArea(c) < AREA_MINIMA:
                continue
            cv2.drawContours(frame, [c], -1, color, 3)
            x, y, w, h = cv2.boundingRect(c)
            cv2.putText(frame, nombre, (x, max(y - px_y(8), px_y(20))), FUENTE, 0.6, color, 2)
    return frame


def dibujar_carril(frame, car, ancho, alto):
    """Marca central, poligono verde del carril, linea de centros y texto. Devuelve el frame."""
    cv2.line(frame, (ancho // 2, alto - px_y(40)), (ancho // 2, alto - px_y(10)), C_BLANCO, 2)
    for (x0, y1, x1, y2) in car.get("ignorados", []):      # grupos de color que el filtro NO tomo como linea
        cv2.rectangle(frame, (x0, y1), (x1, y2), C_GRIS, 1)
    if car.get("ignorados"):
        cv2.putText(frame, "Objetos descartados como lineas", (px_x(10), px_y(80)), FUENTE, 0.5, C_GRIS, 1)
    if car["valido"]:
        poligono = np.array(car["izq"] + car["der"][::-1], np.int32)
        capa = frame.copy()
        cv2.fillPoly(capa, [poligono], C_VERDE)
        frame = cv2.addWeighted(capa, 0.3, frame, 0.7, 0)
        cv2.polylines(frame, [np.array(car["centros"], np.int32)], False, C_AZUL, 3)
        for (cx, cy), tipo in zip(car["centros"], car["tipos"]):
            cv2.circle(frame, (int(cx), int(cy)), px_x(5), C_AZUL if tipo == "ambas" else C_MAGENTA, -1)
        cv2.putText(frame, ("CURVA " if mem.modo_curva else "") + "Carril (" + car["lineas"] + "): desvio centro " +
                    str(int(car["error"])) + " px (camara " + str(int(car["error_camara"])) + "), curva " +
                    str(int(car["rumbo"])), (px_x(10), px_y(30)), FUENTE, 0.55, C_VERDE, 2)
    else:
        cv2.putText(frame, "Carril: " + car.get("motivo", "no detectado"), (px_x(10), px_y(24)), FUENTE, 0.7, C_ROJO, 2)
    return frame
