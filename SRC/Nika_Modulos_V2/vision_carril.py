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
                    ANCHO_CARRIL_CM, FRANJAS_AJUSTE, PUNTOS_GUIA, ANCHO_MIN_PX, MIN_PX_UNA_LINEA, FILTRAR_BLOQUES,
                    GROSOR_MAX_PX, DEPURAR, AREA_MIN_ANALISIS, FILTRAR_FUERA_DE_PISTA, COMPUERTA_MARGEN_REL,
                    COMPUERTA_MARGEN_MIN_PX, COMPUERTA_FRAMES_PERDIDO, C_AMARILLO, LARGO_MIN_PX, SEPARACION_TOL,
                    COMPUERTA_DENTRO_MIN, COMPUERTA_MARGEN_CURVA, SEMI_RECHAZOS_REAPRENDER,
                    FILTRO_AGENTES, FILTRO_FALLBACK, CLUSTER_GAP_PX, ANCHO_LINEA_TOL, SEP_PAR_TOL,
                    SALTO_MAX_PX, PRIOR_FRAMES_MAX, SEP_PAR_TOL_PEGADO,
                    USAR_HISTERESIS_COLOR, ROJO_DEBIL_1, ROJO_DEBIL_2, AZUL_DEBIL, KERNEL_FINO, KERNEL_UNIR_V,
                    ROJA_MARGEN_IZQ_CURVA_PX, SALTO_MAX_CURVA_PX,
                    RUMBO_MAX_FRANJAS, RUMBO_MAX_PX, RUMBO_GIRO_FRANJAS, RUMBO_PESO_CERCA, RUMBO_ESPAN_PX, VIDEO_INFO,
                    PUNTOS_GUIA_RECTA, CURVA_ENTRAR_PX, CURVA_PREVIA_FRAC, COMPUERTA_MARGEN_REL_CURVA,
                    COMPUERTA_MARGEN_MIN_PX_CURVA, COMPUERTA_DENTRO_MIN_CURVA, SEPARACION_TOL_CURVA, ANCHO_LINEA_TOL_CURVA,
                    LARGO_MIN_PX_CURVA, AREA_MIN_ANALISIS_CURVA, VIDEO_CARRIL)
from memoria import mem
from camara import fila_a_cm, HORIZ_Y


# =====================================================================
#  1) Segmentacion por color
# =====================================================================
def en_zona_curva():
    """True si Nika esta en una curva o entrando a una (por el rumbo del frame anterior). En curva los filtros
    son mas flojos (la pista se ve mas ancha, inclinada y corrida) y las medidas son las de siempre."""
    return mem.modo_curva or abs(mem.ultimo_info.get("rumbo", 0.0)) >= CURVA_PREVIA_FRAC * CURVA_ENTRAR_PX


def puede_aprender_recta():
    """v10.4: True solo cuando Nika va en RECTA de verdad (ni en curva, ni entrando a una, ni con curva visible adelante).
    La separacion roja-azul y el ancho de las lineas SOLO se aprenden aqui: en curva la pista se ve inclinada y
    las medidas horizontales salen distintas, y contaminaban el promedio."""
    u = mem.ultimo_info
    rumbo_max = max(abs(u.get("rumbo", 0.0)), abs(u.get("rumbo_cerca", 0.0)))
    return (not mem.modo_curva) and mem.curva_frames == 0 and rumbo_max < CURVA_PREVIA_FRAC * CURVA_ENTRAR_PX


def limpiar(mascara):
    """Quita puntitos sueltos (OPEN) y tapa huecos pequenos (CLOSE)."""
    mascara = cv2.morphologyEx(mascara, cv2.MORPH_OPEN, KERNEL_FINO)     # 3x3: ya no borra las lineas lejanas (delgadas)
    mascara = cv2.morphologyEx(mascara, cv2.MORPH_CLOSE, KERNEL)
    return cv2.morphologyEx(mascara, cv2.MORPH_CLOSE, KERNEL_UNIR_V)     # une cortes a lo largo de la linea


def mascara_color(hsv, rangos_fuertes, rangos_debiles):
    """Mascara de un color con histeresis: lo fuerte siempre cuenta; lo apagado (sombra, reflejo, lejos)
    solo cuenta si esta pegado a algo fuerte. Asi una linea en sombra no se corta."""
    fuerte = cv2.inRange(hsv, *rangos_fuertes[0])
    for r in rangos_fuertes[1:]:
        fuerte |= cv2.inRange(hsv, *r)
    if not USAR_HISTERESIS_COLOR:
        return fuerte
    debil = fuerte.copy()
    for r in rangos_debiles:
        debil |= cv2.inRange(hsv, *r)
    n, etiquetas = cv2.connectedComponents(debil, connectivity=8)
    if n <= 1:
        return fuerte
    buenas = np.zeros(n, bool)
    buenas[np.unique(etiquetas[fuerte > 0])] = True      # manchas debiles que contienen algo fuerte
    buenas[0] = False                                      # la etiqueta 0 es el fondo
    return buenas[etiquetas].astype(np.uint8) * 255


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


def quitar_manchas_chicas(mascara):
    """Borra las manchas pequenas o CORTAS (ruido, cubos, objetos sueltos). Una linea de la pista
    es larga: si la mancha mide menos de LARGO_MIN_PX en su lado mas largo, no es una linea."""
    area_min, largo_min = ((AREA_MIN_ANALISIS_CURVA, LARGO_MIN_PX_CURVA) if en_zona_curva()
                           else (AREA_MIN_ANALISIS, LARGO_MIN_PX))
    if area_min <= 0 and largo_min <= 0:
        return mascara
    n, etiquetas, stats, _ = cv2.connectedComponentsWithStats(mascara, connectivity=8)
    area = stats[1:, cv2.CC_STAT_AREA]
    largo = np.maximum(stats[1:, cv2.CC_STAT_WIDTH], stats[1:, cv2.CC_STAT_HEIGHT])
    chicas = np.where((area < area_min) | (largo < largo_min))[0] + 1
    if len(chicas) == 0:
        return mascara
    mascara = mascara.copy()
    mascara[np.isin(etiquetas, chicas)] = 0
    return mascara


def segmentar(frame):
    """Devuelve un diccionario con las mascaras rojo/azul ya limpias y lo que se descarto."""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    rojo = limpiar(mascara_color(hsv, (ROJO_1, ROJO_2), (ROJO_DEBIL_1, ROJO_DEBIL_2)))
    azul = limpiar(mascara_color(hsv, (AZUL_CLARO,), (AZUL_DEBIL,)))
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
    """Donde se espera CADA linea, segun el carril del frame anterior: una franja angosta alrededor
    de la azul (borde izquierdo) y otra alrededor de la roja (borde derecho). El azul solo vale
    dentro de la franja azul y el rojo solo dentro de la roja; lo demas (afuera de la pista, o
    adentro del carril) se ignora. Devuelve {"azul": mascara, "roja": mascara} o None si todavia
    no hay carril conocido (entonces se mira toda la imagen)."""
    c = mem.compuerta
    if not FILTRAR_FUERA_DE_PISTA or c is None or mem.estado == "BUSCANDO":
        return None
    if en_zona_curva():
        rel, minimo = COMPUERTA_MARGEN_REL_CURVA, COMPUERTA_MARGEN_MIN_PX_CURVA
    else:
        rel, minimo = COMPUERTA_MARGEN_REL, COMPUERTA_MARGEN_MIN_PX
    margen = rel * (c["xd"] - c["xi"]) + minimo      # margen en cada franja
    if mem.modo_curva:
        margen = margen * COMPUERTA_MARGEN_CURVA          # en curva la pista se corre mas entre frames
    return {"azul": _banda_vertical(c["xi"], c["ys"], margen, ancho, alto),
            "roja": _banda_vertical(c["xd"], c["ys"], margen, ancho, alto)}


def _quedarse_con_lo_de_adentro(mascara, banda):
    """Una linea de la pista cae casi toda dentro de su franja. Una mancha que solo asoma un poco
    (un objeto pegado a la linea) se borra COMPLETA, no solo la parte de afuera.
    Devuelve (lo_que_se_queda, lo_que_se_borra)."""
    n, etiquetas = cv2.connectedComponents(mascara, connectivity=8)
    if n <= 1:
        return mascara, np.zeros_like(mascara)
    dentro = np.bincount(etiquetas[banda > 0].ravel(), minlength=n)    # pixeles de cada mancha dentro de la franja
    total = np.bincount(etiquetas.ravel(), minlength=n)
    buenas = dentro >= (COMPUERTA_DENTRO_MIN_CURVA if en_zona_curva() else COMPUERTA_DENTRO_MIN) * np.maximum(total, 1)
    buenas[0] = False                                                   # la etiqueta 0 es el fondo
    se_queda = np.where(buenas[etiquetas] & (banda > 0) & (mascara > 0), 255, 0).astype(np.uint8)
    return se_queda, cv2.bitwise_and(mascara, cv2.bitwise_not(se_queda))


def aplicar_compuerta(seg, compuerta):
    """Deja solo el azul que esta en la franja azul y el rojo que esta en la franja roja
    (lo borrado queda en seg['fuera'] para dibujarlo como FUERA DE PISTA)."""
    seg["compuerta"] = None
    if compuerta is None:
        return seg
    seg["azul"], fuera_azul = _quedarse_con_lo_de_adentro(seg["azul"], compuerta["azul"])
    seg["rojo"], fuera_roja = _quedarse_con_lo_de_adentro(seg["rojo"], compuerta["roja"])
    seg["fuera"] = cv2.bitwise_or(fuera_azul, fuera_roja)
    seg["compuerta"] = cv2.bitwise_or(compuerta["azul"], compuerta["roja"])
    return seg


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
        if mem.compuerta_perdido >= COMPUERTA_FRAMES_PERDIDO:
            mem.compuerta = None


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
                paso = (480 - int(480 * ZONA_INICIO)) // FRANJAS
                yi = int(480 * ZONA_INICIO) + (i + 0.5) * paso
                yj = int(480 * ZONA_INICIO) + (j + 0.5) * paso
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


# =====================================================================
#  2a) Filtro de AGENTES EXTERNOS: elegir que grupos de color son MIS lineas
# =====================================================================
def _lista_ancho(color):
    return mem.w_rojo if color == "roja" else mem.w_azul


def _ancho_esperado(color, i, ys):
    """Ancho tipico (px) de la linea en la franja i. Si esa franja no lo tiene, usa el de la mas
    cercana ajustado por la perspectiva (las franjas de abajo se ven mas anchas)."""
    w = _lista_ancho(color)
    if w[i] is not None:
        return w[i]
    for d in range(1, FRANJAS):
        for j in (i - d, i + d):
            if 0 <= j < FRANJAS and w[j] is not None:
                return w[j] * max(ys[i] - HORIZ_Y, 1.0) / max(ys[j] - HORIZ_Y, 1.0)
    return None


def _aprender_ancho(color, i, w_obs):
    """Aprende el ancho de la linea bajando rapido y subiendo lento: un objeto pegado que
    ensancha el grupo no puede 'enseñarle' a Nika que la linea es gorda."""
    w = _lista_ancho(color)
    if w[i] is None:
        w[i] = w_obs
    elif w_obs < w[i]:
        w[i] = 0.7 * w[i] + 0.3 * w_obs
    else:
        w[i] = 0.98 * w[i] + 0.02 * w_obs


def _olvidar_previos():
    mem.prev_xr = [None] * FRANJAS
    mem.prev_xa = [None] * FRANJAS
    mem.prev_perdido = 0


def _grupos(mascara, y1, y2, x_min, color, i, ys):
    """Separa lo de un color en la franja en GRUPOS de columnas pegadas (una linea, una media,
    un zapato...). De cada uno da: x (centro), masa, ancho (px) y los limites. Si el grupo es
    mucho mas ancho que la linea (linea + objeto pegado), el centro se calcula desde el borde de
    la linea que da al CARRIL: los objetos externos siempre se pegan por afuera."""
    sub = mascara[y1:y2, x_min:]
    perfil = np.count_nonzero(sub, axis=0)
    cols = np.flatnonzero(perfil)
    if len(cols) == 0:
        return []
    w_esp = _ancho_esperado(color, i, ys)
    grupos = []
    for g in np.split(cols, np.flatnonzero(np.diff(cols) > CLUSTER_GAP_PX) + 1):
        cuenta = perfil[g]
        masa = int(cuenta.sum())
        if masa < 50:
            continue
        x0, x1 = int(g[0]), int(g[-1])
        bloque = sub[:, x0:x1 + 1] > 0
        filas = bloque.any(axis=1)
        ancho_eq = masa / float(max(int(filas.sum()), 1))      # ancho medio por fila (no depende de la inclinacion)
        x = int((g * cuenta).sum() / masa) + x_min
        pegado = False
        if w_esp is not None and ancho_eq > (ANCHO_LINEA_TOL_CURVA if en_zona_curva() else ANCHO_LINEA_TOL) * w_esp:
            pegado = True
            b = bloque[filas]
            if color == "roja":     # el carril esta a la izquierda de la roja: vale su borde izquierdo
                borde = np.median(np.argmax(b, axis=1))
                x = int(x0 + x_min + borde + w_esp / 2.0)
            else:                   # el carril esta a la derecha de la azul: vale su borde derecho
                borde = np.median(b.shape[1] - 1 - np.argmax(b[:, ::-1], axis=1))
                x = int(x0 + x_min + borde - w_esp / 2.0)
        grupos.append({"x": x, "x0": x0 + x_min, "x1": x1 + x_min, "masa": masa,
                       "ancho": ancho_eq, "pegado": pegado, "color": color, "y1": y1, "y2": y2})
    return grupos


def _mejor_solo(grupos, color, i):
    """Con UNA sola linea visible: el grupo mas cercano a donde estaba en el frame anterior; sin
    historial, el de adentro (la roja es el borde derecho: la de mas a la izquierda; la azul, el
    borde izquierdo: la de mas a la derecha). Lo de afuera de la pista queda mas lejos."""
    if not grupos:
        return None
    previo = (mem.prev_xr if color == "roja" else mem.prev_xa)[i]
    if previo is not None:
        g = min(grupos, key=lambda g: abs(g["x"] - previo))
        salto = SALTO_MAX_CURVA_PX if en_zona_curva() else SALTO_MAX_PX
        return g if abs(g["x"] - previo) <= salto else None
    return min(grupos, key=lambda g: g["x"]) if color == "roja" else max(grupos, key=lambda g: g["x"])


def _parecido_a_linea(g, i, ys):
    """Que tan 'de linea' es un grupo (0 = perfecto): su ancho comparado con el aprendido."""
    w = _ancho_esperado(g["color"], i, ys)
    if w is None or w <= 0:
        return 0.0
    return abs(np.log(max(g["ancho"], 1.0) / w))


def _elegir_franja(rojo, azul, y1, y2, i, ancho, ys):
    """Decide que grupo rojo y que grupo azul son las lineas de MI carril en esta franja.
    Devuelve (grupo_azul o None, grupo_rojo o None, lista de rectangulos ignorados)."""
    en_curva = mem.modo_curva and IGNORAR_AZUL_EN_CURVA
    gr = _grupos(rojo, y1, y2, 0, "roja", i, ys)
    ga = [] if en_curva else _grupos(azul, y1, y2, 0, "azul", i, ys)

    # 1) Las dos lineas: el par azul -> roja (la roja a la DERECHA de la azul) que mejor cuadra con
    #    la separacion aprendida; sin referencia, el par mas cercano. Las medias/zapatos de afuera
    #    quedan mas lejos o del lado equivocado, asi que no entran en el par.
    ref = semi_estimada(i)
    mejor = None
    for a in ga:
        for r in gr:
            sep = r["x"] - a["x"]
            if sep < ANCHO_MIN_PX:
                continue
            if ref is not None and abs(ref) > 5:
                costo = abs(sep / 2.0 - abs(ref)) / abs(ref)
                # un grupo anormalmente ancho (media, zapato) solo vale si, tras quitarle lo pegado, cae donde debe
                if costo > (SEP_PAR_TOL_PEGADO if (a["pegado"] or r["pegado"]) else SEP_PAR_TOL):
                    continue
            else:
                costo = abs((a["x"] + r["x"]) / 2.0 - ancho / 2.0) / ancho + 0.15 * sep / ancho
            # Evita elegir otro carril solo porque tiene un ancho parecido.
            for g, previo in ((a, mem.prev_xa[i]), (r, mem.prev_xr[i])):
                if previo is not None:
                    costo += 0.35 * abs(g["x"] - previo) / ancho
            if mejor is None or costo < mejor[0]:
                mejor = (costo, a, r)
    if mejor is not None:
        g_a, g_r = mejor[1], mejor[2]
    else:
        # 2) Una sola linea (curva, linea tapada...) o un par que no cuadra
        g_a = _mejor_solo(ga, "azul", i)
        if ROJA_A_LA_DERECHA:
            margen_izq = ROJA_MARGEN_IZQ_CURVA_PX if mem.modo_curva else ROJA_MARGEN_IZQ_PX
            x_min = (g_a["x"] + ANCHO_MIN_PX // 2) if g_a is not None else (ancho // 2 - margen_izq)
        else:
            x_min = 0
        g_r = _mejor_solo(_grupos(rojo, y1, y2, max(0, int(x_min)), "roja", i, ys), "roja", i)
        if g_a is not None and g_r is not None:
            # hay azul Y roja pero no forman un carril: una de las dos es un objeto. Se queda con la que mas parece linea.
            if _parecido_a_linea(g_a, i, ys) < _parecido_a_linea(g_r, i, ys):
                g_r = None
            else:
                g_a = None

    ignorados = []
    elegidos = [g for g in (g_a, g_r) if g is not None]
    for g in ga + gr:
        if not any(g["x0"] <= e["x1"] and e["x0"] <= g["x1"] for e in elegidos):
            ignorados.append((g["x0"], g["y1"], g["x1"], g["y2"]))
    return g_a, g_r, ignorados


# =====================================================================
#  2b) Analisis del carril
# =====================================================================
def _analizar(rojo, azul, ancho, alto, filtro):
    semi = mem.semi
    aprender = puede_aprender_recta()       # v10.4: separacion y anchos solo se aprenden en recta
    y_inicio = int(alto * ZONA_INICIO)
    alto_franja = (alto - y_inicio) // FRANJAS
    ys = [y_inicio + i * alto_franja + alto_franja // 2 for i in range(FRANJAS)]
    centros, izq, der, tipos, ignorados = [], [], [], [], []
    n = {"ambas": 0, "roja": 0, "azul": 0}
    nuevo_xr, nuevo_xa = [None] * FRANJAS, [None] * FRANJAS
    for i in range(FRANJAS):
        y1 = y_inicio + i * alto_franja
        y2 = y1 + alto_franja
        ym = (y1 + y2) // 2
        g_a = g_r = None
        if filtro:
            g_a, g_r, ign = _elegir_franja(rojo, azul, y1, y2, i, ancho, ys)
            ignorados += ign
            xa = g_a["x"] if g_a else None
            xr = g_r["x"] if g_r else None
            ma = g_a["masa"] if g_a else 0
            mr = g_r["masa"] if g_r else 0
        else:
            xa = centro_x(azul, y1, y2)
            if mem.modo_curva and IGNORAR_AZUL_EN_CURVA:
                xa = None               # en curva la linea azul (interna) se ignora
            if ROJA_A_LA_DERECHA:
                # solo cuenta la roja que esta a la derecha de la azul (la del otro carril queda fuera)
                margen_izq = ROJA_MARGEN_IZQ_CURVA_PX if mem.modo_curva else ROJA_MARGEN_IZQ_PX
                x_min_roja = (xa + ANCHO_MIN_PX // 2) if xa is not None else (ancho // 2 - margen_izq)
            else:
                x_min_roja = 0
            xr = centro_x_desde(rojo, y1, y2, x_min_roja)
            ma = cv2.countNonZero(azul[y1:y2, :])
            mr = cv2.countNonZero(rojo[y1:y2, max(0, int(x_min_roja)):])
        c = None
        tipo = None
        mitad = 0.0
        if xr is not None and xa is not None and abs(xr - xa) >= ANCHO_MIN_PX:
            nuevo = (xr - xa) / 2.0
            if ROJA_A_LA_DERECHA:
                nuevo = abs(nuevo)
            conocida = semi_estimada(i)
            sep_tol = SEPARACION_TOL_CURVA if en_zona_curva() else SEPARACION_TOL
            if (sep_tol > 0 and conocida is not None and
                    abs(abs(nuevo) - abs(conocida)) > sep_tol * abs(conocida)):
                # azul y roja no estan a la distancia de siempre: una NO es de la pista, esta franja se salta.
                # Pero si pasa muchos frames seguidos, lo raro es el valor aprendido: se olvida y se reaprende.
                mem.semi_rechazos[i] += 1
                if mem.semi_rechazos[i] >= SEMI_RECHAZOS_REAPRENDER:
                    semi[i] = None
                    mem.semi_rechazos[i] = 0
            else:
                mem.semi_rechazos[i] = 0
                if semi[i] is None:
                    # franja sin medida: solo se aprende en recta (en curva se usa la de la franja vecina). Unica excepcion:
                    # si NO hay ninguna medida todavia (arranque), se acepta la primera para no quedar ciego.
                    if aprender or all(s is None for s in semi):
                        semi[i] = nuevo
                elif aprender:
                    semi[i] = 0.9 * semi[i] + 0.1 * nuevo
                c, tipo, mitad = (xr + xa) / 2.0, "ambas", abs(xr - xa) / 2.0
        elif xr is not None and xa is None and mr >= MIN_PX_UNA_LINEA:
            ref = semi_estimada(i)
            if ref is not None:
                if ROJA_A_LA_DERECHA:
                    ref = abs(ref)  # la roja es el borde derecho: el centro queda a la izquierda de ella
                c, tipo, mitad = xr - ref, "roja", abs(ref)
        elif xa is not None and xr is None and ma >= MIN_PX_UNA_LINEA:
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
            if filtro:      # recuerda donde esta cada linea y que tan ancha es (solo lo que se uso de verdad)
                if tipo in ("ambas", "roja") and g_r is not None:
                    nuevo_xr[i] = xr
                    if aprender and not g_r["pegado"]:
                        _aprender_ancho("roja", i, g_r["ancho"])
                if tipo in ("ambas", "azul") and g_a is not None:
                    nuevo_xa[i] = xa
                    if aprender and not g_a["pegado"]:
                        _aprender_ancho("azul", i, g_a["ancho"])

    res = {"valido": len(centros) >= 2, "centros": centros, "izq": izq, "der": der,
           "tipos": tipos, "lineas": "ninguna", "error": 0.0, "error_camara": 0.0, "rumbo": 0.0,
           "error_recta": 0.0, "rumbo_recta": 0.0, "rumbo_cerca": 0.0,
           "ignorados": ignorados, "fallback": False}
    if filtro:
        if res["valido"]:
            mem.prev_xr, mem.prev_xa, mem.prev_perdido = nuevo_xr, nuevo_xa, 0
        else:
            mem.prev_perdido += 1
            if mem.prev_perdido > PRIOR_FRAMES_MAX:
                _olvidar_previos()
    if not res["valido"]:
        return res
    if n["ambas"] >= n["roja"] + n["azul"]:
        res["lineas"] = "ambas"
    elif n["roja"] >= n["azul"]:
        res["lineas"] = "solo roja"
    else:
        res["lineas"] = "solo azul"
    cercanos = centros[-max(1, PUNTOS_GUIA):]                 # los PUNTOS_GUIA (3) puntos mas cercanos al robot
    res["error"] = sum(c for c, _ in cercanos) / len(cercanos) - ancho / 2.0
    res["error_camara"] = res["error"]                         # lo que ve la camara (punto adelante)
    if COMPENSAR_CENTRO:
        e_centro = error_en_centro(centros, ancho, y_inicio, alto_franja)
        if e_centro is not None:
            res["error"] = e_centro                            # desvio en el centro fisico del robot
    # --- RUMBO de siempre: todas las franjas, sin pesos (es el que decide si hay curva y como se toma) ---
    if len(centros) >= 3:                                     # curva = cuanto se corre el carril hacia un lado
        xs = np.array([c for c, _ in centros], dtype=float)
        yy = np.array([y for _, y in centros], dtype=float)
        pendiente = np.polyfit(yy, xs, 1)[0]
        res["rumbo"] = float(-pendiente * (yy.max() - yy.min()))
    else:
        res["rumbo"] = float(centros[0][0] - centros[-1][0])
    # --- Medidas SOLO PARA RECTAS: se guian mas por las franjas cercanas y casi no hacen caso a las lejanas ---
    cerca_r = centros[-max(1, PUNTOS_GUIA_RECTA):]
    res["error_recta"] = sum(c for c, _ in cerca_r) / len(cerca_r) - ancho / 2.0
    res["rumbo_recta"] = res["rumbo"]
    res["rumbo_cerca"] = res["rumbo"]
    if len(centros) >= 3:
        # --- RUMBO CERCANO: lo mismo pero con las RUMBO_GIRO_FRANJAS franjas mas cercanas. Es el que usa el GIRO:
        # asi el robot empieza a girar cuando la curva ya esta cerca, no cuando la ve al fondo de la imagen.
        usadas = centros[-max(3, RUMBO_GIRO_FRANJAS):]
        xs_c = np.array([c for c, _ in usadas], dtype=float)
        yy_c = np.array([y for _, y in usadas], dtype=float)
        span_c = float(yy_c.max() - yy_c.min())
        t_c = (yy_c - yy_c.min()) / max(1.0, span_c)
        pesos_c = np.sqrt(1.0 + (RUMBO_PESO_CERCA - 1.0) * t_c)
        pend_c = np.polyfit(yy_c, xs_c, 1, w=pesos_c)[0]
        res["rumbo_cerca"] = float(-pend_c * (RUMBO_ESPAN_PX if span_c >= 120 else span_c))
        usados = centros[-max(3, RUMBO_MAX_FRANJAS):]          # solo las franjas mas CERCANAS
        xs = np.array([c for c, _ in usados], dtype=float)
        yy = np.array([y for _, y in usados], dtype=float)
        span = float(yy.max() - yy.min())
        t = (yy - yy.min()) / max(1.0, span)                   # 0 = la mas lejana usada ... 1 = la mas cercana
        pesos = np.sqrt(1.0 + (RUMBO_PESO_CERCA - 1.0) * t)    # las cercanas pesan mas en el ajuste
        pendiente = np.polyfit(yy, xs, 1, w=pesos)[0]
        espan = RUMBO_ESPAN_PX if span >= 120 else span        # con muy pocas franjas no se extrapola (seria puro ruido)
        res["rumbo_recta"] = float(-pendiente * espan)
    for clave in ("rumbo", "rumbo_cerca", "rumbo_recta"):      # recorta los picos de ruido del rumbo (ver RUMBO_MAX_PX)
        res[clave] = max(-RUMBO_MAX_PX, min(RUMBO_MAX_PX, res[clave]))
    return res


def estado_aprendizaje():
    return {k: (v.copy() if isinstance(v, list) else v) for k in
            ("semi", "semi_rechazos", "w_rojo", "w_azul", "prev_xr", "prev_xa", "prev_perdido")
            for v in [getattr(mem, k)]}


def restaurar_aprendizaje(estado):
    for k, v in estado.items():
        setattr(mem, k, v.copy() if isinstance(v, list) else v)


def analizar_carril(rojo, azul, ancho, alto):
    """Los intentos fallidos no contaminan la geometria aprendida."""
    inicial = estado_aprendizaje()
    res = _analizar(rojo, azul, ancho, alto, FILTRO_AGENTES)
    if res["valido"]:
        return res
    restaurar_aprendizaje(inicial)
    if FILTRO_AGENTES and FILTRO_FALLBACK:
        # Reintentar con grupos, pero sin posiciones antiguas; nunca promediar objetos de todo el cuadro.
        _olvidar_previos()
        res2 = _analizar(rojo, azul, ancho, alto, True)
        if res2["valido"]:
            return res2
        restaurar_aprendizaje(inicial)
    mem.prev_perdido += 1
    if mem.prev_perdido >= PRIOR_FRAMES_MAX:
        _olvidar_previos()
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
    if not VIDEO_INFO and not DEPURAR:
        if VIDEO_CARRIL:                # pantalla limpia: solo los contornos de las lineas roja y azul detectadas
            for mascara, color, nombre in ((rojo, C_ROJO, "Linea roja"), (azul, C_CELESTE, "Linea azul")):
                contornos, _ = cv2.findContours(mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                for cnt in contornos:
                    if cv2.contourArea(cnt) < AREA_MINIMA:
                        continue
                    cv2.drawContours(frame, [cnt], -1, color, 2)
                    x, y, w, h = cv2.boundingRect(cnt)
                    cv2.putText(frame, nombre, (x, max(y - 8, 20)), FUENTE, 0.5, color, 1)
        return frame
    if DEPURAR:
        frame = cv2.bitwise_and(frame, frame, mask=cv2.bitwise_or(rojo, azul))
        cv2.putText(frame, "grosor linea: roja " + str(int(seg["grosor_r"])) + " px, azul " + str(int(seg["grosor_a"])) +
                    " px (limite " + str(GROSOR_MAX_PX) + ")", (10, 80), FUENTE, 0.55, C_BLANCO, 2)

    # diagnostico: cuantos pixeles de cada color ve (si estan en 0, el problema es el COLOR; si no, el filtro del carril)
    cv2.putText(frame, "px rojo %d | px azul %d" % (cv2.countNonZero(rojo), cv2.countNonZero(azul)),
                (10, 155), FUENTE, 0.5, C_BLANCO, 1)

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

    # zona de pista esperada (amarillo) y lo de afuera que se ignora (gris)
    if seg["compuerta"] is not None:
        zonas, _ = cv2.findContours(seg["compuerta"], cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(frame, zonas, -1, C_AMARILLO, 1)
        zonas, _ = cv2.findContours(seg["fuera"], cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for z in zonas:
            if cv2.contourArea(z) < AREA_MINIMA:
                continue
            cv2.drawContours(frame, [z], -1, C_GRIS, 2)
            zx, zy, zw, zh = cv2.boundingRect(z)
            cv2.putText(frame, "FUERA DE PISTA", (zx, max(zy - 8, 20)), FUENTE, 0.5, C_GRIS, 2)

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
    if not VIDEO_INFO:                  # pantalla limpia: carril verde + linea azul del centro (o el aviso si no hay carril)
        if car["valido"]:
            if VIDEO_CARRIL:
                poligono = np.array(car["izq"] + car["der"][::-1], np.int32)
                capa = frame.copy()
                cv2.fillPoly(capa, [poligono], C_VERDE)
                frame = cv2.addWeighted(capa, 0.3, frame, 0.7, 0)
                cv2.polylines(frame, [np.array(car["centros"], np.int32)], False, C_AZUL, 3)
                for (cx, cy), tipo in zip(car["centros"], car["tipos"]):
                    cv2.circle(frame, (int(cx), int(cy)), 5, C_AZUL if tipo == "ambas" else C_MAGENTA, -1)
        else:
            cv2.putText(frame, "SIN CARRIL", (10, 25), FUENTE, 0.6, C_ROJO, 2)
        return frame
    cv2.line(frame, (ancho // 2, alto - 40), (ancho // 2, alto - 10), C_BLANCO, 2)
    for (x0, y1, x1, y2) in car.get("ignorados", []):      # grupos de color que el filtro NO tomo como linea
        cv2.rectangle(frame, (x0, y1), (x1, y2), C_GRIS, 1)
    if car.get("ignorados"):
        cv2.putText(frame, "IGNORADO: objeto fuera de la pista", (10, 80), FUENTE, 0.5, C_GRIS, 1)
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