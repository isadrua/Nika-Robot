"""Seleccion estructural del carril. No importa ni acciona hardware.

El color propone candidatos; la geometria y el historial deciden cuales son pista.
Cada frame se evalua sin modificar el modelo hasta validar una trayectoria completa.
"""
import cv2
import numpy as np

import config as cfg
from memoria import mem


def _vacio(forma, motivo="sin trayectoria coherente"):
    return {"valido": False, "centros": [], "izq": [], "der": [], "tipos": [],
            "lineas": "ninguna", "error": 0.0, "error_camara": 0.0, "rumbo": 0.0,
            "ignorados": [], "fallback": False, "confianza": 0.0, "motivo": motivo,
            "mascaras_lineas": {c: np.zeros(forma, np.uint8) for c in ("rojo", "azul")}}


def _referencia(valores, i, ys, horizonte):
    if valores[i] is not None:
        return valores[i]
    conocidos = [j for j, v in enumerate(valores) if v is not None]
    if not conocidos:
        return None
    j = min(conocidos, key=lambda j: abs(i - j))
    return valores[j] * max(ys[i] - horizonte, 1.0) / max(ys[j] - horizonte, 1.0)


def _grupos(mascara, y1, y2, color, esperado):
    sub = mascara[y1:y2]
    cols = np.flatnonzero(np.any(sub, axis=0))
    grupos = []
    if not len(cols):
        return grupos
    for g in np.split(cols, np.flatnonzero(np.diff(cols) > cfg.CLUSTER_GAP_PX) + 1):
        x0, x1 = int(g[0]), int(g[-1])
        bloque = sub[:, x0:x1 + 1] > 0
        cantidades = bloque.sum(axis=1)
        filas = np.flatnonzero(cantidades)
        masa = int(cantidades.sum())
        if (masa < cfg.area_px(50) or
                len(filas) < cfg.CARRIL_COBERTURA_MIN * (y2 - y1)):
            continue
        b = bloque[filas]
        izquierda = np.argmax(b, axis=1) + x0
        derecha = b.shape[1] - 1 - np.argmax(b[:, ::-1], axis=1) + x0
        ancho = float(np.median(cantidades[filas]))
        centros = (izquierda + derecha) / 2.0
        pegado = esperado is not None and ancho > cfg.ANCHO_LINEA_TOL * esperado
        if pegado:
            # Conservar el borde interior de una cinta unida a algo por fuera.
            roja_derecha = cfg.ROJA_A_LA_DERECHA or not any(v is not None and v < 0 for v in mem.semi)
            borde_izquierdo = (color == "rojo") == roja_derecha
            centros = izquierda + esperado / 2.0 if borde_izquierdo else derecha - esperado / 2.0
        grupos.append({"x": float(np.median(centros)), "x0": x0, "x1": x1,
                       "ancho": ancho, "masa": masa, "pegado": pegado,
                       "filas": filas + y1, "xs": centros, "y1": y1, "y2": y2,
                       "color": color, "esperado": esperado})
    return grupos


def _candidatos(gr, ga, i, ys, horizonte, modelo, usar_prior):
    ref = _referencia(mem.semi, i, ys, horizonte) if modelo is not None else None
    candidatos = []

    def agregar(a, r, sep):
        if a is None or r is None:
            visible = r if a is None else a
            if visible["masa"] < cfg.MIN_PX_UNA_LINEA:
                return
        centro = ((a["x"] if a is not None else r["x"] - sep) +
                  (r["x"] if r is not None else a["x"] + sep)) / 2.0
        costo = 0.0
        if ref is not None:
            diferencia = abs(sep / (2.0 * ref) - 1.0)
            limite = cfg.SEP_PAR_TOL_PEGADO if any(g is not None and g["pegado"] for g in (a, r)) else cfg.CARRIL_SEP_TOL
            if diferencia > limite:
                return
            costo += diferencia
        for g in (a, r):
            if g is None:
                costo += 0.22
                continue
            if g["pegado"]:
                costo += 0.20
            elif g["ancho"] / abs(sep) > cfg.CARRIL_ANCHO_LINEA_MAX_REL:
                return
            if g["esperado"] is not None and not g["pegado"]:
                costo += 0.15 * abs(np.log(max(g["ancho"], 1) / g["esperado"]))
            if usar_prior:
                previo = modelo[g["color"]][i]
                if previo is not None:
                    salto = abs(g["x"] - previo)
                    limite_salto = cfg.SALTO_MAX_PX * (1.4 if mem.modo_curva else 1.0)
                    if salto > limite_salto:
                        return
                    costo += 0.8 * salto / limite_salto
        candidatos.append({"a": a, "r": r, "c": centro, "sep": sep, "costo": costo,
                           "par": a is not None and r is not None})

    for a in ga:
        for r in gr:
            sep = r["x"] - a["x"]
            if abs(sep) < cfg.ANCHO_MIN_PX or (cfg.ROJA_A_LA_DERECHA and sep < 0):
                continue
            if ref is not None and sep * ref <= 0:
                continue
            agregar(a, r, sep)
            if len(candidatos) > cfg.CARRIL_MAX_CANDIDATOS:
                return None
    # Una sola cinta solo prolonga un carril confirmado y reciente.
    if usar_prior and ref is not None and mem.carril_sin_par < cfg.PRIOR_FRAMES_MAX:
        for a in ga:
            if not a["pegado"]:
                agregar(a, None, 2.0 * ref)
        for r in gr:
            if not r["pegado"]:
                agregar(None, r, 2.0 * ref)
    if len(candidatos) > cfg.CARRIL_MAX_CANDIDATOS:
        return None
    return sorted(candidatos, key=lambda c: c["costo"])


def _enlazar(candidatos, ys, horizonte):
    """Busqueda acotada de trayectorias desde las franjas cercanas hacia las lejanas.

    La continuidad local permite curvas; no se fuerza una recta sobre toda la imagen.
    """
    haces = [(0.0, [])]
    for i in range(cfg.FRANJAS - 1, -1, -1):
        siguientes = []
        for puntaje, camino in haces:
            siguientes.append((puntaje - 0.35, camino))
            if not camino and i < cfg.FRANJAS - 3:
                continue
            for c in candidatos[i]:
                costo = c["costo"]
                if camino:
                    j, ultimo = camino[-1]
                    hueco = j - i
                    if hueco > 3 or c["sep"] * ultimo["sep"] <= 0:
                        continue
                    delta = c["c"] - ultimo["c"]
                    if abs(delta) > cfg.CARRIL_SALTO_FRANJA_PX * hueco:
                        continue
                    perspectiva = max(ys[i] - horizonte, 1.0) / max(ys[j] - horizonte, 1.0)
                    cambio_ancho = abs(c["sep"] / (ultimo["sep"] * perspectiva) - 1.0)
                    if cambio_ancho > cfg.CARRIL_PERSPECTIVA_TOL:
                        continue
                    costo += 0.35 * cambio_ancho
                    if len(camino) >= 2:
                        k, anterior = camino[-2]
                        pendiente = (ultimo["c"] - anterior["c"]) / (ys[j] - ys[k])
                        residuo = abs(delta - pendiente * (ys[i] - ys[j]))
                        if residuo > cfg.CARRIL_CURVATURA_PX * hueco:
                            continue
                        costo += 0.20 * residuo / (cfg.CARRIL_CURVATURA_PX * hueco)
                siguientes.append((puntaje + 1.3 - 0.4 * costo, camino + [(i, c)]))
        # Conservar diversidad de trayectorias, en vez de 64 variantes de un mismo par.
        diversos, firmas = [], set()
        for item in sorted(siguientes, key=lambda s: s[0], reverse=True):
            firma = tuple((j, round(c["c"] / cfg.px_x(12)), round(c["sep"] / cfg.px_x(12))) for j, c in item[1])
            if firma not in firmas:
                firmas.add(firma)
                diversos.append(item)
            if len(diversos) >= 64:
                break
        haces = diversos
    return haces


def _firma(camino):
    return {i: (c["c"], c["sep"]) for i, c in camino}


def _compatible(primero, segundo):
    comunes = set(primero) & set(segundo)
    return (len(comunes) >= cfg.CARRIL_MIN_PARES_INICIO and
            np.median([abs(primero[i][0] - segundo[i][0]) for i in comunes]) <= cfg.SALTO_MAX_PX / 2.0 and
            np.median([abs(primero[i][1] / segundo[i][1] - 1.0) for i in comunes]) <= 0.20)


def _fallo(forma, motivo):
    mem.carril_perdido += 1
    mem.carril_pendiente = None
    mem.carril_confirmaciones = 0
    if mem.carril_perdido > cfg.PRIOR_FRAMES_MAX:
        mem.carril_modelo = None
        mem.semi = [None] * cfg.FRANJAS
        mem.w_rojo = [None] * cfg.FRANJAS
        mem.w_azul = [None] * cfg.FRANJAS
    return _vacio(forma, motivo)


def analizar(rojo, azul, ancho, alto, horizonte):
    inicio = int(alto * cfg.ZONA_INICIO)
    limites = np.linspace(inicio, alto, cfg.FRANJAS + 1, dtype=int)
    ys = (limites[:-1] + limites[1:]) / 2.0
    forma = rojo.shape
    contexto = "giro13" if mem.t13 == "girando" else ("buscando" if mem.estado == "BUSCANDO" else "normal")
    if contexto != mem.carril_contexto and contexto != "normal":
        # Una maniobra deliberada puede apuntar a otro tramo de pista.
        mem.carril_modelo = None
        mem.carril_pendiente = None
        mem.carril_confirmaciones = 0
        mem.carril_sin_par = 0
        mem.carril_perdido = 0
        mem.semi = [None] * cfg.FRANJAS
        mem.w_rojo = [None] * cfg.FRANJAS
        mem.w_azul = [None] * cfg.FRANJAS
    mem.carril_contexto = contexto
    modelo = mem.carril_modelo
    usar_prior = modelo is not None and mem.carril_perdido <= cfg.PRIOR_FRAMES_MAX
    adquirir = not usar_prior or mem.carril_perdido > 0
    grupos, candidatos = [], []
    for i in range(cfg.FRANJAS):
        wr = _referencia(mem.w_rojo, i, ys, horizonte) if modelo is not None else None
        wa = _referencia(mem.w_azul, i, ys, horizonte) if modelo is not None else None
        gr = _grupos(rojo, limites[i], limites[i + 1], "rojo", wr)
        ga = _grupos(azul, limites[i], limites[i + 1], "azul", wa)
        grupos.append(gr + ga)
        propuestos = _candidatos(gr, ga, i, ys, horizonte, modelo, usar_prior)
        if propuestos is None:
            return _fallo(forma, "demasiados candidatos: escena ambigua")
        candidatos.append(propuestos)
    haces = _enlazar(candidatos, ys, horizonte)
    elegibles = []
    for puntaje, camino in haces:
        if len(camino) < cfg.CARRIL_MIN_FRANJAS:
            continue
        if ys[camino[0][0]] - ys[camino[-1][0]] < (alto - inicio) * 0.40:
            continue
        pares = sum(c["par"] for _, c in camino)
        if adquirir and pares < cfg.CARRIL_MIN_PARES_INICIO:
            continue
        elegibles.append((puntaje, camino))
    if not elegibles:
        return _fallo(forma, "soporte o geometria insuficiente")
    puntaje, camino = elegibles[0]
    firma = _firma(camino)
    # Dos carriles diferentes con puntuacion similar requieren nueva observacion.
    for otro_puntaje, otro in elegibles[1:]:
        otra = _firma(otro)
        comunes = set(firma) & set(otra)
        if len(comunes) < cfg.CARRIL_MIN_PARES_INICIO:
            continue
        diferencia = np.median([abs(firma[i][0] - otra[i][0]) for i in comunes])
        diferencia_sep = np.median([abs(firma[i][1] / otra[i][1] - 1.0) for i in comunes])
        distinta = diferencia > cfg.SALTO_MAX_PX / 2.0 or diferencia_sep > cfg.CARRIL_SEP_TOL
        if distinta and (puntaje - otro_puntaje) / max(len(camino), 1) < cfg.CARRIL_AMBIGUEDAD:
            return _fallo(forma, "dos trayectorias ambiguas")
    if adquirir:
        pendiente = mem.carril_pendiente
        mem.carril_confirmaciones = mem.carril_confirmaciones + 1 if pendiente is not None and _compatible(firma, pendiente) else 1
        mem.carril_pendiente = firma
        if mem.carril_confirmaciones < cfg.CARRIL_CONFIRMAR_FRAMES:
            return _vacio(forma, "confirmando carril %d/%d" % (mem.carril_confirmaciones, cfg.CARRIL_CONFIRMAR_FRAMES))

    # Commit unico: solo esta trayectoria puede modificar el modelo aprendido.
    resultado = _vacio(forma)
    resultado.update(valido=True, motivo="carril confirmado", confianza=len(camino) / cfg.FRANJAS)
    nuevo = {"rojo": [None] * cfg.FRANJAS, "azul": [None] * cfg.FRANJAS}
    n_pares = 0
    for i, c in sorted(camino):
        y = int(ys[i])
        mitad = abs(c["sep"]) / 2.0
        resultado["centros"].append((c["c"], y))
        resultado["izq"].append((c["c"] - mitad, y))
        resultado["der"].append((c["c"] + mitad, y))
        resultado["tipos"].append("ambas" if c["par"] else ("roja" if c["r"] is not None else "azul"))
        fiable_para_aprender = c["par"] and all(not g["pegado"] and
                (g["esperado"] is None or g["ancho"] <= 1.25 * g["esperado"])
                for g in (c["a"], c["r"]))
        if c["par"]:
            n_pares += 1
        if fiable_para_aprender:
            semi = c["sep"] / 2.0
            mem.semi[i] = semi if mem.semi[i] is None else 0.95 * mem.semi[i] + 0.05 * semi
        for g in (c["a"], c["r"]):
            if g is None:
                continue
            color = g["color"]
            nuevo[color][i] = g["x"]
            ws = mem.w_rojo if color == "rojo" else mem.w_azul
            if fiable_para_aprender:
                alfa = 0.20 if ws[i] is not None and g["ancho"] < ws[i] else 0.01
                ws[i] = g["ancho"] if ws[i] is None else (1 - alfa) * ws[i] + alfa * g["ancho"]
            radio = (g["esperado"] if g["pegado"] else g["ancho"]) * 0.6
            mascara = resultado["mascaras_lineas"][color]
            fuente = rojo if color == "rojo" else azul
            for fila, x in zip(g["filas"], g["xs"]):
                x0, x1 = max(0, int(x - radio)), min(ancho, int(x + radio) + 1)
                mascara[fila, x0:x1] = fuente[fila, x0:x1]
    usados = {id(g) for _, c in camino for g in (c["a"], c["r"]) if g is not None}
    resultado["ignorados"] = [(g["x0"], g["y1"], g["x1"], g["y2"]) for gs in grupos for g in gs if id(g) not in usados]
    tipos = resultado["tipos"]
    resultado["lineas"] = "ambas" if tipos.count("ambas") >= len(tipos) / 2 else ("solo roja" if tipos.count("roja") >= tipos.count("azul") else "solo azul")
    centros = resultado["centros"]
    resultado["error"] = resultado["error_camara"] = float(np.mean([x for x, _ in centros[-3:]]) - ancho / 2.0)
    # Pendiente de la trayectoria seleccionada, en las mismas unidades de px del control.
    xs, yy = np.array(centros, dtype=float).T
    resultado["rumbo"] = float(-np.polyfit(yy, xs, 1)[0] * (yy.max() - yy.min()))
    # Conservar posiciones no observadas solo mientras el historial sigue reciente.
    if usar_prior:
        for color in nuevo:
            nuevo[color] = [v if v is not None else modelo[color][i] for i, v in enumerate(nuevo[color])]
    mem.carril_modelo = nuevo
    mem.carril_sin_par = 0 if n_pares >= cfg.CARRIL_MIN_PARES_INICIO else mem.carril_sin_par + 1
    mem.carril_perdido = 0
    mem.carril_pendiente = None
    mem.carril_confirmaciones = 0
    return resultado
