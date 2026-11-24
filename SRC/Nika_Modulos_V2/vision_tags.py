"""
vision_tags.py  -  LEER LOS MARCADORES (AprilTag / ArUco)
==========================================================
Busca los tags en la imagen, se queda solo con los que estan en la tabla TAGS del config.py
y mide su tamano en pixeles (mas grande = mas cerca). Tambien los dibuja con su nombre.
"""
import cv2
import numpy as np

from config import (TAG_INDICACION, TAGS, FAMILIAS_ACTIVAS, TAG_MIN_PX, PARAR_A_CM, TAG_PX_A_PARAR, META_VENTANA,
                    FUENTE, C_VERDE, C_NARANJA, C_AZUL, C_GRIS, C_CELESTE, C_AMARILLO, VIDEO_INFO,
                    TAG_MIN_PX_ESPECIAL, TAG13_IZQUIERDA_ESTACIONES)
from memoria import mem

_familias = {
    "AprilTag 36h11": cv2.aruco.DICT_APRILTAG_36h11,
    "ArUco 6x6": cv2.aruco.DICT_6X6_250,
}
detectores = {}
for _nombre in FAMILIAS_ACTIVAS:
    detectores[_nombre] = cv2.aruco.ArucoDetector(
        cv2.aruco.getPredefinedDictionary(_familias[_nombre]),
        cv2.aruco.DetectorParameters())


def tag_a_cm(tamano):
    """Distancia estimada a un tag segun su tamano en pixeles (mas grande = mas cerca).
    Se calibra con TAG_PX_A_PARAR: ese tamano equivale a PARAR_A_CM."""
    return PARAR_A_CM * TAG_PX_A_PARAR / max(tamano, 1.0)


def detectar_tags(gris, escala=1.0):
    """Devuelve una lista de (id, puntos_de_las_4_esquinas, tamano_px) solo con tags validos.
    'gris' puede ser mas grande que la imagen de analisis: 'escala' = ancho_gris / ancho_de_analisis.
    Puntos y tamano se devuelven ya en unidades de la imagen de analisis (640 de ancho), asi que
    TAG_MIN_PX y TAG_PX_A_PARAR valen igual con cualquier resolucion."""
    encontrados = []
    for det in detectores.values():
        esquinas, ids, _ = det.detectMarkers(gris)
        if ids is None:
            continue
        for esq, id_tag in zip(esquinas, ids.flatten()):
            id_tag = int(id_tag)
            if id_tag not in TAGS:
                continue
            puntos = esq.reshape(4, 2).astype(np.float32) / escala
            tamano = cv2.arcLength(puntos.reshape(-1, 1, 2), True) / 4.0
            if tamano < TAG_MIN_PX_ESPECIAL.get(id_tag, TAG_MIN_PX):
                continue
            encontrados.append((id_tag, puntos.astype(np.int32), tamano))
    return encontrados


def dibujar_tags(frame, encontrados):
    """Verde = identificacion, naranja = orden, azul grueso = el tag de la META."""
    for id_tag, p, tamano in encontrados:
        tipo = TAGS[id_tag][1]
        color = C_VERDE if tipo == "IDENTIFICACION" else (C_AMARILLO if tipo == "INDICACION" else C_NARANJA)
        texto = "ID " + str(id_tag)
        grosor = 3
        if VIDEO_INFO:
            texto += "  tam " + str(int(tamano)) + " px"   # el tamano sirve para calibrar TAG_PX_A_PARAR
        if id_tag == mem.meta:      # el tag de la meta se resalta
            color = C_AZUL
            grosor = 5
            if VIDEO_INFO:
                texto += "  META  ~" + str(int(tag_a_cm(tamano))) + " cm"
        cv2.polylines(frame, [p.reshape(-1, 1, 2)], True, color, grosor)
        cv2.putText(frame, texto, (int(p[0][0]), max(int(p[0][1]) - 10, 20)),
                    FUENTE, 0.7, color, 2)
    return frame


def dibujar_estado_meta(frame):
    """Escribe si Nika tiene una orden y que tan cerca esta de frenar en la meta."""
    if not VIDEO_INFO:
        # pantalla limpia: solo el estado de los tags de giro (6 y 7), para saber por que gira o por que no
        vistos = mem.ultimo_info.get("tags", {})
        y = 80
        for tag in (TAG_INDICACION, 7):
            texto = None
            if mem.tag_giro_activo == tag:
                texto = "TAG %d: %s" % (tag, mem.ultima_accion)
            elif tag in mem.armado_tam:
                texto = "TAG %d: visto (mayor %d px): giro al pasarlo" % (tag, int(mem.armado_tam[tag]))
            elif tag == TAG_INDICACION and tag in vistos and mem.meta not in TAG13_IZQUIERDA_ESTACIONES:
                texto = ("TAG %d visto pero IGNORADO: " % tag) + ("sin orden" if mem.meta is None else "la orden no es descarga 3 ni 4")
            if texto:
                cv2.putText(frame, texto, (10, y), FUENTE, 0.55, C_AMARILLO, 2)
                y += 22
        return frame
    if mem.meta is None:
        estaciones = [i for i in mem.ultimo_info.get("tags", {}) if 0 <= i <= 5]
        if estaciones:
            texto = "VEO la estacion " + str(estaciones[0]) + " pero SIN ORDEN: primero debe leer una orden (tag 13 o 7 a 11)"
        else:
            texto = "SIN ORDEN: no sabe a que estacion ir (debe leer un tag 6 a 11)"
        color = C_GRIS
    else:
        vistas = [t for t in mem.hist_meta if t is not None]
        texto = ("META: " + TAGS[mem.meta][0] + " | la veo en " + str(len(vistas)) + "/" + str(META_VENTANA) +
                 " frames | ultimo tam " + str(int(vistas[-1]) if vistas else 0) + " px | mayor " +
                 str(int(mem.ultimo_tam_meta)) + " (frena en " + str(int(TAG_PX_A_PARAR)) + ")")
        color = C_CELESTE
    cv2.putText(frame, texto, (10, 105), FUENTE, 0.5, color, 2)
    vistas13 = sum(1 for t in mem.hist13 if t is not None)
    if mem.t13 is not None:
        t13 = {"armado": "ARMADO: giro a la izquierda al llegar", "girando": "GIRANDO a la izquierda",
               "hecho": "ya resuelto"}[mem.t13]
    elif vistas13 > 0 and mem.meta is None:
        t13 = "lo veo pero SIN ORDEN (primero una orden: tag 13 o 7 a 11)"
    else:
        t13 = "no visto (lo veo en " + str(vistas13) + " de los ultimos frames)"
    cv2.putText(frame, "Tag " + str(TAG_INDICACION) + ": " + t13, (10, 130), FUENTE, 0.5, C_AMARILLO, 2)
    return frame