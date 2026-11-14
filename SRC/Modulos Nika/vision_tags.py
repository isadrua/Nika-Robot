"""
vision_tags.py  -  LEER LOS MARCADORES (AprilTag / ArUco)
==========================================================
Busca los tags en la imagen, se queda solo con los que estan en la tabla TAGS del config.py
y mide su tamano en pixeles (mas grande = mas cerca). Tambien los dibuja con su nombre.
"""
import cv2
import numpy as np

from config import (TAGS, FAMILIAS_ACTIVAS, TAG_MIN_PX, PARAR_A_CM, TAG_PX_A_PARAR, META_VENTANA,
                    FUENTE, C_VERDE, C_NARANJA, C_AZUL, C_GRIS, C_CELESTE, C_AMARILLO, px, fs,
                    TAMANO_CAPTURA, REF_ANCHO)
from memoria import mem

_familias = {
    "AprilTag 36h11": cv2.aruco.DICT_APRILTAG_36h11,
    "ArUco 6x6": cv2.aruco.DICT_6X6_250,
}
detectores = {}
_params = cv2.aruco.DetectorParameters()
# Acelera la deteccion sin cambiar resultados: no busca marcadores mas chicos que TAG_MIN_PX (de todos
# modos se descartarian). OpenCV mide el perimetro minimo como fraccion del lado MAYOR de la imagen.
# (perimetro del tag = 4 x su lado; el 0.85 deja margen para no perder tags justo en el limite)
_perimetro_min = 4.0 * TAG_MIN_PX * (TAMANO_CAPTURA[0] / float(REF_ANCHO)) * 0.85
_params.minMarkerPerimeterRate = max(0.03, _perimetro_min / float(max(TAMANO_CAPTURA)))
for _nombre in FAMILIAS_ACTIVAS:
    detectores[_nombre] = cv2.aruco.ArucoDetector(
        cv2.aruco.getPredefinedDictionary(_familias[_nombre]), _params)


def tag_a_cm(tamano):
    """Distancia estimada a un tag segun su tamano en pixeles (mas grande = mas cerca).
    Se calibra con TAG_PX_A_PARAR: ese tamano equivale a PARAR_A_CM."""
    return PARAR_A_CM * TAG_PX_A_PARAR / max(tamano, 1.0)


def detectar_tags(gris, escala_puntos=1.0, escala_tamano=None):
    """Devuelve una lista de (id, puntos_de_las_4_esquinas, tamano_px) solo con tags validos.
    'gris' puede tener otra resolucion que la imagen de analisis. Se usan DOS escalas:
      escala_puntos = ancho_gris / ancho_de_analisis -> los PUNTOS salen en coordenadas de la imagen
                      de analisis (para dibujarlos y para excluirlos de la deteccion de obstaculos).
      escala_tamano = ancho_gris / REF_ANCHO (640)   -> el TAMANO sale SIEMPRE en unidades de 640,
                      asi TAG_MIN_PX, TAG_PX_A_PARAR y TAG_PX_A_PARAR valen igual con cualquier resolucion."""
    if escala_tamano is None:
        escala_tamano = escala_puntos
    encontrados = []
    for det in detectores.values():
        esquinas, ids, _ = det.detectMarkers(gris)
        if ids is None:
            continue
        for esq, id_tag in zip(esquinas, ids.flatten()):
            id_tag = int(id_tag)
            if id_tag not in TAGS:
                continue
            bruto = esq.reshape(4, 2).astype(np.float32)
            tamano = cv2.arcLength((bruto / escala_tamano).reshape(-1, 1, 2), True) / 4.0
            if tamano < TAG_MIN_PX:
                continue
            encontrados.append((id_tag, (bruto / escala_puntos).astype(np.int32), tamano))
    return encontrados


def dibujar_tags(frame, encontrados):
    """Verde = identificacion, naranja = orden, azul grueso = el tag de la META."""
    for id_tag, p, tamano in encontrados:
        tipo = TAGS[id_tag][1]
        color = C_VERDE if tipo == "IDENTIFICACION" else (C_AMARILLO if tipo == "INDICACION" else C_NARANJA)
        texto = "ID " + str(id_tag) + "  tam " + str(int(tamano)) + " px"   # el tamano sirve para calibrar TAG_PX_A_PARAR
        grosor = px(3)
        if id_tag == mem.meta:      # el tag de la meta se resalta y muestra la distancia
            color = C_AZUL
            grosor = px(5)
            texto += "  META  ~" + str(int(tag_a_cm(tamano))) + " cm"
        cv2.polylines(frame, [p.reshape(-1, 1, 2)], True, color, grosor)
        cv2.putText(frame, texto, (int(p[0][0]), max(int(p[0][1]) - px(10), px(20))),
                    FUENTE, fs(0.7), color, px(2))
    return frame


def dibujar_estado_meta(frame):
    """Escribe si Nika tiene una orden y que tan cerca esta de frenar en la meta."""
    if mem.meta is None:
        estaciones = [i for i in mem.ultimo_info.get("tags", {}) if 0 <= i <= 5]
        if estaciones:
            texto = "VEO la estacion " + str(estaciones[0]) + " pero SIN ORDEN: primero debe leer un tag 6 a 11"
        else:
            texto = "SIN ORDEN: no sabe a que estacion ir (debe leer un tag 6 a 11)"
        color = C_GRIS
    else:
        vistas = [t for t in mem.hist_meta if t is not None]
        texto = ("META: " + TAGS[mem.meta][0] + " | la veo en " + str(len(vistas)) + "/" + str(META_VENTANA) +
                 " frames | ultimo tam " + str(int(vistas[-1]) if vistas else 0) + " px | mayor " +
                 str(int(mem.ultimo_tam_meta)) + " (frena en " + str(int(TAG_PX_A_PARAR)) + ")")
        color = C_CELESTE
    cv2.putText(frame, texto, (px(10), px(105)), FUENTE, fs(0.5), color, px(2))
    if mem.t13 is not None:
        t13 = {"armado": "ARMADO: giro a la izquierda al llegar", "girando": "GIRANDO a la izquierda",
               "hecho": "ya resuelto"}[mem.t13]
        cv2.putText(frame, "Tag 13: " + t13, (px(10), px(130)), FUENTE, fs(0.5), C_AMARILLO, px(2))
    return frame
