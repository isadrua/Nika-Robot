"""
vision_tags.py  -  LEER LOS MARCADORES (AprilTag / ArUco)
==========================================================
Busca los tags en la imagen, se queda solo con los que estan en la tabla TAGS del config.py
y mide su tamano en pixeles (mas grande = mas cerca). Tambien los dibuja con su nombre.
"""
import cv2
import numpy as np

from config import (TAGS, FAMILIAS_ACTIVAS, TAG_MIN_PX, PARAR_A_CM, TAG_PX_A_PARAR,
                    FUENTE, C_VERDE, C_NARANJA, C_AZUL)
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


def detectar_tags(gris):
    """Devuelve una lista de (id, puntos_de_las_4_esquinas, tamano_px) solo con tags validos."""
    encontrados = []
    for det in detectores.values():
        esquinas, ids, _ = det.detectMarkers(gris)
        if ids is None:
            continue
        for esq, id_tag in zip(esquinas, ids.flatten()):
            id_tag = int(id_tag)
            if id_tag not in TAGS:
                continue
            puntos = esq.reshape(4, 2).astype(np.float32)
            tamano = cv2.arcLength(puntos.reshape(-1, 1, 2), True) / 4.0
            if tamano < TAG_MIN_PX:
                continue
            encontrados.append((id_tag, puntos.astype(np.int32), tamano))
    return encontrados


def dibujar_tags(frame, encontrados):
    """Verde = identificacion, naranja = orden, azul grueso = el tag de la META."""
    for id_tag, p, tamano in encontrados:
        color = C_VERDE if TAGS[id_tag][1] == "IDENTIFICACION" else C_NARANJA
        texto = "ID " + str(id_tag)
        grosor = 3
        if id_tag == mem.meta:      # el tag de la meta se resalta y muestra su tamano y distancia
            color = C_AZUL
            grosor = 5
            texto += "  META  tam " + str(int(tamano)) + " px  ~" + str(int(tag_a_cm(tamano))) + " cm"
        cv2.polylines(frame, [p.reshape(-1, 1, 2)], True, color, grosor)
        cv2.putText(frame, texto, (int(p[0][0]), max(int(p[0][1]) - 10, 20)),
                    FUENTE, 0.7, color, 2)
    return frame
