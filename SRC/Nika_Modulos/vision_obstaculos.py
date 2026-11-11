"""
vision_obstaculos.py  -  DETECTAR OBSTACULOS EN EL CAMINO
==========================================================
Idea: Nika aprende "de que color es el suelo" (con el camino libre). Despues, dentro del
corredor por donde va a pasar, todo lo que NO se parezca a ese color es un obstaculo.
La distancia se estima con la fila de la imagen donde el obstaculo toca el suelo.
"""
import cv2
import numpy as np

from config import (OBST_VER_CM, OBST_STOP_CM, OBST_UMBRAL, OBST_FRACCION, OBST_FILA_MIN_PX,
                    OBST_FRAMES, OBST_LIBRE_FRAMES, KERNEL, FUENTE, C_ROJO, C_VERDE, C_NARANJA, C_GRIS)
from memoria import mem
from camara import fila_a_cm, cm_a_fila


def _zona_de_vigilancia(alto):
    """Filas de la imagen que se vigilan: desde y_ver hasta y_fin, con la linea de frenado y_stop."""
    y_fin = alto - 6
    y_ver = max(0, min(cm_a_fila(OBST_VER_CM), y_fin - 40))
    y_stop = max(y_ver + 10, min(cm_a_fila(OBST_STOP_CM), y_fin - 10))
    return y_ver, y_stop, y_fin


def evaluar(frame, corredor, excluir, calibrar_suelo=False):
    """Mide cuanto del corredor NO se parece al suelo.
    IMPORTANTE: 'frame' debe ser la imagen SIN dibujos encima.
    Devuelve (obst_frac, obst_cm, obst_eval, y_stop)."""
    alto = frame.shape[0]
    y_ver, y_stop, y_fin = _zona_de_vigilancia(alto)
    lab_banda = cv2.cvtColor(frame[y_ver:y_fin, :], cv2.COLOR_BGR2LAB).astype(np.float32)

    obst_frac, obst_cm, obst_eval = 0.0, None, False
    banda = (corredor[y_ver:y_fin, :] > 0) & (excluir[y_ver:y_fin, :] == 0)
    n_banda = int(np.count_nonzero(banda))
    if calibrar_suelo and n_banda > 400:
        mem.ref_suelo = np.median(lab_banda[banda], axis=0).astype(np.float32)
    if mem.ref_suelo is not None and n_banda > 400:
        diferencia = np.linalg.norm(lab_banda - mem.ref_suelo, axis=2)
        malo = ((diferencia > OBST_UMBRAL) & banda).astype(np.uint8) * 255
        malo = cv2.morphologyEx(malo, cv2.MORPH_OPEN, KERNEL)
        k0 = y_stop - y_ver                                  # desde aqui hacia abajo = franja de peligro
        v_stop = int(np.count_nonzero(banda[k0:, :]))
        m_stop = int(np.count_nonzero(malo[k0:, :]))
        obst_frac = (m_stop / v_stop) if v_stop > 200 else 0.0
        filas = np.where(np.count_nonzero(malo, axis=1) >= OBST_FILA_MIN_PX)[0]
        if len(filas):
            obst_cm = round(fila_a_cm(y_ver + int(filas.max())), 1)   # base del obstaculo = su punto mas cercano
        obst_eval = True
    return obst_frac, obst_cm, obst_eval, y_stop


def actualizar_obstaculo(info):
    """Confirma un obstaculo solo si se ve varios frames seguidos (y lo da por
    retirado cuando el camino queda libre varios frames seguidos)."""
    mem.obst_frac = info["obst_frac"]
    mem.obst_cm_val = info["obst_cm"]
    if not info["obst_eval"]:
        mem.obst_cnt = 0
        mem.libre_cnt = 0
        mem.obstaculo = False
        return
    if info["obst_frac"] >= OBST_FRACCION:
        mem.obst_cnt += 1
        mem.libre_cnt = 0
        if mem.obst_cnt >= OBST_FRAMES:
            mem.obstaculo = True
    else:
        mem.libre_cnt += 1
        mem.obst_cnt = 0
        if mem.libre_cnt >= OBST_LIBRE_FRAMES:
            mem.obstaculo = False


def dibujar_obstaculos(frame, info, y_stop):
    """Linea naranja de frenado y el texto de estado del camino."""
    ancho = frame.shape[1]
    cv2.line(frame, (0, y_stop), (ancho, y_stop), C_NARANJA, 1)
    cv2.putText(frame, "frena a " + str(int(OBST_STOP_CM)) + " cm", (ancho - 150, y_stop - 6), FUENTE, 0.5, C_NARANJA, 1)
    if mem.ref_suelo is None:
        color_t, texto_t = C_GRIS, "Suelo sin calibrar"
    elif mem.obstaculo:
        color_t, texto_t = C_ROJO, "OBSTACULO ~" + str(int(info["obst_cm"] or 0)) + " cm"
    elif info["obst_cm"] is not None:
        color_t, texto_t = C_NARANJA, "obstaculo a ~" + str(int(info["obst_cm"])) + " cm"
    else:
        color_t, texto_t = C_VERDE, "camino libre"
    cv2.putText(frame, texto_t, (10, 55), FUENTE, 0.6, color_t, 2)
    return frame
