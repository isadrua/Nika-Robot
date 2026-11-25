"""
registro.py  -  BITACORA DE CURVAS (para afinar el giro con datos reales)
=========================================================================
Si LOG_CURVAS = True, en cada ciclo guarda una fila en registro_curvas.csv con lo que Nika vio y mando.
El archivo se borra y empieza de nuevo cada vez que arrancas main.py.
Para bajarlo: abre en el navegador  http://IP_DE_LA_RASPBERRY:8000/registro
"""
import os
import time

from config import LOG_CURVAS

ARCHIVO = os.path.join(os.path.dirname(os.path.abspath(__file__)), "registro_curvas.csv")
COLUMNAS = ("t_s", "estado", "modo_curva", "curva_dir", "recta_frames", "rumbo_lejos", "rumbo_cerca", "rumbo_usado",
            "error", "lineas", "avance", "lateral", "giro")
_f = None
_t0 = time.time()
_ult_flush = 0.0


def anotar(*valores):
    """Agrega una fila (en el orden de COLUMNAS). Si LOG_CURVAS es False o falla el disco, no hace nada."""
    global _f, _ult_flush
    if not LOG_CURVAS:
        return
    try:
        if _f is None:
            _f = open(ARCHIVO, "w", encoding="utf-8")
            _f.write(",".join(COLUMNAS) + "\n")
        _f.write(",".join(str(round(v, 1)) if isinstance(v, float) else str(v) for v in valores) + "\n")
        ahora = time.time()
        if ahora - _ult_flush > 1.0:
            _f.flush()
            _ult_flush = ahora
    except OSError:
        pass


def desde_inicio():
    return time.time() - _t0
