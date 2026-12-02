"""
sensores.py  -  SENSORES CONECTADOS DIRECTO A LA RASPBERRY
===========================================================
Por ahora solo el final de carrera que dice si Nika lleva carga.
(Si mas adelante agregas otro sensor a los GPIO de la Raspberry, va aqui.)
"""
from gpiozero import Button

from config import PIN_FINAL_CARRERA, CARGADO_AL_PRESIONAR

final_carrera = None


def iniciar():
    """Pull-up interno: sin presionar = HIGH, presionado = LOW (conectado a GND)."""
    global final_carrera
    try:
        final_carrera = Button(PIN_FINAL_CARRERA, pull_up=True, bounce_time=0.05)
    except Exception as e:
        final_carrera = None
        print("No se pudo iniciar el final de carrera:", e)


def esta_cargado():
    """True si el final de carrera indica que Nika lleva carga. None si el sensor no funciona."""
    if final_carrera is None:
        return None
    return final_carrera.is_pressed == CARGADO_AL_PRESIONAR
