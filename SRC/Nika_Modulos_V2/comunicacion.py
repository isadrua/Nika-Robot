"""
comunicacion.py  -  HABLAR CON LA ESP32 (I2C) Y LEER LOS ENCODERS
===================================================================
La Raspberry no mueve los motores directamente: le manda ordenes a la ESP32 por I2C
y la ESP32 le contesta con los pulsos de los encoders (telemetria).
Todo lo que sale hacia la ESP32 pasa por enviar().
"""
import os
import fcntl
import struct
import threading
import time

from config import (I2C_BUS, DIR_ESP32, CMD_STOP, CMD_MOVER, TAM_TELEMETRIA, TELEMETRIA_S)
from memoria import mem

bus = None                       # se abre en iniciar()
lock_i2c = threading.Lock()      # evita que dos hilos usen el bus a la vez


# ---------- Bus I2C "crudo" ----------
class BusI2C:
    def __init__(self, numero, direccion):
        self.fd = os.open("/dev/i2c-%d" % numero, os.O_RDWR)
        fcntl.ioctl(self.fd, 0x0703, direccion)   # I2C_SLAVE

    def escribir(self, datos):
        os.write(self.fd, bytes(datos))

    def leer(self, cuantos):
        return os.read(self.fd, cuantos)


def iniciar():
    """Abre el bus I2C. Se llama una sola vez desde main.py."""
    global bus
    bus = BusI2C(I2C_BUS, DIR_ESP32)


# ---------- Enviar ordenes ----------
_ultimo_aviso = 0.0


def avisar_error(que, e):
    """Imprime los errores de I2C, como maximo uno cada 2 segundos."""
    global _ultimo_aviso
    if time.time() - _ultimo_aviso > 2:
        _ultimo_aviso = time.time()
        print("Error I2C al", que + ":", e)


def enviar(cmd, datos=(), origen="sistema"):
    """Unico punto por donde salen ordenes a la ESP32 (con sus bloqueos).
    El freno y el reinicio de encoders siempre pasan; el movimiento no."""
    if bus is None:
        return False
    with lock_i2c:
        if cmd == CMD_MOVER:
            if mem.freno_manual:
                return False
            if origen == "manual" and not mem.modo_manual:
                return False
            if origen == "auto" and mem.modo_manual:
                return False
            if origen == "auto" and mem.faro_freno:      # el hilo IR ya freno por el faro: ninguna orden vieja lo hace avanzar
                return False
        try:
            bus.escribir([cmd] + list(datos) if datos else [cmd, 0])
            return True
        except OSError as e:
            avisar_error("enviar", e)
            return False


def mandar_movimiento(av, lat, giro, origen):
    """Orden continua. av, lat y giro van de -100 a 100.
    lat + = derecha, giro + = horario (derecha)."""
    return enviar(CMD_MOVER, [av & 0xFF, lat & 0xFF, giro & 0xFF], origen)


def parar_esp32():
    """Frena los 4 motores a la vez."""
    return enviar(CMD_STOP)


# ---------- Telemetria (encoders) ----------
def leer_telemetria():
    """Lee el paquete de la ESP32 y actualiza los encoders. Devuelve True si hubo respuesta."""
    tele = mem.tele
    if bus is None:
        return False
    with lock_i2c:
        try:
            datos = bus.leer(TAM_TELEMETRIA)
            error = None
        except OSError as e:
            datos, error = None, e
    ahora = time.time()
    if datos is None or len(datos) < TAM_TELEMETRIA:
        tele["fallos"] += 1
        tele["ok"] = False
        if error is not None:
            avisar_error("leer", error)
        return False

    est, p0, p1, p2, p3, k0, k1, k2, k3 = struct.unpack("<B4i4H", datos[:TAM_TELEMETRIA])
    pulsos = [p0, p1, p2, p3]
    cm = [(p / (k / 100.0)) if k > 0 else None for p, k in zip(pulsos, (k0, k1, k2, k3))]
    dt = ahora - tele["t"] if tele["t"] else 0.0
    vel = [0.0] * 4
    if dt > 0:
        for i in range(4):
            if cm[i] is not None and tele["cm"][i] is not None:
                salto = cm[i] - tele["cm"][i]
                vel[i] = salto / dt if abs(salto) < 100 else 0.0   # un salto enorme = pusieron los contadores en 0
    tele.update({"ok": True, "fallos": 0, "estado": est, "t": ahora,
                 "pulsos": pulsos, "cm": cm, "vel": vel})
    return True


def bucle_telemetria():
    """Hilo: lee los encoders cada TELEMETRIA_S segundos, para siempre."""
    while True:
        leer_telemetria()
        time.sleep(TELEMETRIA_S)