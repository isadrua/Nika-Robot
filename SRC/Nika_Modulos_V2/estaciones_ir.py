"""Emisor IR de NIKA por GPIO BCM 24."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path
from queue import Empty, Queue
from threading import Event, Thread
from time import monotonic

TX = 24  # Pin fisico 18, emisor KY-005

# Claves: ID de estacion en TAGS de config.py, no ID del QR de orden.
PULSOS_ESTACION = {0: 2, 1: 3, 2: 4, 3: 5, 4: 6, 5: 7}
PULSO_S = 0.200
PAUSA_S = 0.200
PAUSA_INICIAL_S = 0.0


@dataclass
class Intercambio:
    pulsos: int
    activo: Callable[[Intercambio], bool]
    fase: str = "EN_COLA"
    detalle: str = ""
    continuar: Event = field(default_factory=Event)


def _chip_rp1(gpiod):
    for ruta in sorted(Path("/dev").glob("gpiochip*")):
        try:
            with gpiod.Chip(str(ruta)) as chip:
                if chip.get_info().label == "pinctrl-rp1":
                    return str(ruta)
        except PermissionError:
            continue
    raise RuntimeError("No se encontro el controlador GPIO RP1 accesible")


class EnlaceEstaciones:
    """Envía los pulsos de la estación desde un hilo independiente."""

    def __init__(self):
        self._salir = Event()
        self._cola = Queue()
        self._tx = False
        self.error = None

    def __enter__(self):
        import gpiod
        from gpiod.line import Direction, Value

        self._value = Value
        self._lineas = gpiod.request_lines(
            _chip_rp1(gpiod), consumer="nika-estaciones",
            config={TX: gpiod.LineSettings(direction=Direction.OUTPUT,
                                           output_value=Value.INACTIVE)},
        )
        self._hilo = Thread(target=self._bucle, name="nika-estaciones-ir", daemon=True)
        self._hilo.start()
        return self

    def __exit__(self, *exc):
        self._salir.set()
        self._hilo.join()
        self._lineas.release()

    def emisor(self):
        return self._tx

    def iniciar(self, destino, activo):
        intercambio = Intercambio(PULSOS_ESTACION[destino], activo)
        self._cola.put_nowait(intercambio)
        return intercambio

    def _emitir(self, encendido):
        self._tx = bool(encendido)
        self._lineas.set_value(TX, self._value.ACTIVE if encendido else self._value.INACTIVE)

    def _activo(self, operacion):
        return not self._salir.is_set() and operacion.activo(operacion)

    def _esperar(self, segundos, operacion):
        fin = monotonic() + segundos
        while self._activo(operacion):
            restante = fin - monotonic()
            if restante <= 0:
                return True
            self._salir.wait(min(restante, 0.020))
        return False

    def _bucle(self):
        operacion = None
        try:
            while not self._salir.is_set():
                try:
                    operacion = self._cola.get(timeout=0.05)
                except Empty:
                    continue
                if self._intercambiar(operacion):
                    operacion.fase = "COMPLETO"
                else:
                    operacion.detalle = "envío IR interrumpido"
                    operacion.fase = "CANCELADO"
                operacion = None
        except Exception as error:
            self.error = str(error)
            if operacion is not None:
                operacion.detalle = self.error
                operacion.fase = "ERROR"

    def _intercambiar(self, operacion):
        while not operacion.continuar.wait(0.010):
            if self._salir.is_set():
                return False
        if not self._esperar(PAUSA_INICIAL_S, operacion):
            return False
        operacion.fase = "ENVIANDO"
        try:
            for numero in range(operacion.pulsos):
                self._emitir(True)
                if not self._esperar(PULSO_S, operacion):
                    return False
                self._emitir(False)
                if numero + 1 < operacion.pulsos and not self._esperar(PAUSA_S, operacion):
                    return False
        finally:
            self._emitir(False)
        return True


class EnlaceNulo:
    """Emisor desactivado mediante IR_ACTIVO en config.py."""
    error = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def emisor(self):
        return False

    def iniciar(self, destino, activo):
        raise RuntimeError("IR desactivado (IR_ACTIVO = False)")

