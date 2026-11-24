"""Enlace de Nika con las estaciones, mediante GPIO BCM 23 (RX) y 24 (TX)."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path
from queue import Empty, Queue
from threading import Event, Thread
from time import monotonic


RX = 23  # Pin fisico 16, DO del receptor
TX = 24  # Pin fisico 18, emisor KY-005
RX_ACTIVO_BAJO = True

# Claves: ID de estacion en TAGS de config.py, no ID del QR de orden.
PULSOS_ESTACION = {0: 2, 1: 3, 2: 4, 3: 5, 4: 6, 5: 7}
PULSOS_SI = 7     # Ajuste 'o' del firmware de la base
PULSOS_NO = 8     # Fijo en la base
PULSOS_FIN = 9    # Ajuste 'f' del firmware de la base
FARO_ESTABLE_S = 0.030
PULSO_S = 0.200
PAUSA_S = 0.200
PAUSA_INICIAL_S = 0.250
MIN_PULSO_S = 0.050
MAX_PULSO_S = 0.500
SILENCIO_RAFAGA_S = 0.700


@dataclass
class Intercambio:
    pulsos: int
    activo: Callable[[Intercambio], bool]
    fase: str = "FIN"
    detalle: str = ""
    continuar: Event = field(default_factory=Event)


class Rafaga:
    """Agrupa pulsos completos usando las marcas de tiempo del kernel."""

    def __init__(self):
        self.inicio = None
        self.ultimo = None
        self.cantidad = 0

    def flanco(self, ahora, hay_luz):
        if hay_luz:
            self.inicio = ahora
        elif self.inicio is not None:
            if MIN_PULSO_S <= ahora - self.inicio <= MAX_PULSO_S:
                self.cantidad += 1
                self.ultimo = ahora
            self.inicio = None

    def terminar(self, ahora):
        if self.ultimo is None or ahora - self.ultimo < SILENCIO_RAFAGA_S:
            return None
        if self.inicio is not None and ahora - self.inicio <= MAX_PULSO_S:
            return None
        cantidad = self.cantidad
        self.cantidad = 0
        self.ultimo = None
        return cantidad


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
    """El hilo IR posee los GPIO. La navegacion solo consulta su estado."""

    def __init__(self):
        self._salir = Event()
        self._cola = Queue()
        self._inicio_luz = None
        self._ultimo_faro = 0.0
        self._faro = False
        self.error = None

    def __enter__(self):
        import gpiod
        from gpiod.line import Bias, Direction, Edge, Value

        self._value = Value
        self._subida = gpiod.EdgeEvent.Type.RISING_EDGE
        self._lineas = gpiod.request_lines(
            _chip_rp1(gpiod), consumer="nika-estaciones", event_buffer_size=128,
            config={
                TX: gpiod.LineSettings(direction=Direction.OUTPUT, output_value=Value.INACTIVE),
                RX: gpiod.LineSettings(
                    direction=Direction.INPUT, edge_detection=Edge.BOTH,
                    active_low=RX_ACTIVO_BAJO,
                    bias=Bias.PULL_UP if RX_ACTIVO_BAJO else Bias.PULL_DOWN,
                ),
            },
        )
        self._hilo = Thread(target=self._bucle, name="nika-estaciones-ir", daemon=True)
        self._hilo.start()
        return self

    def __exit__(self, *exc):
        self._salir.set()
        self._hilo.join()
        self._lineas.release()

    def faro(self, desde):
        return self._faro or self._ultimo_faro >= desde

    def iniciar(self, destino, activo):
        intercambio = Intercambio(PULSOS_ESTACION[destino], activo)
        self._cola.put_nowait(intercambio)
        return intercambio

    def _emitir(self, encendido):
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

    def _vigilar_faro(self):
        if self._lineas.wait_edge_events(0):
            for evento in self._lineas.read_edge_events():
                instante = evento.timestamp_ns / 1_000_000_000
                if evento.event_type == self._subida:
                    self._inicio_luz = instante
                else:
                    if self._inicio_luz is not None and instante - self._inicio_luz >= FARO_ESTABLE_S:
                        self._ultimo_faro = instante
                    self._inicio_luz = None
        ahora = monotonic()
        if self._lineas.get_value(RX) != self._value.ACTIVE:
            self._inicio_luz = None
        elif self._inicio_luz is None:
            self._inicio_luz = ahora
        self._faro = self._inicio_luz is not None and ahora - self._inicio_luz >= FARO_ESTABLE_S
        if self._faro:
            self._ultimo_faro = ahora

    def _bucle(self):
        operacion = None
        try:
            while not self._salir.is_set():
                try:
                    operacion = self._cola.get(timeout=0.010)
                except Empty:
                    self._vigilar_faro()
                    continue
                self._inicio_luz = None
                self._ultimo_faro = 0.0
                self._faro = False
                self._intercambiar(operacion)
                operacion = None
        except Exception as error:
            self.error = str(error)
            self._faro = False
            if operacion is not None:
                operacion.detalle = self.error
                operacion.fase = "ERROR"
        finally:
            self._emitir(False)

    def _intercambiar(self, operacion):
        # La navegacion publica primero el intercambio y luego habilita el envio.
        while not operacion.continuar.wait(0.010):
            if self._salir.is_set():
                return
        if not self._esperar(PAUSA_INICIAL_S, operacion):
            return
        try:
            for numero in range(operacion.pulsos):
                self._emitir(True)
                if not self._esperar(PULSO_S, operacion):
                    return
                self._emitir(False)
                if numero + 1 < operacion.pulsos and not self._esperar(PAUSA_S, operacion):
                    return
        finally:
            self._emitir(False)
        self._recibir(operacion)

    def _recibir(self, operacion):
        # Eliminar luz del faro y reflexiones propias registradas durante el envio.
        inicio_rx = monotonic()
        rafaga = Rafaga()
        secuencia = None
        while self._activo(operacion):
            if self._lineas.wait_edge_events(0.020):
                for evento in self._lineas.read_edge_events():
                    instante = evento.timestamp_ns / 1_000_000_000
                    if instante < inicio_rx:
                        continue
                    if secuencia is not None and evento.line_seqno != secuencia + 1:
                        operacion.detalle = "se perdieron flancos del GPIO"
                        operacion.fase = "ERROR"
                        return
                    secuencia = evento.line_seqno
                    cantidad = rafaga.terminar(instante)
                    if cantidad is not None:
                        if self._procesar(operacion, cantidad):
                            return
                    rafaga.flanco(instante, evento.event_type == self._subida)

            ahora = monotonic()
            cantidad = rafaga.terminar(ahora)
            if cantidad is not None:
                if self._procesar(operacion, cantidad):
                    return

    @staticmethod
    def _procesar(operacion, cantidad):
        if cantidad == PULSOS_FIN:
            operacion.fase = "COMPLETO"
            return True
        if cantidad == PULSOS_NO:
            operacion.detalle = "la estacion rechazo el destino (8 pulsos)"
            return False
        # El acuse de 7 es opcional. Una rafaga incompleta tampoco autoriza salida.
        return False


class EnlaceNulo:
    """Reemplazo cuando IR_ACTIVO = False en config.py: no toca ningun GPIO y nunca ve el faro."""
    error = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def faro(self, desde):
        return False
