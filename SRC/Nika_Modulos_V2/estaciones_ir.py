"""Enlace de Nika con las estaciones, mediante GPIO BCM 23 (RX) y 24 (TX).

Protocolo (ver decisiones.py):
  1. Nika lee el tag de su estacion, baja la velocidad y escucha el receptor: faro() pasa a True cuando ve la luz continua de la base.
  2. En cuanto hay faro, Nika frena y manda los pulsos de esa estacion (PULSOS_ESTACION).
  3. La base no contesta nada mas: al terminar la carga/descarga manda 9 pulsos (FIN).
  4. Nika espera sin limite de tiempo esos 9 pulsos (decisiones.py ademas pide la condicion del final de carrera).
"""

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
PULSOS_FIN = 9    # La base los manda al terminar la carga/descarga
PULSO_S = 0.200
PAUSA_S = 0.200
PAUSA_INICIAL_S = 0.250
MIN_PULSO_S = 0.050
MAX_PULSO_S = 0.500
SILENCIO_RAFAGA_S = 0.700
FARO_S = 0.250     # luz continua minima para dar por visto el faro (mayor que un pulso de 0.2 s y menor que 0.5 s). Menos = frena antes


@dataclass
class Intercambio:
    pulsos: int
    activo: Callable[[Intercambio], bool]
    fase: str = "ESPERA_FIN"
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
        self._ultima_luz = None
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

    def faro(self):
        return self._faro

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
        # Vaciar la cola evita acumular eventos mientras se sigue el carril.
        if self._lineas.wait_edge_events(0):
            self._lineas.read_edge_events()
            self._ultima_luz = None
        if self._lineas.get_value(RX) == self._value.ACTIVE:
            ahora = monotonic()
            if self._ultima_luz is None:
                self._ultima_luz = ahora
            self._faro = ahora - self._ultima_luz >= FARO_S
        else:
            self._ultima_luz = None
            self._faro = False

    def _bucle(self):
        operacion = None
        try:
            while not self._salir.is_set():
                try:
                    operacion = self._cola.get(timeout=0.010)
                except Empty:
                    self._vigilar_faro()
                    continue
                self._ultima_luz = None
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
        """Espera los 9 pulsos de la base, sin limite de tiempo (la carga/descarga puede tardar lo que sea).
        Una rafaga de otra cantidad (reflejo, ruido) se ignora."""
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
                        print("Estacion IR: se perdieron flancos del GPIO, descarto la rafaga en curso", flush=True)
                        rafaga = Rafaga()
                    secuencia = evento.line_seqno
                    if self._es_fin(operacion, rafaga.terminar(instante)):
                        return
                    rafaga.flanco(instante, evento.event_type == self._subida)
            if self._es_fin(operacion, rafaga.terminar(monotonic())):
                return

    @staticmethod
    def _es_fin(operacion, cantidad):
        """True si la rafaga recien terminada fue la de 9 pulsos (entonces marca el intercambio COMPLETO)."""
        if cantidad is None:
            return False
        print(f"Estacion IR: {cantidad} pulsos", flush=True)
        if cantidad == PULSOS_FIN:
            operacion.fase = "COMPLETO"
            return True
        return False


class EnlaceNulo:
    """Reemplazo cuando IR_ACTIVO = False en config.py: no toca ningun GPIO y nunca ve el faro."""
    error = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def faro(self):
        return False

    def iniciar(self, destino, activo):
        raise RuntimeError("IR desactivado (IR_ACTIVO = False)")
