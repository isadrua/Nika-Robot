"""Receptor IR de NIKA en BCM 23 y emisor en BCM 24."""

from __future__ import annotations

from collections import deque
from collections.abc import Callable
from contextlib import nullcontext
from dataclasses import dataclass, field
from pathlib import Path
from queue import Empty, Queue
from statistics import median
from threading import Event, RLock, Thread
from time import monotonic, perf_counter, sleep

import comunicacion
from config import FALLOS_COMUNICACION
from memoria import mem

RX = 23  # Cátodo del LED IR, ánodo a GND, entrada sin pull
TX = 24  # Pin fisico 18, emisor KY-005
CARGA_RX_S = 0.002
TIMEOUT_RX_S = 0.100
PAUSA_RX_S = 0.010
FACTOR_UMBRAL = 0.5
MUESTRAS_CALIBRACION = 15
MUESTRAS_FARO = 3

# Claves: ID de estacion en TAGS de config.py, no ID del QR de orden.
PULSOS_ESTACION = {0: 2, 1: 3, 2: 4, 3: 5, 4: 6, 5: 7}
PULSO_S = 0.200
PAUSA_S = 0.200
PAUSA_INICIAL_S = 0.0
PULSOS_SI = 9   # La estación acepta al robot.
PULSOS_FIN = 9  # La estación autoriza la salida después de cargar o descargar.
OSCURIDAD_TRAS_TX_S = 0.100
MIN_PULSO_RX_S = 0.050
MAX_PULSO_RX_S = 0.500
SILENCIO_RAFAGA_S = 0.700


@dataclass
class Intercambio:
    pulsos: int
    activo: Callable[[Intercambio], bool]
    carga_lista: Callable[[], bool]
    fase: str = "EN_COLA"
    detalle: str = ""
    continuar: Event = field(default_factory=Event)
    tx_terminado: float | None = None
    confirmado_en: float | None = None
    pulso_desde: float | None = None
    rafaga_pendiente: bool = False

    def rafaga_en_curso(self, ahora):
        if self.pulso_desde is None:
            return self.rafaga_pendiente
        # Un nivel alto continuo no es un pulso válido.
        return ahora - self.pulso_desde <= MAX_PULSO_RX_S

    @property
    def aceptado(self):
        return self.fase in ("ESPERA_CARGA", "ESPERA_FIN", "COMPLETO")


class Rafaga:
    """Cuenta pulsos completos y entrega la ráfaga al detectar su separación."""

    def __init__(self):
        self.inicio = None
        self.inicio_rafaga = None
        self.ultimo_fin = None
        self.pulsos = 0

    def actualizar(self, ahora, luz):
        rafaga = None
        if (self.inicio is None and self.ultimo_fin is not None
                and ahora - self.ultimo_fin >= SILENCIO_RAFAGA_S):
            rafaga = (self.pulsos, self.inicio_rafaga)
            self.pulsos = 0
            self.inicio_rafaga = None
            self.ultimo_fin = None
        if luz:
            if self.inicio is None:
                self.inicio = ahora
        elif self.inicio is not None:
            ancho = ahora - self.inicio
            if MIN_PULSO_RX_S <= ancho <= MAX_PULSO_RX_S:
                if self.pulsos == 0:
                    self.inicio_rafaga = self.inicio
                self.pulsos += 1
                self.ultimo_fin = ahora
            elif ancho > MAX_PULSO_RX_S:
                # La luz continua rompe la ráfaga y se descarta.
                self.pulsos = 0
                self.inicio_rafaga = None
                self.ultimo_fin = None
            self.inicio = None
        return rafaga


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
    """Vigila el faro y envía pulsos de estación en un hilo independiente."""

    def __init__(self):
        self._salir = Event()
        self._cola = Queue()
        self._tx = False
        self._pin_rx = None
        self.cerrojo_faro = RLock()
        self._busqueda_faro = None
        self._lecturas_rx = deque(maxlen=MUESTRAS_FARO)
        self.error = None

    def __enter__(self):
        import gpiod
        from gpiod.line import Direction, Value
        from gpiozero import Device

        self._value = Value
        self._lineas = gpiod.request_lines(
            _chip_rp1(gpiod), consumer="nika-estaciones",
            config={TX: gpiod.LineSettings(direction=Direction.OUTPUT,
                                           output_value=Value.INACTIVE)},
        )
        try:
            Device.ensure_pin_factory()
            self._pin_rx = Device.pin_factory.pin(RX)
            self._pin_rx.function = "input"
            self._pin_rx.pull = "floating"
            sleep(0.1)
            base = median(self._medir_descarga() for _ in range(MUESTRAS_CALIBRACION))
            self._umbral_rx = base * FACTOR_UMBRAL
            print(f"Faro IR BCM {RX} calibrado. Base {base * 1000:.2f} ms, "
                  f"umbral {self._umbral_rx * 1000:.2f} ms")
            self._hilo = Thread(target=self._bucle, name="nika-estaciones-ir", daemon=True)
            self._hilo.start()
        except Exception:
            self._cerrar_pines()
            raise
        return self

    def __exit__(self, *exc):
        self._salir.set()
        self._hilo.join()
        self._cerrar_pines()

    def _cerrar_pines(self):
        try:
            if self._pin_rx is not None:
                self._pin_rx.close()
        finally:
            self._lineas.release()

    def _medir_descarga(self, limite=TIMEOUT_RX_S):
        pin = self._pin_rx
        try:
            pin.output_with_state(1)
            sleep(CARGA_RX_S)
        finally:
            pin.function = "input"
        inicio = perf_counter()
        while pin.state:
            if perf_counter() - inicio >= limite:
                return limite
        return min(limite, perf_counter() - inicio)

    def _destino_vigente(self):
        if (mem.estado == "NAVEGANDO" and mem.meta is not None and mem.meta_armada
                and not mem.obstaculo and not mem.freno_manual and not mem.modo_manual
                and not mem.comm_perdida and mem.tele["fallos"] < FALLOS_COMUNICACION
                and mem.aprox_hasta > monotonic() and not self.error):
            return (mem.meta, mem.aprox_hasta)
        return None

    def actualizar_busqueda_faro(self):
        """Arma o desarma la búsqueda después de la decisión de movimiento."""
        with self.cerrojo_faro:
            destino = self._destino_vigente()
            if destino != self._busqueda_faro:
                self._busqueda_faro = destino
                self._lecturas_rx.clear()
                mem.faro_freno = False
                mem.ir_rx = False

    def faro_detectado(self, destino):
        with self.cerrojo_faro:
            return mem.faro_freno and self._busqueda_faro == (destino, mem.aprox_hasta)

    def _vigilar_faro(self):
        with self.cerrojo_faro:
            busqueda = self._busqueda_faro
            if busqueda is None or mem.faro_freno or busqueda != self._destino_vigente():
                return
        lectura = self._medir_descarga()
        with self.cerrojo_faro:
            if (self._salir.is_set() or busqueda is not self._busqueda_faro
                    or busqueda != self._destino_vigente()):
                return
            self._lecturas_rx.append(lectura)
            if len(self._lecturas_rx) < MUESTRAS_FARO or median(self._lecturas_rx) >= self._umbral_rx:
                return
            mem.faro_freno = True
            mem.ir_rx = True
            comunicacion.parar_esp32()

    def emisor(self):
        return self._tx

    def iniciar(self, destino, activo, carga_lista):
        intercambio = Intercambio(PULSOS_ESTACION[destino], activo, carga_lista)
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
                    operacion = self._cola.get(timeout=PAUSA_RX_S)
                except Empty:
                    self._vigilar_faro()
                    continue
                if not self._intercambiar(operacion):
                    operacion.detalle = "intercambio IR interrumpido"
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
        operacion.tx_terminado = monotonic()
        try:
            return self._recibir_respuesta(operacion)
        finally:
            mem.ir_rx = False

    def _recibir_respuesta(self, operacion):
        operacion.fase = "ESPERA_OSCURIDAD"
        oscuro_desde = None
        carga_desde = None
        rafaga = Rafaga()
        while self._activo(operacion):
            # Una vez alcanzado el umbral ya sabemos que está oscuro. Aprovechamos
            # ese límite para muestrear los pulsos más seguido que al calibrar.
            luz = self._medir_descarga(self._umbral_rx) < self._umbral_rx
            ahora = monotonic()
            with self.cerrojo_faro:
                if not self._activo(operacion):
                    return False
                mem.ir_rx = luz
                if operacion.fase == "ESPERA_OSCURIDAD":
                    if luz:
                        oscuro_desde = None
                    elif oscuro_desde is None:
                        oscuro_desde = ahora
                    elif ahora - oscuro_desde >= OSCURIDAD_TRAS_TX_S:
                        operacion.fase = "ESPERA_SI"
                else:
                    recibida = rafaga.actualizar(ahora, luz)
                    operacion.pulso_desde = rafaga.inicio
                    operacion.rafaga_pendiente = rafaga.pulsos > 0
                    if operacion.fase == "ESPERA_SI":
                        if recibida and recibida[0] == PULSOS_SI:
                            operacion.fase = "ESPERA_CARGA"
                            print("Estación IR: recibidos 9 pulsos de aceptación", flush=True)
                            if operacion.carga_lista():
                                carga_desde = ahora
                                operacion.fase = "ESPERA_FIN"
                    else:
                        if not operacion.carga_lista():
                            carga_desde = None
                        elif carga_desde is None:
                            carga_desde = ahora
                        operacion.fase = "ESPERA_CARGA" if carga_desde is None else "ESPERA_FIN"
                        if (recibida and recibida[0] == PULSOS_FIN and carga_desde is not None
                                and recibida[1] >= carga_desde):
                            operacion.confirmado_en = ahora
                            operacion.fase = "COMPLETO"
                            print("Estación IR: recibidos 9 pulsos de salida", flush=True)
                            return True
            self._salir.wait(PAUSA_RX_S)
        return False


class EnlaceNulo:
    """Enlace IR desactivado mediante IR_ACTIVO en config.py."""
    error = None
    cerrojo_faro = nullcontext()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def emisor(self):
        return False

    def actualizar_busqueda_faro(self):
        pass

    def faro_detectado(self, destino):
        return False

    def iniciar(self, destino, activo, carga_lista):
        raise RuntimeError("IR desactivado (IR_ACTIVO = False)")
