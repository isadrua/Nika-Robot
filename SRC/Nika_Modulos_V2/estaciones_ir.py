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
from threading import Event, Thread, Lock
from time import monotonic

import comunicacion
from memoria import mem


RX = 23  # Pin fisico 16, DO del receptor
TX = 24  # Pin fisico 18, emisor KY-005
RX_ACTIVO_BAJO = True

# Claves: ID de estacion en TAGS de config.py, no ID del QR de orden.
PULSOS_ESTACION = {0: 2, 1: 3, 2: 4, 3: 5, 4: 6, 5: 7}
PULSOS_FIN = 9    # La base los manda al terminar la carga/descarga
PULSO_S = 0.200
PAUSA_S = 0.200
PAUSA_INICIAL_S = 0.0
MIN_PULSO_S = 0.050
MAX_PULSO_S = 0.500
SILENCIO_RAFAGA_S = 0.700
FARO_S = 0.300  # 300 ms continuos: distingue el faro de pulsos nominales de 200 ms
FARO_FRENO_DIRECTO = True  # v10.4: el PROPIO hilo IR manda el freno a la ESP32 en el instante en que ve el faro (sin esperar al siguiente frame de la camara)
POLL_S = 0.003            # v10.4: cada cuanto mira el receptor este hilo (era 0.010)
FARO_RETENCION_S = 0.400  # el faro se da por visto hasta este tiempo despues de la ultima vez que se vio (el ciclo de la camara es mas lento que este hilo)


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
        self._ultimo_activo = 0.0
        self._faro_t = -1e9
        self._faro = False
        self._luz = False          # el receptor ve luz IR en este instante (para mostrarlo en la web)
        self._tx = False           # el emisor esta encendido en este instante
        self._racha_s = 0.0        # cuanto lleva viendo luz SIN parar (necesita FARO_S para ser faro)
        self._ultima_racha = 0.0   # duracion de la ultima racha de luz que ya termino
        self._armado = True        # vigilancia independiente del estado de navegacion
        self._prioridad_lock = Lock()
        self._oscuro_desde = None
        self._ultimo_reintento = 0.0
        self.destino_faro = (None, False)
        self._disparado = False    # ya se mando el freno directo para este faro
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
        return self._faro or (monotonic() - self._faro_t) <= FARO_RETENCION_S

    def armar(self, valor):
        self._armado = bool(valor)

    def _frenar_ya(self):
        """Interrupcion logica: enclava el movimiento y envia STOP sin esperar a vision."""
        destino = mem.meta
        reconocida = bool(destino is not None and mem.estacion_omitida != destino
                          and (mem.meta_armada or mem.aprox_hasta))
        self.destino_faro = (destino, reconocida)
        self._ultimo_reintento = monotonic()
        ok = comunicacion.activar_freno_faro()
        print("Faro IR: STOP prioritario" if ok else "Faro IR: STOP pendiente, reintentando",
              "| racha=%.3f s | estado=%s | meta=%s" % (self._racha_s, mem.estado, destino), flush=True)

    def liberar_freno(self, solo_oscuro=False):
        """Salida autorizada por protocolo o reinicio explicito con receptor oscuro."""
        with self._prioridad_lock:
            if solo_oscuro and (self._oscuro_desde is None
                    or monotonic() - self._oscuro_desde < FARO_RETENCION_S
                    or self._lineas.get_value(RX) == self._value.ACTIVE):
                return False
            if not comunicacion.liberar_freno_faro():
                return False
            # No volver a disparar por el mismo faro al salir: exigir oscuridad estable.
            self._disparado = not solo_oscuro
            self._oscuro_desde = None
            self._ultima_luz = None
            self._faro = False
            self._faro_t = -1e9
            return True

    def luz(self):
        return self._luz

    def emisor(self):
        return self._tx

    def racha(self):
        return self._racha_s

    def ultima_racha(self):
        return self._ultima_racha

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

    def _vigilar_faro(self):
        # El bucle principal de IR espera POLL_S aun si hay muchos flancos.
        # Asi la luz ambiente no convierte el vigilante en un bucle intensivo
        # que compite con la vision. Se conservan los tiempos del kernel.
        with self._prioridad_lock:
            if self._lineas.wait_edge_events(0):
                for evento in self._lineas.read_edge_events():
                    instante = evento.timestamp_ns / 1_000_000_000
                    if evento.event_type == self._subida:
                        self._ultima_luz = instante
                        self._oscuro_desde = None
                    else:
                        if self._ultima_luz is not None:
                            self._ultima_racha = max(0.0, instante - self._ultima_luz)
                        self._ultima_luz = None
                        self._oscuro_desde = instante
            ahora = monotonic()
            self._luz = self._lineas.get_value(RX) == self._value.ACTIVE
            if self._luz:
                self._oscuro_desde = None
                if self._ultima_luz is None:
                    self._ultima_luz = ahora
            else:
                self._ultima_luz = None
                if self._oscuro_desde is None:
                    self._oscuro_desde = ahora
                if ahora - self._oscuro_desde >= FARO_RETENCION_S:
                    self._disparado = False
            self._racha_s = ahora - self._ultima_luz if self._ultima_luz is not None else 0.0
            self._faro = self._luz and self._racha_s >= FARO_S
            if self._faro:
                self._faro_t = ahora
            if (self._faro and self._armado and not self._disparado
                    and not comunicacion.faro_bloqueado()):
                self._disparado = True
                self._frenar_ya()
            if (comunicacion.freno_faro_pendiente()
                    and ahora - self._ultimo_reintento >= 0.020):
                self._ultimo_reintento = ahora
                comunicacion.parar_esp32()

    def _bucle(self):
        operacion = None
        try:
            while not self._salir.is_set():
                try:
                    operacion = self._cola.get(timeout=POLL_S)
                except Empty:
                    self._vigilar_faro()
                    continue
                self._ultima_luz = None
                self._faro = False
                self._faro_t = -1e9
                self._intercambiar(operacion)
                operacion = None
        except Exception as error:
            self.error = str(error)
            self._faro = False
            # Fallo del vigilante: no dejar que el robot siga sin proteccion IR.
            comunicacion.activar_freno_faro()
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
        # El lector usa tiempos de los flancos del GPIO para medir cada pulso.
        inicio_rx = monotonic()
        oscuro_desde = (inicio_rx if self._lineas.get_value(RX) != self._value.ACTIVE
                        else None)
        limite = inicio_rx + 4.0
        operacion.fase = "ESPERA_OSCURIDAD"
        rafaga = Rafaga()
        secuencia = None

        def error(mensaje):
            operacion.detalle = mensaje
            operacion.fase = "ERROR"
            print("Estacion IR:", mensaje, flush=True)

        def avanzar(instante):
            nonlocal limite
            if operacion.fase == "ESPERA_OSCURIDAD":
                if oscuro_desde is not None and oscuro_desde + 0.100 <= min(instante, limite):
                    operacion.fase = "ESPERA_ACEPTACION"
                    limite = oscuro_desde + 0.100 + 4.0
                elif instante >= limite:
                    error("No se detectaron 100 ms de oscuridad tras enviar el ID")
                    return True
                else:
                    return False

            cantidad = rafaga.terminar(instante)
            if cantidad is not None:
                print(f"Estacion IR: {operacion.fase}, {cantidad} pulsos", flush=True)
                if operacion.fase == "ESPERA_ACEPTACION":
                    if cantidad == 8:
                        operacion.fase = "RECHAZADO"
                        return True
                    if cantidad != 9:
                        error(f"Respuesta de entrada inesperada: {cantidad} pulsos")
                        return True
                    operacion.fase = "ESPERA_FIN"
                    print("Estacion IR: aceptada; esperando la segunda rafaga", flush=True)
                elif cantidad == PULSOS_FIN:
                    operacion.fase = "COMPLETO"
                    return True
                else:
                    error(f"Respuesta final inesperada: {cantidad} pulsos")
                    return True

            if operacion.fase == "ESPERA_ACEPTACION" and instante >= limite:
                # El plazo es para el primer pulso. Una ráfaga iniciada a
                # tiempo puede terminar después de los cuatro segundos.
                pulso_en_curso = (rafaga.inicio is not None
                                  and rafaga.inicio <= limite
                                  and instante - rafaga.inicio <= MAX_PULSO_S)
                if not rafaga.cantidad and not pulso_en_curso:
                    error("La estacion no inicio una respuesta en 4 segundos")
                    return True
            return False

        while self._activo(operacion):
            if self._lineas.wait_edge_events(0.010):
                for evento in self._lineas.read_edge_events():
                    instante = evento.timestamp_ns / 1_000_000_000
                    if instante < inicio_rx:
                        continue
                    if secuencia is not None and evento.line_seqno != secuencia + 1:
                        error("Se perdieron flancos del receptor durante el intercambio")
                        return
                    secuencia = evento.line_seqno
                    if avanzar(instante):
                        return
                    hay_luz = evento.event_type == self._subida
                    self._luz = hay_luz
                    if operacion.fase == "ESPERA_OSCURIDAD":
                        oscuro_desde = None if hay_luz else instante
                    else:
                        rafaga.flanco(instante, hay_luz)
            elif avanzar(monotonic()):
                return


class EnlaceNulo:
    """Reemplazo cuando IR_ACTIVO = False en config.py: no toca ningun GPIO y nunca ve el faro."""
    error = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def faro(self):
        return False

    def armar(self, valor):
        pass

    def liberar_freno(self, solo_oscuro=False):
        return False

    def luz(self):
        return False

    def emisor(self):
        return False

    def racha(self):
        return 0.0

    def ultima_racha(self):
        return 0.0

    def iniciar(self, destino, activo):
        raise RuntimeError("IR desactivado (IR_ACTIVO = False)")