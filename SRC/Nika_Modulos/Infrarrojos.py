"""Prueba de emisor y receptor IR conectados a la misma Raspberry Pi 5.

Enfrenta el emisor (BCM 24) y el receptor (BCM 23).
Usa un receptor digital de 3.3 V que responda a IR continuo.
Instalación en Debian 13: sudo apt install python3-libgpiod
Ejemplo: python3 Infrarrojos.py 2
"""

import argparse
from contextlib import contextmanager
from pathlib import Path
from time import monotonic, sleep

TX = 24  # Pin físico 18
RX = 23  # Pin físico 16
MUESTREO = 0.005
PULSO = 0.100
PAUSA = 0.150
PAUSA_INICIAL = 0.250


class EnlaceIR:
    def __init__(self, lineas, valores):
        self.lineas = lineas
        self.valores = valores

    def recibe(self):
        return self.lineas.get_value(RX) == self.valores.ACTIVE

    def emitir(self, encendido):
        valor = self.valores.ACTIVE if encendido else self.valores.INACTIVE
        self.lineas.set_value(TX, valor)


def chip_pi5(gpiod):
    for ruta in sorted(Path("/dev").glob("gpiochip*")):
        try:
            with gpiod.Chip(str(ruta)) as chip:
                if chip.get_info().label == "pinctrl-rp1":
                    return str(ruta)
        except PermissionError:
            continue
    raise RuntimeError("No se encontró el GPIO RP1 accesible. Revisa los permisos o indica --chip.")


@contextmanager
def abrir_infrarrojo(chip=None, *, rx_activo_bajo=True, tx_activo_bajo=False):
    import gpiod
    from gpiod.line import Bias, Direction, Value

    ajustes = {
        TX: gpiod.LineSettings(
            direction=Direction.OUTPUT,
            active_low=tx_activo_bajo,
            output_value=Value.INACTIVE,
        ),
        RX: gpiod.LineSettings(
            direction=Direction.INPUT,
            active_low=rx_activo_bajo,
            bias=Bias.PULL_UP if rx_activo_bajo else Bias.PULL_DOWN,
        ),
    }
    with gpiod.request_lines(chip or chip_pi5(gpiod), consumer="nika-ir", config=ajustes) as lineas:
        enlace = EnlaceIR(lineas, Value)
        try:
            yield enlace
        finally:
            enlace.emitir(False)


def probar_pulsos(ir, cantidad):
    """Envía pulsos y cuenta las transiciones del receptor de inactivo a activo."""
    detectados = 0

    try:
        ir.emitir(False)
        sleep(PAUSA_INICIAL)
        anterior = ir.recibe()
        for _ in range(cantidad):
            for encendido, duracion in ((True, PULSO), (False, PAUSA)):
                ir.emitir(encendido)
                fin = monotonic() + duracion
                while monotonic() < fin:
                    activo = ir.recibe()
                    if activo and not anterior:
                        detectados += 1
                    anterior = activo
                    sleep(MUESTREO)
    finally:
        ir.emitir(False)

    return detectados


def main():
    parser = argparse.ArgumentParser(description="Emite pulsos IR y muestra cuántos detecta el receptor.")
    parser.add_argument(
        "pulsos", nargs="?", default=2, type=int, choices=range(1, 5),
        help="Cantidad de pulsos (por defecto: 2).",
    )
    parser.add_argument("--chip", help="Ruta GPIO, por ejemplo /dev/gpiochip0")
    parser.add_argument("--rx-activo-alto", action="store_true")
    parser.add_argument("--tx-activo-bajo", action="store_true")
    args = parser.parse_args()

    try:
        with abrir_infrarrojo(
            args.chip,
            rx_activo_bajo=not args.rx_activo_alto,
            tx_activo_bajo=args.tx_activo_bajo,
        ) as ir:
            detectados = probar_pulsos(ir, args.pulsos)
    except KeyboardInterrupt:
        return

    print(f"Pulsos enviados: {args.pulsos}")
    print(f"Pulsos detectados: {detectados}")


if __name__ == "__main__":
    main()
