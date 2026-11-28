"""Monitor digital de NIKA. Sin argumento solo escucha; con 4 prueba Descarga 1."""
import argparse
from time import monotonic, sleep

from gpiozero import DigitalInputDevice, LED


def nivel(activo):
    return "HIGH (1)" if activo else "LOW (0)"


def probar(rx, tx, cantidad):
    anterior = rx.is_active
    inicio = None
    cambios = cuenta = enviados = 0
    ultimo_fin = 0.0
    encendido = False
    proximo_tx = monotonic()
    proximo_reporte = proximo_tx
    print("Escuchando GPIO 23. Ctrl+C para salir.", flush=True)
    while True:
        ahora = monotonic()
        activo = rx.is_active
        transmitiendo = enviados < cantidad
        if cuenta and not anterior and ahora - ultimo_fin >= 0.7:
            print(f"RÁFAGA RX: {cuenta} pulsos" + (" · 9 de 9" if cuenta == 9 else ""), flush=True)
            cuenta = 0
        if activo != anterior:
            cambios += 1
            detalle = ""
            if activo:
                inicio = None if transmitiendo else ahora
            elif inicio is not None:
                duracion = ahora - inicio
                detalle = f" · {duracion * 1000:.0f} ms"
                if 0.050 <= duracion <= 0.500:
                    cuenta += 1
                    ultimo_fin = ahora
                    detalle += f" · pulso RX {cuenta}"
                inicio = None
            if transmitiendo:
                detalle += " · durante envío"
            print(f"CAMBIO RX: {nivel(activo)}{detalle}", flush=True)
            anterior = activo
        if ahora >= proximo_reporte:
            print(f"NIKA LEE GPIO 23: {nivel(activo)} | cambios: {cambios} | pulsos en ráfaga: {cuenta}", flush=True)
            proximo_reporte = ahora + 1.0
        if transmitiendo and ahora >= proximo_tx:
            encendido = not encendido
            if encendido:
                tx.on()
            else:
                tx.off()
                enviados += 1
                print(f"TX GPIO 24: {enviados}/{cantidad}", flush=True)
            proximo_tx = monotonic() + 0.2
        sleep(0.002)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pulsos", nargs="?", type=int, default=0, choices=range(21))
    cantidad = parser.parse_args().pulsos
    try:
        with DigitalInputDevice(23, pull_up=None, active_state=True) as rx, LED(24) as tx:
            probar(rx, tx, cantidad)
    except KeyboardInterrupt:
        print("\nPrueba terminada.")
