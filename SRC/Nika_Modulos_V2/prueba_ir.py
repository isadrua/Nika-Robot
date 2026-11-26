from time import monotonic, sleep
from gpiozero import DigitalInputDevice, LED


def recibir_rafaga(rx, espera=None):
    """Cuenta pulsos de 50 a 500 ms. La ráfaga termina tras 700 ms de silencio."""
    limite = monotonic() + espera if espera is not None else None
    inicio = None
    ultimo = None
    cantidad = 0

    while True:
        ahora = monotonic()
        if rx.is_active:  # GPIO 23 en LOW = luz IR
            if inicio is None:
                inicio = ahora
        elif inicio is not None:
            if 0.05 <= ahora - inicio <= 0.5:
                cantidad += 1
                ultimo = ahora
            inicio = None

        if ultimo is not None and inicio is None and ahora - ultimo >= 0.7:
            return cantidad
        if limite is not None and cantidad == 0 and ahora >= limite:
            if inicio is None or ahora - inicio > 0.5:
                return 0
        sleep(0.005)


with DigitalInputDevice(23, pull_up=True) as rx, LED(24) as tx:
    print("Buscando el faro de descarga 1...")
    while True:
        rx.wait_for_active()
        if not rx.wait_for_inactive(timeout=0.3):
            break

    print("Faro detectado. Enviando 4 pulsos...")
    for i in range(4):
        tx.on()
        sleep(0.2)
        tx.off()
        if i < 3:
            sleep(0.2)

    # Esperar 100 ms seguidos de oscuridad antes de leer la respuesta.
    limite = monotonic() + 4
    while True:
        restante = limite - monotonic()
        if restante <= 0 or not rx.wait_for_inactive(timeout=restante):
            raise SystemExit("El faro siguió encendido después del envío.")
        if not rx.wait_for_active(timeout=0.1):
            break

    respuesta = recibir_rafaga(rx, espera=4)
    print(f"Respuesta de entrada: {respuesta} pulsos")
    if respuesta == 7:
        print("Comunicación confirmada. Esperando fin de descarga...")
        salida = recibir_rafaga(rx)
        print(f"Salida: {salida} pulsos")
        print("Descarga terminada." if salida == 9 else "Señal de salida inesperada.")
    elif respuesta == 8:
        print("La estación recibió la consulta y la rechazó.")
    else:
        print("Sin respuesta válida de entrada.")
        