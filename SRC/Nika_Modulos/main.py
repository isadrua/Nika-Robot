"""
main.py  -  EL PROGRAMA PRINCIPAL DE NIKA
==========================================
Solo ARMA el robot: enciende los modulos, lanza los hilos y repite el ciclo
    capturar -> ver -> decidir -> transmitir
Todo el trabajo real esta en los otros modulos.

Para correrlo (desde la carpeta de este archivo, en la Raspberry):
    python3 main.py
Y abre en el navegador:   http://IP_DE_LA_RASPBERRY:8000
"""
import threading

import camara
import comunicacion
import decisiones
import movimiento
import sensores
import servidor_web
import transmision
import vision
import vision_obstaculos
from memoria import mem


def bucle_principal():
    """Hilo del ciclo del robot (corre aunque no tengas el navegador abierto)."""
    while True:
        # 1) Ver
        frame = camara.capturar()
        calibrar = mem.pedir_calibracion
        mem.pedir_calibracion = False
        frame, info = vision.procesar(frame, calibrar)

        # 2) Interpretar lo visto
        vision_obstaculos.actualizar_obstaculo(info)
        confirmados = decisiones.actualizar_tags(info["tags"])
        mem.ultimo_info = info
        movimiento.actualizar_modo_curva(info)

        # 3) Decidir y mover
        try:
            decisiones.decidir(info, confirmados)
        except Exception as e:
            print("Error interno en decidir:", e)
            comunicacion.parar_esp32()
            mem.estado = "DETENIDO: error interno"

        # 4) Transmitir el video
        transmision.publicar(frame)


def main():
    comunicacion.iniciar()      # abre el I2C con la ESP32
    sensores.iniciar()          # final de carrera
    camara.iniciar()            # enciende la camara

    threading.Thread(target=comunicacion.bucle_telemetria, daemon=True).start()
    threading.Thread(target=bucle_principal, daemon=True).start()
    try:
        servidor_web.iniciar_servidor()
    finally:
        comunicacion.parar_esp32()   # al cerrar con Ctrl + C, frena los 4 motores


if __name__ == "__main__":
    main()
