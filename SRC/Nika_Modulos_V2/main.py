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
import time

import camara
import comunicacion
import decisiones
import movimiento
import sensores
import servidor_web
import transmision
import vision
import vision_obstaculos
from config import IR_ACTIVO, ERRORES_CICLO_MAX
from estaciones_ir import EnlaceEstaciones, EnlaceNulo
from memoria import mem


def bucle_principal(ir):
    """Hilo del ciclo del robot (corre aunque no tengas el navegador abierto).
    Todo el ciclo va dentro de un try: un error suelto frena a Nika y reintenta; si se repite ERRORES_CICLO_MAX
    veces seguidas pasa a DETENIDO (el hilo sigue vivo para repetir el freno)."""
    t_fps, n_fps, acum, n_tags = time.time(), 0, [0.0, 0.0, 0.0], 0
    errores = 0
    while True:
        try:
            t0 = time.perf_counter()
            # 1) Ver
            frame = camara.capturar()                 # fuera del cerrojo: puede tardar
            t1 = time.perf_counter()
            # Desde aqui hasta decidir, la memoria es del ciclo: los botones de la web esperan a que termine el frame
            with mem.cerrojo:
                calibrar = mem.pedir_calibracion
                mem.pedir_calibracion = False
                frame, info = vision.procesar(frame, calibrar)
                t2 = time.perf_counter()

                # 2) Interpretar lo visto
                vision_obstaculos.actualizar_obstaculo(info)
                confirmados = decisiones.actualizar_tags(info["tags"])
                mem.ultimo_info = info
                if not comunicacion.faro_bloqueado():
                    movimiento.actualizar_modo_curva(info)

                # 3) Decidir y mover
                decisiones.decidir(info, confirmados, ir)

            # 4) Entregar el frame al hilo del video (pinta y comprime alla, sin hacer esperar a Nika)
            transmision.publicar(frame, info)
            t3 = time.perf_counter()
            errores = 0
        except Exception as e:
            errores += 1
            print("Error en el ciclo (%d/%d): %s" % (errores, ERRORES_CICLO_MAX, e))
            comunicacion.parar_esp32()                # un fallo no debe dejar el ultimo mando activo
            if errores >= ERRORES_CICLO_MAX:
                with mem.cerrojo:
                    mem.estado = "DETENIDO: errores repetidos en el ciclo"
                    mem.ultima_accion = "revisar camara/vision y pulsar Reiniciar"
            time.sleep(0.1)
            continue

        # Diagnostico: cada 5 s imprime FPS y cuanto tarda cada etapa (si FPS < ~10, la causa de
        # 'se pierde' suele ser la lentitud: Nika corrige con informacion vieja)
        n_fps += 1
        if info["tags"]:
            n_tags += 1
        acum[0] += t1 - t0
        acum[1] += t2 - t1
        acum[2] += t3 - t2
        if time.time() - t_fps >= 5:
            dt = time.time() - t_fps
            print("FPS %.1f | camara %.0f ms | vision %.0f ms | decidir %.0f ms | tags vistos en %d de %d frames" %
                  (n_fps / dt, 1000 * acum[0] / n_fps, 1000 * acum[1] / n_fps, 1000 * acum[2] / n_fps, n_tags, n_fps))
            t_fps, n_fps, acum, n_tags = time.time(), 0, [0.0, 0.0, 0.0], 0


def main():
    comunicacion.iniciar()      # abre el I2C con la ESP32
    sensores.iniciar()          # final de carrera
    camara.iniciar()            # enciende la camara
    transmision.iniciar()       # hilo que pinta y comprime el video (aparte del ciclo del robot)

    threading.Thread(target=comunicacion.bucle_telemetria, daemon=True).start()
    try:
        # El enlace IR es dueno de los GPIO 23 (RX) y 24 (TX). Con IR_ACTIVO = False se usa uno "nulo" que no toca nada.
        with (EnlaceEstaciones() if IR_ACTIVO else EnlaceNulo()) as ir:
            servidor_web.enlace_ir = ir
            threading.Thread(target=bucle_principal, args=(ir,), daemon=True).start()
            try:
                servidor_web.iniciar_servidor()
            finally:
                mem.freno_manual = True
                comunicacion.parar_esp32()   # al cerrar con Ctrl + C, frena los 4 motores
    except (ImportError, OSError, RuntimeError) as error:
        mem.estado = "DETENIDO: no se pudo iniciar Nika"
        comunicacion.parar_esp32()
        raise SystemExit(f"No se pudo iniciar Nika: {error}") from error


if __name__ == "__main__":
    main()