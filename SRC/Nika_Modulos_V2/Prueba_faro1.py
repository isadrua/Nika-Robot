"""
prueba_faro.py  -  PRUEBA: SEGUIR EL CARRIL BUSCANDO EL FARO Y MANDAR LOS PULSOS
==================================================================================
Sin ordenes (no lee tags de orden). Nika:
    1) espera ver el carril estable y arranca
    2) sigue el carril despacio con el receptor IR SIEMPRE armado
    3) en cuanto ve el faro, frena (el hilo IR manda el freno al instante) y manda los 6 pulsos
    4) escucha la respuesta de la base y la imprime en la terminal
    5) se queda parada (DETENIDO). Para repetir: boton Reiniciar de la pagina (o Ctrl + C y correr de nuevo)

Se usan los mismos modulos de siempre (camara, vision, movimiento, comunicacion, estaciones_ir...),
asi que esto prueba el codigo real. Solo se reemplaza decisiones.py por la logica minima de abajo.

Correrlo (desde la carpeta de Nika, en la Raspberry), SIN main.py al mismo tiempo (los dos usan la camara y los GPIO):
    python3 prueba_faro.py
Pagina (video, boton PARAR, calibrar suelo...):  http://IP_DE_LA_RASPBERRY:8000
"""
import threading
import time

import camara
import comunicacion
import movimiento
import transmision
import vision
import vision_obstaculos
from config import FRAMES_PARA_ARRANCAR, FRAMES_PERDIDO, CURVA_PERDIDA_S, ERRORES_CICLO_MAX
from estaciones_ir import EnlaceEstaciones, PULSOS_ESTACION
from memoria import mem

# ----------------------------- AJUSTES DE LA PRUEBA -----------------------------
DESTINO = 4                # estacion a la que "pregunta": PULSOS_ESTACION[4] = 6 pulsos. (0:2, 1:3, 2:4, 3:5, 4:6, 5:7 pulsos)
VELOCIDAD_PRUEBA = 20      # velocidad maxima (%) mientras busca el faro. 20 = la de cada pulso de la aproximacion normal; si se queda
                           # parada sin moverse sube de a 2; si llega muy rapido al faro, bajala
SERVIDOR_WEB = True        # True = abre la pagina (video + PARAR). False = solo terminal (para cerrar: Ctrl + C)
# ---------------------------------------------------------------------------------

_fase_vista = None
_estado_visto = None


def _frases_fase(fase):
    return {"ESPERA_OSCURIDAD": "pulsos enviados: espero que se apague el faro",
            "ESPERA_ACEPTACION": "espero la respuesta de entrada de la base",
            "ESPERA_FIN": "la base acepto: espero los 9 pulsos de fin",
            "COMPLETO": "la base mando los 9 pulsos de fin",
            "RECHAZADO": "la base RECHAZO la consulta (8 pulsos)"}.get(fase, fase)


def _detener(motivo):
    movimiento.frenar()
    mem.estado = "DETENIDO: " + motivo
    mem.ultima_accion = motivo
    print("DETENIDO:", motivo, flush=True)


def _atender_faro(ir):
    """Estado ESTACION_IR: parada frente a la base, manda los pulsos y cuenta lo que contesta."""
    global _fase_vista
    movimiento.mantener_frenado()
    if ir.error:
        _detener("error IR: " + str(ir.error))
        return
    op = mem.intercambio_ir
    if op is None:
        op = ir.iniciar(
            DESTINO,
            lambda o: mem.intercambio_ir is o and mem.estado == "ESTACION_IR"
            and not mem.freno_manual and not mem.modo_manual)
        mem.intercambio_ir = op
        _fase_vista = None
        op.continuar.set()                   # a partir de aqui el hilo IR manda los pulsos
        mem.ultima_accion = "mando %d pulsos" % op.pulsos
        print(">>> FARO: mando %d pulsos (estacion %d)" % (op.pulsos, DESTINO), flush=True)
        return
    if op.fase != _fase_vista:
        _fase_vista = op.fase
        mem.ultima_accion = _frases_fase(op.fase)
        print("    IR:", mem.ultima_accion, flush=True)
    if op.fase == "COMPLETO":
        mem.intercambio_ir = None
        _detener("prueba terminada, la base respondio bien (Reiniciar para repetir)")
    elif op.fase == "RECHAZADO":
        mem.intercambio_ir = None
        _detener("la base rechazo la consulta (Reiniciar para repetir)")
    elif op.fase == "ERROR":
        mem.intercambio_ir = None
        _detener("error en el intercambio: " + str(op.detalle))


def decidir_prueba(info, ir):
    """Se llama una vez por frame (en lugar de decisiones.decidir)."""
    ahora = time.time()
    mem.ir_rx, mem.ir_tx = ir.luz(), ir.emisor()
    mem.ir_racha, mem.ir_ultima = ir.racha(), ir.ultima_racha()
    # Receptor siempre armado mientras navega: si ve el faro, el hilo IR frena al instante
    ir.armar(mem.estado == "NAVEGANDO")
    if mem.faro_freno and mem.estado not in ("NAVEGANDO", "ESTACION_IR"):
        mem.faro_freno = False

    if mem.estado == "MANUAL":
        return
    if mem.estado.startswith("DETENIDO"):
        movimiento.mantener_frenado()
        return
    if ir.error:
        _detener("error IR: " + str(ir.error))
        return

    # ---- Esperando el carril para arrancar ----
    if mem.estado == "ESPERANDO":
        mem.frames_ok = mem.frames_ok + 1 if info["carril"] else 0
        if mem.frames_ok >= FRAMES_PARA_ARRANCAR:
            if mem.ref_suelo is None:
                mem.pedir_calibracion = True         # aprende el suelo (el camino delante debe estar libre)
            mem.t_inicio_nav = ahora
            mem.perdido_frames = 0
            mem.lat_f = mem.giro_f = 0.0
            mem.av_f = float(VELOCIDAD_PRUEBA)
            mem.faro_freno = False
            mem.estado = "NAVEGANDO"
            mem.ultima_accion = "arranco: busco el faro"
            print("Carril estable: sigo el carril buscando el faro", flush=True)
        return

    # ---- Frente a la base: pulsos ----
    if mem.estado == "ESTACION_IR":
        _atender_faro(ir)
        return

    # ---- Navegando buscando el faro ----
    if mem.estado == "NAVEGANDO":
        faro = ir.faro()
        mem.faro_visto = faro
        if mem.faro_freno and not faro:
            mem.faro_freno = False                   # el faro se apago antes de que el ciclo lo viera
        if faro:
            movimiento.frenar()
            mem.estado = "ESTACION_IR"
            mem.ultima_accion = "faro detectado: freno"
            print(">>> FARO DETECTADO: freno", flush=True)
            return
        if mem.obstaculo:                            # seguridad: obstaculo delante = parada hasta que se retire
            movimiento.mantener_frenado()
            mem.ultima_accion = "obstaculo delante: parado"
            return
        if info["carril"]:
            mem.perdido_frames = 0
            mem.t_perdido_curva = None
            av, lat, giro = movimiento.calcular_mando(info)
            if av > VELOCIDAD_PRUEBA:                # misma proporcion de avance / lateral / giro, solo mas despacio
                k = VELOCIDAD_PRUEBA / float(av)
                av, lat, giro = VELOCIDAD_PRUEBA, int(lat * k), int(giro * k)
            movimiento.enviar_continuo(av, lat, giro, ahora)
            mem.ultima_accion = "sigo el carril buscando el faro"
            if info["lineas"] != "ambas":
                mem.ultima_accion += " (" + info["lineas"] + ")"
            return
        # sin carril
        if mem.modo_curva and CURVA_PERDIDA_S > 0:
            if mem.t_perdido_curva is None:
                mem.t_perdido_curva = ahora
            if ahora - mem.t_perdido_curva <= CURVA_PERDIDA_S:
                movimiento.enviar_continuo(*mem.ultimo_cmd, ahora)   # sigue la curva aunque no vea las lineas
                mem.ultima_accion = "curva sin ver lineas: sigo girando"
                return
        mem.perdido_frames += 1
        movimiento.frenar()
        mem.ultima_accion = "no veo el carril (%d/%d)" % (mem.perdido_frames, FRAMES_PERDIDO)
        if mem.perdido_frames >= FRAMES_PERDIDO:
            _detener("perdi el carril")


def bucle_principal(ir):
    """Mismo ciclo de main.py: capturar -> ver -> decidir -> transmitir."""
    global _estado_visto
    errores = 0
    while True:
        try:
            frame = camara.capturar()
            with mem.cerrojo:
                calibrar = mem.pedir_calibracion
                mem.pedir_calibracion = False
                frame, info = vision.procesar(frame, calibrar)
                vision_obstaculos.actualizar_obstaculo(info)
                mem.ultimo_info = info
                movimiento.actualizar_modo_curva(info)
                decidir_prueba(info, ir)
                if mem.estado != _estado_visto:
                    _estado_visto = mem.estado
                    print("[estado]", mem.estado, flush=True)
            transmision.publicar(frame, info)
            errores = 0
        except Exception as e:
            errores += 1
            print("Error en el ciclo (%d/%d): %s" % (errores, ERRORES_CICLO_MAX, e), flush=True)
            comunicacion.parar_esp32()
            if errores >= ERRORES_CICLO_MAX:
                with mem.cerrojo:
                    mem.estado = "DETENIDO: errores repetidos en el ciclo"
            time.sleep(0.1)


def main():
    if DESTINO not in PULSOS_ESTACION:
        raise SystemExit("DESTINO %r no existe en PULSOS_ESTACION" % DESTINO)
    comunicacion.iniciar()
    camara.iniciar()
    transmision.iniciar()
    threading.Thread(target=comunicacion.bucle_telemetria, daemon=True).start()
    try:
        with EnlaceEstaciones() as ir:              # el receptor IR queda encendido todo el tiempo
            threading.Thread(target=bucle_principal, args=(ir,), daemon=True).start()
            print("Prueba del faro lista: %d pulsos al encontrarlo. Esperando el carril..." % PULSOS_ESTACION[DESTINO], flush=True)
            try:
                if SERVIDOR_WEB:
                    import servidor_web
                    servidor_web.iniciar_servidor()
                else:
                    while True:
                        time.sleep(1)
            finally:
                mem.freno_manual = True
                comunicacion.parar_esp32()           # Ctrl + C: frena los 4 motores
    except (ImportError, OSError, RuntimeError) as error:
        comunicacion.parar_esp32()
        raise SystemExit("No se pudo iniciar la prueba: %s" % error) from error


if __name__ == "__main__":
    main()