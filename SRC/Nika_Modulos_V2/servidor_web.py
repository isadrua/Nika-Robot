"""
servidor_web.py  -  LA PAGINA WEB Y SUS BOTONES
================================================
Servidor Flask. Entrega la pagina (pagina.html), el video en vivo y responde a los botones:
  /            la pagina              /video       el video en vivo
  /estado      datos para la pagina   /reiniciar   vuelve a automatico desde cero
  /manual      control manual         /mover       orden manual (av, lat, giro)
  /parar       freno                  /calibrar_suelo   aprende el color del suelo
  /reset_encoders   encoders en 0
  /probar_giro      prueba el giro de 90 grados (calibrar GIRO_90_CM)
"""
import os
import time
import secrets
from concurrent.futures import Future, TimeoutError
from queue import Empty, Full, Queue

from flask import Flask, Response, jsonify, request

from config import TAGS, CMD_RESET_ENC, PUERTO_WEB
from memoria import mem
import camara
import comunicacion
import transmision
import decisiones
from sensores import esta_cargado

app = Flask(__name__)
_clave = os.environ.get("NIKA_CONTROL_TOKEN") or secrets.token_urlsafe(16)
_pedidos = Queue(maxsize=32)
_estado_publicado = {}


def control(ruta):
    """Flask valida y encola. Solo el ciclo de Nika ejecuta las acciones."""
    def registrar(accion):
        @app.post(ruta, endpoint=accion.__name__)
        def recibir():
            clave = request.headers.get("X-Nika-Control", "")
            if not secrets.compare_digest(clave.encode(), _clave.encode()):
                return "Clave de control incorrecta", 403
            argumentos = ()
            if ruta == "/mover":
                try:
                    argumentos = tuple(max(-100, min(100, int(request.args.get(k, 0))))
                                       for k in ("av", "lat", "giro"))
                except ValueError:
                    return "Movimiento invalido", 400
            resultado = Future()
            try:
                _pedidos.put_nowait((accion, argumentos, resultado))
            except Full:
                return "Cola de control ocupada", 503
            try:
                return resultado.result(timeout=1.5)
            except TimeoutError:
                resultado.cancel()
                return "El ciclo del robot no responde", 503
        return accion
    return registrar


def procesar_controles():
    for _ in range(32):
        try:
            accion, args, resultado = _pedidos.get_nowait()
        except Empty:
            break
        if resultado.set_running_or_notify_cancel():
            try:
                resultado.set_result(accion(*args))
            except Exception as error:
                resultado.set_exception(error)


with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "pagina.html"), encoding="utf-8") as f:
    PAGINA = f.read()


@app.route("/")
def inicio():
    return PAGINA


@app.route("/video")
def video():
    return Response(transmision.generar_frames(),
                    mimetype="multipart/x-mixed-replace; boundary=frame")


@app.route("/estado")
def estado_json():
    return jsonify(_estado_publicado)


def publicar_estado():
    global _estado_publicado
    tele = mem.tele.copy()
    navegando = mem.estado in ("NAVEGANDO", "APROXIMANDO", "BUSCANDO", "OBSTACULO")
    tam_meta = mem.ultimo_info.get("tags", {}).get(mem.meta) if mem.meta is not None else None
    _estado_publicado = {
        "estado": "PAUSA_I2C" if mem.pausa_i2c is not None else mem.estado,
        "llego": mem.estado == "ESTACION_IR",
        "tam_meta": int(tam_meta) if tam_meta is not None else None,
        "modo": "manual" if mem.modo_manual else "auto",
        "meta": TAGS[mem.meta][0] if mem.meta is not None else None,
        "accion": mem.ultima_accion,
        "tiempo": int(time.time() - mem.t_inicio_nav) if navegando else 0,
        "carril": bool(mem.ultimo_info.get("carril")),
        "obstaculo": bool(mem.obstaculo),
        "obst_pct": int(mem.obst_frac * 100),
        "obst_cm": mem.obst_cm_val,
        "lineas": mem.ultimo_info.get("lineas", "ninguna"),
        "suelo_ok": mem.ref_suelo is not None,
        "esp_ok": bool(tele["ok"]),
        "cargado": esta_cargado(),
        "enc": [{"pulsos": tele["pulsos"][i], "cm": tele["cm"][i], "vel": tele["vel"][i]}
                for i in range(4)],
    }


@control("/reiniciar")
def reiniciar():
    """Vuelve al modo automatico desde cero."""
    comunicacion.parar_esp32()
    mem.modo_manual = False
    mem.reiniciar()
    mem.freno_manual = False
    return "Automatico: esperando el carril (con el camino libre)"


@control("/manual")
def activar_manual():
    """Pasa a manejo manual. Frena primero y bloquea la navegacion automatica."""
    mem.modo_manual = True            # desde ahora enviar() rechaza las ordenes automaticas
    comunicacion.parar_esp32()
    mem.freno_manual = False
    mem.pausa_i2c = None
    mem.intercambio_ir = None
    mem.estado = "MANUAL"
    return "Modo manual activado"


@control("/mover")
def mover(av, lat, giro):
    if not mem.tele["ok"]:
        comunicacion.parar_esp32()
        return "Esperando telemetria de la ESP32"
    if not mem.modo_manual:
        return "Primero activa el modo manual"
    ok = comunicacion.mandar_movimiento(av, lat, giro, "manual")
    return "ok" if ok else "La ESP32 no contesta"


@control("/parar")
def parar():
    """Freno de los 4 motores. En manual solo frena; en automatico ademas bloquea."""
    if mem.modo_manual:
        comunicacion.parar_esp32()
        return "Freno aplicado"
    mem.freno_manual = True
    comunicacion.parar_esp32()
    mem.pausa_i2c = None
    mem.estado = "DETENIDO: boton PARAR"
    return "Robot detenido"


@control("/probar_giro")
def probar_giro():
    """Prueba el giro de 90 grados a la izquierda (para calibrar GIRO_90_CM). Pon a Nika en un lugar libre."""
    if mem.modo_manual:
        return "Primero sal del modo manual (boton Reiniciar)"
    mem.freno_manual = False
    decisiones.iniciar_giro_prueba()
    return "Girando 90 grados a la izquierda (prueba). Al terminar mide cuantos grados giro de verdad"


@control("/calibrar_suelo")
def calibrar_suelo():
    """Aprende el color del suelo. El camino delante del robot debe estar libre."""
    mem.pedir_calibracion = True
    return "Aprendiendo el suelo: el camino delante debe estar libre"


@control("/bloquear_exposicion")
def bloquear_exposicion():
    """Fija exposicion y balance de blancos (el color ya no cambia solo de una curva a otra)."""
    return camara.bloquear_exposicion()


@control("/liberar_exposicion")
def liberar_exposicion():
    return camara.liberar_exposicion()


@control("/reset_encoders")
def reset_encoders():
    """Pone en 0 los contadores de encoder de la ESP32."""
    ok = comunicacion.enviar(CMD_RESET_ENC)
    return "Encoders en 0" if ok else "La ESP32 no contesta"


def iniciar_servidor():
    """Arranca el servidor (bloquea hasta que cierres con Ctrl + C)."""
    print("Clave de control web:", _clave, flush=True)
    app.run(host="0.0.0.0", port=PUERTO_WEB)
