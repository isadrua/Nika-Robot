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
  /registro         descarga registro_curvas.csv (bitacora para afinar curvas)
"""
import os
import time

from flask import Flask, Response, jsonify, request, send_file

from config import TAGS, CMD_RESET_ENC, PUERTO_WEB
from memoria import mem
import camara
import comunicacion
import transmision
import decisiones
from sensores import esta_cargado

app = Flask(__name__)
enlace_ir = None  # main.py publica el vigilante GPIO activo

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
    tele = mem.tele
    navegando = mem.estado in ("NAVEGANDO", "BUSCANDO", "OBSTACULO")
    tam_meta = mem.ultimo_info.get("tags", {}).get(mem.meta) if mem.meta is not None else None
    return jsonify({
        "estado": mem.estado,
        "tam_meta": int(tam_meta) if tam_meta is not None else None,
        "buscando_faro": bool(mem.meta is not None and time.time() < mem.aprox_hasta),
        "faro_visto": bool(mem.faro_visto),
        "aprox_modo": mem.aprox_modo,
        "meta_armada": bool(mem.meta_armada),
        "ir_rx": bool(mem.ir_rx),
        "ir_tx": bool(mem.ir_tx),
        "ir_racha": float(mem.ir_racha),
        "ir_ultima": float(mem.ir_ultima),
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
    })


@app.route("/reiniciar")
def reiniciar():
    """Vuelve al modo automatico desde cero."""
    comunicacion.parar_esp32()                  # primero frena (no espera al cerrojo)
    with mem.cerrojo:                           # el ciclo del robot no esta a mitad de una decision
        if comunicacion.faro_bloqueado():
            if (not mem.estado.startswith("DETENIDO") or enlace_ir is None
                    or not enlace_ir.liberar_freno(solo_oscuro=True)):
                return "Bloqueo IR activo: termine el protocolo o pulse PARAR y despeje el faro antes de reiniciar", 409
        mem.modo_manual = False
        mem.reiniciar()
        mem.freno_manual = False
    return "Automatico: esperando el carril (con el camino libre)"


@app.route("/manual")
def activar_manual():
    """Pasa a manejo manual. Frena primero y bloquea la navegacion automatica."""
    comunicacion.parar_esp32()
    with mem.cerrojo:
        if comunicacion.faro_bloqueado():
            return "Bloqueo IR activo: no se permite modo manual", 409
        mem.modo_manual = True
        mem.freno_manual = False
        mem.estado = "MANUAL"
        comunicacion.parar_esp32()  # ninguna decision auto puede adelantarse al freno
    return "Modo manual activado"


@app.route("/mover")
def mover():
    """Orden manual continua: av, lat y giro de -100 a 100."""
    def valor(nombre):
        try:
            return int(max(-100, min(100, float(request.args.get(nombre, 0)))))
        except ValueError:
            return 0
    if comunicacion.faro_bloqueado():
        return "Bloqueo IR activo: movimiento prohibido", 409
    if not mem.modo_manual:
        return "Primero activa el modo manual"
    ok = comunicacion.mandar_movimiento(valor("av"), valor("lat"), valor("giro"), "manual")
    return "ok" if ok else "La ESP32 no contesta"


@app.route("/parar")
def parar():
    """Freno de los 4 motores. En manual solo frena; en automatico ademas bloquea."""
    if mem.modo_manual and not comunicacion.faro_bloqueado():
        comunicacion.parar_esp32()
        return "Freno aplicado"
    mem.freno_manual = True           # desde ya enviar() rechaza cualquier avance
    comunicacion.parar_esp32()
    with mem.cerrojo:
        mem.estado = "DETENIDO: boton PARAR"
    return "Robot detenido"


@app.route("/probar_giro")
def probar_giro():
    """Prueba el giro de 90 grados a la izquierda (para calibrar GIRO_90_CM). Pon a Nika en un lugar libre."""
    if mem.modo_manual:
        return "Primero sal del modo manual (boton Reiniciar)"
    with mem.cerrojo:
        if comunicacion.faro_bloqueado():
            return "Bloqueo IR activo: giro prohibido", 409
        mem.freno_manual = False
        decisiones.iniciar_giro_prueba()
    return "Girando 90 grados a la izquierda (prueba). Al terminar mide cuantos grados giro de verdad"


@app.route("/calibrar_suelo")
def calibrar_suelo():
    """Aprende el color del suelo. El camino delante del robot debe estar libre."""
    mem.pedir_calibracion = True
    return "Aprendiendo el suelo: el camino delante debe estar libre"


@app.route("/bloquear_exposicion")
def bloquear_exposicion():
    """Fija exposicion y balance de blancos (el color ya no cambia solo de una curva a otra)."""
    return camara.bloquear_exposicion()


@app.route("/liberar_exposicion")
def liberar_exposicion():
    return camara.liberar_exposicion()


@app.route("/registro")
def registro_curvas():
    from registro import ARCHIVO
    if not os.path.exists(ARCHIVO):
        return "Aun no hay registro (LOG_CURVAS = False o no se ha navegado)", 404
    return send_file(ARCHIVO, mimetype="text/csv", as_attachment=True, download_name="registro_curvas.csv")


@app.route("/reset_encoders")
def reset_encoders():
    """Pone en 0 los contadores de encoder de la ESP32."""
    ok = comunicacion.enviar(CMD_RESET_ENC)
    return "Encoders en 0" if ok else "La ESP32 no contesta"


def iniciar_servidor():
    """Arranca el servidor (bloquea hasta que cierres con Ctrl + C)."""
    app.run(host="0.0.0.0", port=PUERTO_WEB)