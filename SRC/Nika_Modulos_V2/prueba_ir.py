#!/usr/bin/env python3
"""
Prueba_IR_V2.py - Prueba del emisor IR y del receptor (LED en inversa) de Nika.

  Emisor   (KY-005)           -> BCM24 (HIGH = encendido)
  Receptor (LED en inversa)   -> BCM23 (cátodo, pata corta) y GND (ánodo, pata larga)
                                 SIN resistencia hacia GND.

Principio: se carga el LED poniendo el pin en HIGH, se pasa a entrada y se mide
cuánto tarda en descargarse. Con luz IR se descarga MÁS RÁPIDO.

Abre en el navegador:  http://IP_DE_LA_PI:5001
IMPORTANTE: cierra antes el programa principal de Nika (usa los mismos pines).
"""

import atexit
import statistics
import threading
import time
from collections import deque

from flask import Flask, jsonify, render_template_string
from gpiozero import LED, Device

# ---------------- CONFIGURACION ----------------
PIN_EMISOR = 24
PIN_RECEPTOR = 23
PUERTO_WEB = 5001
DURACION_PULSO_S = 0.3     # duración del botón "Pulso"
CARGA_S = 0.002            # tiempo de carga del LED (2 ms)
TIMEOUT_S = 0.100          # si no se descarga en 100 ms, se corta la medición
FACTOR_UMBRAL = 0.5        # detecta si el tiempo < base * FACTOR (más bajo = menos sensible)
# -----------------------------------------------

emisor = LED(PIN_EMISOR)   # se crea primero para que gpiozero inicialice el sistema de pines
pin_rx = Device.pin_factory.pin(PIN_RECEPTOR)
pin_rx.function = "input"
pin_rx.pull = "floating"   # sin pull-up ni pull-down

lock_pin = threading.Lock()
lock = threading.Lock()
datos = {
    "t_ms": None,          # tiempo de descarga actual (ms)
    "base_ms": None,       # tiempo de descarga sin luz (calibración)
    "detectando": False,
    "detecciones": 0,
    "ultima": None,
}


def medir_descarga():
    """Carga el LED y devuelve los segundos que tarda en descargarse."""
    with lock_pin:
        pin_rx.function = "output"
        pin_rx.state = 1
        time.sleep(CARGA_S)
        pin_rx.function = "input"
        t0 = time.perf_counter()
        while pin_rx.state:
            if time.perf_counter() - t0 > TIMEOUT_S:
                return TIMEOUT_S
        return time.perf_counter() - t0


def calibrar():
    """Mide el tiempo base SIN luz (emisor apagado). Llámalo sin apuntar el emisor."""
    estaba_encendido = emisor.is_lit
    emisor.off()
    time.sleep(0.1)
    lecturas = [medir_descarga() for _ in range(15)]
    with lock:
        datos["base_ms"] = statistics.median(lecturas) * 1000
    if estaba_encendido:
        emisor.on()


def hilo_lectura():
    ultimas = deque(maxlen=3)
    detectando_antes = False
    while True:
        ultimas.append(medir_descarga())
        t_ms = statistics.median(ultimas) * 1000
        with lock:
            base = datos["base_ms"]
            detectando = base is not None and t_ms < base * FACTOR_UMBRAL
            datos["t_ms"] = t_ms
            datos["detectando"] = detectando
            if detectando:
                datos["ultima"] = time.time()
                if not detectando_antes:
                    datos["detecciones"] += 1
            detectando_antes = detectando
        time.sleep(0.01)


atexit.register(emisor.off)
calibrar()
threading.Thread(target=hilo_lectura, daemon=True).start()

app = Flask(__name__)


@app.route("/estado")
def estado():
    with lock:
        ultima = datos["ultima"]
        if datos["detectando"]:
            hace = 0
        else:
            hace = None if ultima is None else round(time.time() - ultima, 1)
        base = datos["base_ms"]
        return jsonify(
            emisor=emisor.is_lit,
            receptor=datos["detectando"],
            t_ms=None if datos["t_ms"] is None else round(datos["t_ms"], 2),
            base_ms=None if base is None else round(base, 2),
            umbral_ms=None if base is None else round(base * FACTOR_UMBRAL, 2),
            detecciones=datos["detecciones"],
            hace=hace,
        )


@app.route("/emisor/<accion>", methods=["POST"])
def controlar(accion):
    if accion == "on":
        emisor.on()
    elif accion == "off":
        emisor.off()
    elif accion == "pulso":
        def _pulso():
            emisor.on()
            time.sleep(DURACION_PULSO_S)
            emisor.off()
        threading.Thread(target=_pulso, daemon=True).start()
    elif accion == "calibrar":
        calibrar()
    elif accion == "reset":
        with lock:
            datos["detecciones"] = 0
            datos["ultima"] = None
    return jsonify(ok=True)


PAGINA = """
<!doctype html>
<html lang="es">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Nika - Prueba IR</title>
<style>
  body { font-family: system-ui, sans-serif; background:#12141a; color:#eee;
         margin:0; padding:20px; display:flex; flex-direction:column; align-items:center; }
  h1 { margin:0 0 16px; font-size:22px; }
  .fila { display:flex; gap:16px; flex-wrap:wrap; justify-content:center; }
  .card { background:#1d212b; border-radius:14px; padding:20px; width:290px; text-align:center; }
  .card h2 { margin:0 0 12px; font-size:16px; color:#9aa3b5; font-weight:600; }
  .luz { width:90px; height:90px; border-radius:50%; margin:0 auto 12px;
         background:#3a3f4d; transition:all .1s; }
  .luz.on  { background:#ff3b3b; box-shadow:0 0 30px #ff3b3b; }
  .luz.det { background:#2ee66b; box-shadow:0 0 30px #2ee66b; }
  .txt { font-size:20px; font-weight:700; margin-bottom:14px; }
  button { border:0; border-radius:10px; padding:10px 16px; margin:4px; font-size:15px;
           cursor:pointer; color:#fff; background:#3b5bdb; }
  button.rojo { background:#c92a2a; }
  button.gris { background:#495057; }
  .info { font-size:14px; color:#9aa3b5; margin-top:6px; }
</style>
</head>
<body>
<h1>Nika - Prueba infrarrojos</h1>
<div class="fila">
  <div class="card">
    <h2>EMISOR (KY-005, BCM24)</h2>
    <div class="luz" id="luzE"></div>
    <div class="txt" id="txtE">--</div>
    <button onclick="enviar('on')">Encender</button>
    <button class="rojo" onclick="enviar('off')">Apagar</button><br>
    <button class="gris" onclick="enviar('pulso')">Pulso 300 ms</button>
  </div>
  <div class="card">
    <h2>RECEPTOR (LED inverso, BCM23)</h2>
    <div class="luz" id="luzR"></div>
    <div class="txt" id="txtR">--</div>
    <div class="info">Tiempo de descarga: <b id="t">--</b> ms</div>
    <div class="info">Sin luz (base): <b id="base">--</b> ms &nbsp;|&nbsp; Umbral: <b id="umbral">--</b> ms</div>
    <div class="info">Detecciones: <b id="n">0</b></div>
    <div class="info">Última detección: <b id="hace">nunca</b></div>
    <button class="gris" onclick="enviar('calibrar')">Calibrar (sin luz)</button>
    <button class="gris" onclick="enviar('reset')">Reiniciar contador</button>
  </div>
</div>
<script>
async function enviar(accion){
  await fetch('/emisor/' + accion, {method:'POST'});
}
function fmt(v){ return v === null ? '--' : v; }
async function actualizar(){
  try{
    const e = await (await fetch('/estado')).json();
    document.getElementById('luzE').className = 'luz' + (e.emisor ? ' on' : '');
    document.getElementById('txtE').textContent = e.emisor ? 'ENCENDIDO' : 'APAGADO';
    document.getElementById('luzR').className = 'luz' + (e.receptor ? ' det' : '');
    document.getElementById('txtR').textContent = e.receptor ? 'DETECTA LUZ' : 'No detecta';
    document.getElementById('t').textContent = fmt(e.t_ms);
    document.getElementById('base').textContent = fmt(e.base_ms);
    document.getElementById('umbral').textContent = fmt(e.umbral_ms);
    document.getElementById('n').textContent = e.detecciones;
    document.getElementById('hace').textContent =
      e.hace === null ? 'nunca' : (e.hace === 0 ? 'ahora' : 'hace ' + e.hace + ' s');
  }catch(err){}
}
setInterval(actualizar, 150);
actualizar();
</script>
</body>
</html>
"""


@app.route("/")
def inicio():
    return render_template_string(PAGINA)


if __name__ == "__main__":
    print(f"Abre en el navegador: http://<IP_de_la_Pi>:{PUERTO_WEB}")
    app.run(host="0.0.0.0", port=PUERTO_WEB, threaded=True)