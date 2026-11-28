"""Prueba IR independiente para NIKA. Ejecutar con main.py detenido."""
from collections import deque
from threading import Lock
from time import monotonic, sleep

from flask import Flask, jsonify, request
from gpiozero import DigitalInputDevice, LED
from werkzeug.serving import WSGIRequestHandler

FARO_CONTINUO_S = 0.60  # Luz continua necesaria para indicar faro en el panel.

PANEL = """<!doctype html><html lang="es"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>NIKA · IR</title>
<style>
:root{color-scheme:dark;font:17px "Inter",system-ui,sans-serif;color:#eef2ff;background:#101321}
body{max-width:850px;margin:auto;padding:24px}h1{font-size:2.1rem}h2{margin:0 0 14px;font-size:1.15rem}
main{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,275px),1fr));gap:16px}
section{background:#1a2032;border:1px solid #354059;border-radius:14px;padding:20px}
label{display:block;margin-top:12px}select,input,button{font:inherit;padding:10px;border-radius:8px;border:1px solid #626b87}
select,input{display:block;box-sizing:border-box;width:100%;margin-top:5px}button{cursor:pointer;background:#bcb2ff;color:#18122d;margin-top:12px;font-weight:650}
output{font-size:1.35rem;color:#8fe5dc}small{color:#c6cee1}.registro{margin-top:16px}
pre{max-height:16rem;overflow:auto;white-space:pre-wrap;font:14px/1.55 monospace}
</style>
<h1>NIKA · Panel infrarrojo</h1><main>
<section><h2>Emisor · GPIO 24</h2>
<label>Estación<select id="estacion">
<option value="2">Carga 1</option><option value="3">Carga 2</option>
<option value="4" selected>Descarga 1</option><option value="5">Descarga 2</option>
<option value="6">Descarga 3</option><option value="7">Descarga 4</option>
</select></label><form id="form"><label>Pulsos<input id="n" type="number" value="4"
min="1" max="20" required></label><button id="enviar">Enviar pulsos</button></form>
<small>200 ms encendido · 200 ms entre pulsos</small>
<p id="resultado" role="status"></p></section>
<section><h2>Receptor · GPIO 23 (luz = HIGH)</h2><output id="faro">Leyendo…</output>
<p id="nivel"></p><p id="cuenta"></p><p id="historial"></p>
<small>Las lecturas durante el envío pueden ser reflejos del propio emisor.</small></section></main>
<section class="registro"><h2>Actividad por pulso</h2>
<small>Tiempo desde el arranque · Más reciente primero</small><pre id="eventos"></pre></section>
<script>
const el=id=>document.getElementById(id);
el('estacion').onchange=e=>el('n').value=e.target.value;
async function leer(){
  try {
    const r=await fetch('/estado',{cache:'no-store'});
    const s=await r.json();
    el('faro').textContent=s.tx?'Emitiendo · posible reflejo propio':
      (s.faro?'Faro detectado':'Sin faro');
    el('nivel').textContent='GPIO 23: '+s.nivel+' · Cambios de nivel: '+s.cambios;
    el('eventos').textContent=s.eventos.slice().reverse().join('\\n') || 'En espera de actividad';
    el('cuenta').textContent='Pulsos RX en curso: '+s.cuenta;
    el('historial').textContent=s.historial.length?'Ráfagas recibidas: '+s.historial.map(
      n=>n===9?'9 de 9 ✓':n+' pulsos').join(' → '):'Esperando la primera ráfaga';
  } catch {el('faro').textContent='Sin conexión';el('nivel').textContent='';}
  setTimeout(leer,100);
}
el('form').onsubmit=async e=>{
  e.preventDefault();el('enviar').disabled=true;el('resultado').textContent='Enviando…';
  try {
    const r=await fetch('/enviar',{method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify({pulsos:Number(el('n').value)})});
    el('resultado').textContent=await r.text();
  } catch {el('resultado').textContent='Se perdió la conexión durante el envío';}
  finally {el('enviar').disabled=false;}
};leer();
</script></html>"""


def iniciar(rx, tx):
    app = Flask(__name__)
    emitiendo = Lock()
    cambios = 0

    cerrojo_rx = Lock()
    inicio = None
    fin_pulso = 0.0
    cuenta = 0
    historial = deque(maxlen=8)
    eventos = deque(maxlen=80)
    arranque = monotonic()
    solapado = False

    def anotar(texto):
        eventos.append(f"{monotonic() - arranque:7.2f} s   {texto}")

    def cerrar_si_hay_silencio(ahora):
        nonlocal cuenta
        if cuenta and inicio is None and ahora - fin_pulso >= 0.700:
            historial.append(cuenta)
            anotar(f"RX · Ráfaga cerrada: {cuenta} pulsos")
            print(f"GPIO 23 recibió {cuenta} pulsos", flush=True)
            cuenta = 0

    def luz():
        nonlocal cambios, inicio, solapado
        with cerrojo_rx:
            cambios += 1
            ahora = monotonic()
            cerrar_si_hay_silencio(ahora)
            inicio = ahora
            solapado = emitiendo.locked()

    def oscuridad():
        nonlocal cambios, inicio, cuenta, fin_pulso
        with cerrojo_rx:
            cambios += 1
            ahora = monotonic()
            if inicio is not None:
                ancho = ahora - inicio
                if solapado or emitiendo.locked():
                    tipo = "durante TX"
                elif 0.050 <= ancho <= 0.500:
                    cuenta += 1
                    fin_pulso = ahora
                    tipo = f"pulso {cuenta}"
                else:
                    tipo = "fuera de rango"
                anotar(f"RX · {tipo} · {ancho * 1000:.0f} ms")
            inicio = None

    rx.when_activated = luz
    rx.when_deactivated = oscuridad

    @app.get("/")
    def panel():
        return PANEL

    @app.get("/estado")
    def estado():
        duracion = rx.active_time  # Pull-down externo: la luz lleva la entrada a HIGH
        with cerrojo_rx:
            cerrar_si_hay_silencio(monotonic())
            resumen = dict(eventos=list(eventos), cuenta=cuenta, historial=list(historial), cambios=cambios)
        return jsonify(nivel="LOW" if duracion is None else "HIGH",
                       faro=duracion is not None and duracion >= FARO_CONTINUO_S,
                       **resumen, tx=emitiendo.locked())

    @app.post("/enviar")
    def enviar():
        nonlocal solapado, cuenta
        datos = request.get_json(silent=True)
        n = datos.get("pulsos") if isinstance(datos, dict) else None
        if type(n) is not int or not 1 <= n <= 20:
            return "Elige entre 1 y 20 pulsos.", 400
        if not emitiendo.acquire(blocking=False):
            return "Ya hay un envío en curso.", 409
        try:
            with cerrojo_rx:
                cerrar_si_hay_silencio(monotonic())
                if cuenta:
                    anotar(f"RX · Ráfaga interrumpida por envío: {cuenta}")
                    cuenta = 0
                solapado = True
            for i in range(n):
                tx.on()
                sleep(0.2)
                tx.off()
                with cerrojo_rx:
                    anotar(f"TX · Pulso {i + 1} de {n}")
                if i + 1 < n:
                    sleep(0.2)
            return f"{n} pulsos enviados por GPIO 24."
        finally:
            tx.off()
            emitiendo.release()

    class PeticionesPanel(WSGIRequestHandler):
        def log_request(self, code="-", size="-"):
            if self.path != "/estado" or str(code) != "200":
                super().log_request(code, size)

    print("Panel IR listo para iniciar. Desde tu PC abre la dirección de red que aparece abajo.", flush=True)
    app.run(host="0.0.0.0", port=8081, threaded=True, use_reloader=False,
            request_handler=PeticionesPanel)


if __name__ == "__main__":
    with DigitalInputDevice(23, pull_up=None, active_state=True) as receptor, LED(24) as emisor:
        iniciar(receptor, emisor)
