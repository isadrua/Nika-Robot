from flask import Flask, Response
from picamera2 import Picamera2
from libcamera import Transform
from smbus import SMBus
import cv2
import numpy as np
import threading
import time

app = Flask(__name__)

# ---------- AJUSTES ----------
DEPURAR = False
AREA_MINIMA = 300
FRANJAS = 8
ZONA_INICIO = 0.4
DISTANCIA_CM = 100
FRAMES_PARA_ARRANCAR = 15   # frames seguidos con carril antes de avanzar
FRAMES_PARA_PARAR = 10      # frames seguidos sin carril para frenar

ROJO_1 = (np.array([0, 120, 70]), np.array([10, 255, 255]))
ROJO_2 = (np.array([170, 120, 70]), np.array([180, 255, 255]))
AMARILLO = (np.array([20, 100, 100]), np.array([35, 255, 255]))

C_ROJO = (0, 0, 255)
C_AMARILLO = (0, 255, 255)
C_VERDE = (0, 255, 0)
C_AZUL = (255, 0, 0)

# ---------- I2C ----------
DIR_ESP32 = 0x08
CMD_STOP = 0
CMD_AVANZAR = 1
ST_LISTO = 2
ST_TIEMPO = 3
ST_ERROR = 4
bus = SMBus(1)

def enviar(cmd, valor=0):
    try:
        bus.write_i2c_block_data(DIR_ESP32, cmd, [valor & 0xFF, (valor >> 8) & 0xFF])
        return True
    except OSError as e:
        print("Error I2C al enviar:", e)
        return False

def leer_estado():
    try:
        return bus.read_byte(DIR_ESP32)
    except OSError as e:
        print("Error I2C al leer:", e)
        return None

# ---------- Camara ----------
cam = Picamera2()
cam.configure(cam.create_preview_configuration(
    main={"format": "RGB888", "size": (640, 480)},
    transform=Transform(hflip=1, vflip=1)))
cam.start()

kernel = np.ones((5, 5), np.uint8)
fuente = cv2.FONT_HERSHEY_SIMPLEX

def limpiar(mascara):
    mascara = cv2.morphologyEx(mascara, cv2.MORPH_OPEN, kernel)
    return cv2.morphologyEx(mascara, cv2.MORPH_CLOSE, kernel)

def centro_x(mascara, y1, y2):
    m = cv2.moments(mascara[y1:y2, :], binaryImage=True)
    if m["m00"] < 50:
        return None
    return int(m["m10"] / m["m00"])

def procesar(frame):
    """Dibuja la pista sobre el frame. Devuelve (frame, carril_detectado)."""
    alto, ancho = frame.shape[:2]
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    rojo = limpiar(cv2.inRange(hsv, *ROJO_1) | cv2.inRange(hsv, *ROJO_2))
    amarillo = limpiar(cv2.inRange(hsv, *AMARILLO))

    if DEPURAR:
        frame = cv2.bitwise_and(frame, frame, mask=cv2.bitwise_or(rojo, amarillo))

    for mascara, color, nombre in ((rojo, C_ROJO, "Linea roja"),
                                   (amarillo, C_AMARILLO, "Linea amarilla")):
        contornos, _ = cv2.findContours(mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in contornos:
            if cv2.contourArea(c) < AREA_MINIMA:
                continue
            cv2.drawContours(frame, [c], -1, color, 3)
            x, y, w, h = cv2.boundingRect(c)
            cv2.putText(frame, nombre, (x, max(y - 8, 20)), fuente, 0.6, color, 2)

    y_inicio = int(alto * ZONA_INICIO)
    alto_franja = (alto - y_inicio) // FRANJAS
    izq, der, centros = [], [], []
    for i in range(FRANJAS):
        y1 = y_inicio + i * alto_franja
        y2 = y1 + alto_franja
        xr = centro_x(rojo, y1, y2)
        xa = centro_x(amarillo, y1, y2)
        if xr is not None and xa is not None:
            ym = (y1 + y2) // 2
            izq.append((min(xr, xa), ym))
            der.append((max(xr, xa), ym))
            centros.append(((xr + xa) // 2, ym))

    carril_ok = len(centros) >= 2
    if carril_ok:
        poligono = np.array(izq + der[::-1], np.int32)
        capa = frame.copy()
        cv2.fillPoly(capa, [poligono], C_VERDE)
        frame = cv2.addWeighted(capa, 0.3, frame, 0.7, 0)
        cv2.polylines(frame, [np.array(centros, np.int32)], False, C_AZUL, 3)
        for punto in centros:
            cv2.circle(frame, punto, 5, C_AZUL, -1)
        desvio = centros[-1][0] - ancho // 2
        cv2.putText(frame, "Carril detectado (desvio " + str(desvio) + " px)",
                    (10, 30), fuente, 0.6, C_VERDE, 2)
    else:
        cv2.putText(frame, "Carril NO detectado", (10, 30), fuente, 0.7, C_ROJO, 2)
    return frame, carril_ok

# ---------- Decisiones ----------
estado = "ESPERANDO"
frames_ok = 0
frames_perdidos = 0
ultimo_poll = 0

def decidir(carril_ok):
    global estado, frames_ok, frames_perdidos, ultimo_poll

    if estado == "ESPERANDO":
        frames_ok = frames_ok + 1 if carril_ok else 0
        if frames_ok >= FRAMES_PARA_ARRANCAR:
            if enviar(CMD_AVANZAR, DISTANCIA_CM):
                print("Carril estable: avanzando", DISTANCIA_CM, "cm")
                estado = "AVANZANDO"
                frames_perdidos = 0
                ultimo_poll = time.time()

    elif estado == "AVANZANDO":
        frames_perdidos = 0 if carril_ok else frames_perdidos + 1
        if frames_perdidos >= FRAMES_PARA_PARAR:
            enviar(CMD_STOP)
            print("Perdi el carril: freno")
            estado = "DETENIDO: perdi el carril"
        elif time.time() - ultimo_poll > 0.2:
            ultimo_poll = time.time()
            st = leer_estado()
            if st == ST_LISTO:
                print("Listo:", DISTANCIA_CM, "cm completados")
                estado = "TERMINADO"
            elif st == ST_TIEMPO:
                estado = "DETENIDO: tiempo maximo"

            elif st == ST_ERROR:
                estado = "DETENIDO: la ESP32 no pudo avanzar"

# ---------- Hilo de vision ----------
ultimo_jpg = None
lock = threading.Lock()

def bucle_vision():
    global ultimo_jpg
    while True:
        frame = cam.capture_array()
        frame, carril_ok = procesar(frame)
        decidir(carril_ok)
        cv2.putText(frame, "Estado: " + estado, (10, frame.shape[0] - 15),
                    fuente, 0.7, (255, 255, 255), 2)
        ok, buffer = cv2.imencode(".jpg", frame)
        if ok:
            with lock:
                ultimo_jpg = buffer.tobytes()

def generar_frames():
    while True:
        with lock:
            jpg = ultimo_jpg
        if jpg is not None:
            yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n"
        time.sleep(0.05)

PAGINA = """
<!DOCTYPE html>
<html lang="es">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Robot</title>
<style>
  body { background:#111; color:#eee; font-family:sans-serif; text-align:center; margin:0; padding:16px; }
  img { max-width:100%; border-radius:8px; }
  button { font-size:20px; padding:14px 28px; margin:8px; border:none; border-radius:8px; cursor:pointer; color:#fff; }
  #reiniciar { background:#2e7d32; }
  #parar { background:#c62828; }
  #msg { height:24px; }
</style>
</head>
<body>
  <h2>Robot - Vision de pista</h2>
  <img src="/video">
  <div>
    <button id="reiniciar" onclick="enviar('/reiniciar')">Reiniciar</button>
    <button id="parar" onclick="enviar('/parar')">PARAR</button>
  </div>
  <div id="msg"></div>
<script>
  function enviar(ruta) {
    fetch(ruta).then(r => r.text()).then(t => {
      document.getElementById('msg').textContent = t;
    }).catch(() => {
      document.getElementById('msg').textContent = 'Error de conexion';
    });
  }
</script>
</body>
</html>
"""

@app.route("/")
def inicio():
    return PAGINA

@app.route("/video")
def video():
    return Response(generar_frames(),
                    mimetype="multipart/x-mixed-replace; boundary=frame")

@app.route("/reiniciar")
def reiniciar():
    global estado, frames_ok
    enviar(CMD_STOP)
    frames_ok = 0
    estado = "ESPERANDO"
    return "Reiniciado: esperando el carril"

@app.route("/parar")
def parar():
    global estado
    enviar(CMD_STOP)
    estado = "DETENIDO: parada manual"
    return "Robot detenido"


if __name__ == "__main__":
    threading.Thread(target=bucle_vision, daemon=True).start()
    try:
        app.run(host="0.0.0.0", port=8000)
    finally:
        enviar(CMD_STOP)   # al cerrar con Ctrl + C, manda parar