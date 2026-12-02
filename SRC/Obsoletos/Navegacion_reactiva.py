from flask import Flask, Response
from picamera2 import Picamera2
from libcamera import Transform
from smbus import SMBus
import cv2
import numpy as np
import threading
import time

app = Flask(__name__)

# =====================================================================
#  AJUSTES (los puedes cambiar)
# =====================================================================
DEPURAR = False            # True = muestra solo los pixeles rojos y amarillos
AREA_MINIMA = 300          # ignora manchas de color mas pequenas que esto
FRANJAS = 8                # franjas horizontales para medir el carril
ZONA_INICIO = 0.4          # ignora el 40% de arriba de la imagen
PESO_LEJOS = 0.5           # 0 = mira solo cerca del robot, 1 = solo lejos

# --- Movimiento (milimetros que recorre cada lado en cada paso) ---
PASO_BASE_MM = 60          # avance recto de cada paso (6 cm)
CORR_MAX_MM = 40           # cuanto puede torcer en un solo paso
GANANCIA = 0.35            # mm de correccion por cada pixel de desvio
ZONA_MUERTA_PX = 25        # si el desvio es menor que esto, va recto
PASO_BUSCAR_MM = 25        # giro en el lugar cuando busca el carril
BUSQUEDA_MAX = 12          # giros de busqueda antes de rendirse
TIEMPO_ASENTAR_S = 0.5     # pausa tras cada paso para que la imagen se calme
FRAMES_PARA_ARRANCAR = 15  # frames seguidos viendo el carril para arrancar
MAX_PASOS = 200            # seguridad: maximo de pasos por recorrido

# --- Marcadores (tags) ---
FAMILIAS_ACTIVAS = ["AprilTag 36h11", "ArUco 6x6"]   # deja solo la tuya si lo sabes
FRAMES_CONFIRMAR_TAG = 4   # frames seguidos para creerle a un tag
TAG_MIN_PX = 25            # ignora tags mas pequenos que esto (falsos)
TAG_CERCA_PX = 70          # tag de estacion mas grande que esto = ya llegue
PAUSA_ESTACION_S = 2.0     # pausa al pasar por una estacion que no es la meta
IGNORAR_TAG_S = 8.0        # tras atender una estacion, no la repite en este tiempo

# =====================================================================
#  TABLA DE TAGS: ID -> (nombre, tipo)
# =====================================================================
TAGS = {
    0: ("Estacion de carga 1", "IDENTIFICACION"),
    1: ("Estacion de carga 2", "IDENTIFICACION"),
    2: ("Estacion de descarga 1", "IDENTIFICACION"),
    3: ("Estacion de descarga 2", "IDENTIFICACION"),
    4: ("Estacion de descarga 3", "IDENTIFICACION"),
    5: ("Estacion de descarga 4", "IDENTIFICACION"),
    6: ("Ir a estacion de carga 1", "ORDEN"),
    7: ("Ir a estacion de carga 2", "ORDEN"),
    8: ("Ir a estacion de descarga 1", "ORDEN"),
    9: ("Ir a estacion de descarga 2", "ORDEN"),
    10: ("Ir a estacion de descarga 3", "ORDEN"),
    11: ("Ir a estacion de descarga 4", "ORDEN"),
    12: ("Descarga 1 y 2 a la izquierda", "IDENTIFICACION"),
    13: ("Descarga 3 y 4 a la izquierda", "IDENTIFICACION"),
}
# Cada orden apunta al tag de la estacion donde hay que llegar
ORDEN_A_ESTACION = {6: 0, 7: 1, 8: 2, 9: 3, 10: 4, 11: 5}

# Colores (formato BGR)
C_ROJO = (0, 0, 255)
C_AMARILLO = (0, 255, 255)
C_VERDE = (0, 255, 0)
C_AZUL = (255, 0, 0)
C_NARANJA = (0, 165, 255)
C_BLANCO = (255, 255, 255)

# =====================================================================
#  I2C con la ESP32
# =====================================================================
DIR_ESP32 = 0x08
CMD_STOP = 0
CMD_AVANZAR = 1
CMD_PASO = 2               # [izq_mm, der_mm] (con signo: negativo = reversa)
ST_LIBRE = 0
ST_MOVIENDO = 1
ST_LISTO = 2
ST_TIEMPO = 3
ST_ERROR = 4

bus = SMBus(1)
lock_i2c = threading.Lock()
freno_manual = False       # True tras pulsar PARAR: bloquea cualquier avance


def i16(valor):
    """Convierte un entero (con signo) en 2 bytes para mandar por I2C."""
    v = int(valor) & 0xFFFF
    return [v & 0xFF, v >> 8]


def enviar(cmd, datos=()):
    with lock_i2c:
        if freno_manual and cmd != CMD_STOP:
            return False
        try:
            bus.write_i2c_block_data(DIR_ESP32, cmd, list(datos) or [0, 0])
            return True
        except OSError as e:
            print("Error I2C al enviar:", e)
            return False


def mandar_paso(izq_mm, der_mm):
    return enviar(CMD_PASO, i16(izq_mm) + i16(der_mm))


def parar_esp32():
    return enviar(CMD_STOP)


def leer_estado():
    with lock_i2c:
        try:
            return bus.read_byte(DIR_ESP32)
        except OSError as e:
            print("Error I2C al leer:", e)
            return None


# =====================================================================
#  Camara y vision
# =====================================================================
cam = Picamera2()
cam.configure(cam.create_preview_configuration(
    main={"format": "RGB888", "size": (640, 480)},
    transform=Transform(hflip=1, vflip=1)))
cam.start()

ROJO_1 = (np.array([0, 120, 70]), np.array([10, 255, 255]))
ROJO_2 = (np.array([170, 120, 70]), np.array([180, 255, 255]))
AMARILLO = (np.array([20, 100, 100]), np.array([35, 255, 255]))

kernel = np.ones((5, 5), np.uint8)
fuente = cv2.FONT_HERSHEY_SIMPLEX

_familias = {
    "AprilTag 36h11": cv2.aruco.DICT_APRILTAG_36h11,
    "ArUco 6x6": cv2.aruco.DICT_6X6_250,
}
detectores = {}
for _nombre in FAMILIAS_ACTIVAS:
    detectores[_nombre] = cv2.aruco.ArucoDetector(
        cv2.aruco.getPredefinedDictionary(_familias[_nombre]),
        cv2.aruco.DetectorParameters())


def limpiar(mascara):
    mascara = cv2.morphologyEx(mascara, cv2.MORPH_OPEN, kernel)
    return cv2.morphologyEx(mascara, cv2.MORPH_CLOSE, kernel)


def centro_x(mascara, y1, y2):
    m = cv2.moments(mascara[y1:y2, :], binaryImage=True)
    if m["m00"] < 50:
        return None
    return int(m["m10"] / m["m00"])


def procesar(frame):
    """Dibuja lo que ve y devuelve (frame, info).
    info = {"carril": bool, "error": px, "tags": {id: tamano_px}}"""
    alto, ancho = frame.shape[:2]
    gris = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    rojo = limpiar(cv2.inRange(hsv, *ROJO_1) | cv2.inRange(hsv, *ROJO_2))
    amarillo = limpiar(cv2.inRange(hsv, *AMARILLO))

    if DEPURAR:
        frame = cv2.bitwise_and(frame, frame, mask=cv2.bitwise_or(rojo, amarillo))

    # --- Lineas roja y amarilla ---
    for mascara, color, nombre in ((rojo, C_ROJO, "Linea roja"),
                                   (amarillo, C_AMARILLO, "Linea amarilla")):
        contornos, _ = cv2.findContours(mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in contornos:
            if cv2.contourArea(c) < AREA_MINIMA:
                continue
            cv2.drawContours(frame, [c], -1, color, 3)
            x, y, w, h = cv2.boundingRect(c)
            cv2.putText(frame, nombre, (x, max(y - 8, 20)), fuente, 0.6, color, 2)

    # --- Carril: se mide por franjas ---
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

    info = {"carril": False, "error": 0.0, "tags": {}}
    cv2.line(frame, (ancho // 2, alto - 90), (ancho // 2, alto - 60), C_BLANCO, 2)

    if len(centros) >= 2:
        poligono = np.array(izq + der[::-1], np.int32)
        capa = frame.copy()
        cv2.fillPoly(capa, [poligono], C_VERDE)
        frame = cv2.addWeighted(capa, 0.3, frame, 0.7, 0)
        cv2.polylines(frame, [np.array(centros, np.int32)], False, C_AZUL, 3)
        for punto in centros:
            cv2.circle(frame, punto, 5, C_AZUL, -1)
        cerca = centros[-1][0] - ancho // 2
        lejos = centros[0][0] - ancho // 2
        info["carril"] = True
        info["error"] = (1 - PESO_LEJOS) * cerca + PESO_LEJOS * lejos
        cv2.putText(frame, "Carril: error " + str(int(info["error"])) + " px",
                    (10, 30), fuente, 0.6, C_VERDE, 2)
    else:
        cv2.putText(frame, "Carril NO detectado", (10, 30), fuente, 0.7, C_ROJO, 2)

    # --- Tags (solo los de la tabla) ---
    for det in detectores.values():
        esquinas, ids, _ = det.detectMarkers(gris)
        if ids is None:
            continue
        for esq, id_tag in zip(esquinas, ids.flatten()):
            id_tag = int(id_tag)
            if id_tag not in TAGS:
                continue
            puntos = esq.reshape(4, 2).astype(np.float32)
            tamano = cv2.arcLength(puntos.reshape(-1, 1, 2), True) / 4.0
            if tamano < TAG_MIN_PX:
                continue
            info["tags"][id_tag] = tamano
            color = C_VERDE if TAGS[id_tag][1] == "IDENTIFICACION" else C_NARANJA
            p = puntos.astype(int)
            cv2.polylines(frame, [p.reshape(-1, 1, 2)], True, color, 3)
            cv2.putText(frame, "ID " + str(id_tag), (int(p[0][0]), max(int(p[0][1]) - 10, 20)),
                        fuente, 0.7, color, 2)
    return frame, info


# =====================================================================
#  Memoria del robot y decisiones
# =====================================================================
estado = "ESPERANDO"
meta = None                # id del tag de la estacion a la que debe llegar
lado_estaciones = None     # "izquierda" si vio el tag 12 o 13
frames_ok = 0
fallos_i2c = 0
intentos_busqueda = 0
pasos = 0
t_ref = 0.0
ultima_accion = "-"
ignorar_hasta = {}
contador_tags = {}


def reiniciar_estado():
    global estado, meta, lado_estaciones, frames_ok, fallos_i2c
    global intentos_busqueda, pasos, t_ref, ultima_accion
    estado = "ESPERANDO"
    meta = None
    lado_estaciones = None
    frames_ok = 0
    fallos_i2c = 0
    intentos_busqueda = 0
    pasos = 0
    t_ref = 0.0
    ultima_accion = "-"
    ignorar_hasta.clear()
    contador_tags.clear()


def actualizar_tags(vistos):
    """Solo cree en un tag cuando lo ve varios frames seguidos."""
    for id_tag in list(contador_tags):
        if id_tag not in vistos:
            contador_tags[id_tag] = 0
    for id_tag in vistos:
        contador_tags[id_tag] = contador_tags.get(id_tag, 0) + 1
    return [i for i, c in contador_tags.items() if c >= FRAMES_CONFIRMAR_TAG]


def leer_ordenes(confirmados):
    """Los tags de ORDEN fijan la meta; los 12 y 13 dicen de que lado estan."""
    global meta, lado_estaciones, ultima_accion
    for id_tag in confirmados:
        if id_tag in ORDEN_A_ESTACION:
            nueva = ORDEN_A_ESTACION[id_tag]
            if meta != nueva:
                meta = nueva
                ultima_accion = "orden: " + TAGS[id_tag][0]
                print("Orden recibida:", TAGS[id_tag][0])
        elif id_tag in (12, 13):
            if lado_estaciones != "izquierda":
                lado_estaciones = "izquierda"
                print("Aviso: estaciones a la izquierda")


def decidir(info, confirmados):
    global estado, frames_ok, fallos_i2c, intentos_busqueda, pasos, t_ref, ultima_accion

    if estado.startswith("DETENIDO") or estado.startswith("TERMINADO"):
        return

    ahora = time.time()

    # ---- Esperando a ver el carril para arrancar ----
    if estado == "ESPERANDO":
        leer_ordenes(confirmados)
        frames_ok = frames_ok + 1 if info["carril"] else 0
        if frames_ok >= FRAMES_PARA_ARRANCAR:
            print("Carril estable: empiezo a navegar")
            estado = "DECIDIENDO"
        return

    # ---- Esperando a que la ESP32 termine el paso ----
    if estado == "MOVIENDO":
        if ahora - t_ref < 0.15:
            return
        t_ref = ahora
        st = leer_estado()
        if st is None:
            fallos_i2c += 1
            if fallos_i2c >= 5:
                parar_esp32()
                print("La ESP32 dejo de contestar: freno")
                estado = "DETENIDO: perdi comunicacion con la ESP32"
            return
        fallos_i2c = 0
        if st == ST_LISTO:
            estado = "ASENTANDO"
            t_ref = ahora
        elif st == ST_TIEMPO:
            estado = "DETENIDO: un paso tardo demasiado"
        elif st == ST_ERROR:
            estado = "DETENIDO: la ESP32 rechazo el paso"
        return

    # ---- Pausa para que la imagen se estabilice ----
    if estado == "ASENTANDO":
        if ahora - t_ref >= TIEMPO_ASENTAR_S:
            estado = "DECIDIENDO"
        return

    # ---- Pausa en una estacion por la que solo pasa ----
    if estado == "EN_ESTACION":
        if ahora - t_ref >= PAUSA_ESTACION_S:
            estado = "DECIDIENDO"
        return

    # ---- DECIDIENDO: el robot esta quieto, mira y elige el siguiente paso ----
    if estado == "DECIDIENDO":
        # 1) Ordenes y estaciones
        leer_ordenes(confirmados)
        for id_tag in confirmados:
            if id_tag > 5 or ignorar_hasta.get(id_tag, 0) > ahora:
                continue
            if info["tags"].get(id_tag, 0) < TAG_CERCA_PX:
                continue   # se ve, pero todavia esta lejos
            nombre = TAGS[id_tag][0]
            ignorar_hasta[id_tag] = ahora + IGNORAR_TAG_S
            if meta is not None and id_tag == meta:
                parar_esp32()
                print("Llegue a la meta:", nombre)
                estado = "TERMINADO: llegue a " + nombre
                ultima_accion = "llegada"
                return
            print("Paso por", nombre)
            ultima_accion = "paso por " + nombre
            estado = "EN_ESTACION"
            t_ref = ahora
            return

        # 2) Seguridad: limite de pasos
        if pasos >= MAX_PASOS:
            parar_esp32()
            estado = "DETENIDO: limite de pasos"
            return

        # 3) Seguir el carril o buscarlo
        if info["carril"]:
            intentos_busqueda = 0
            error = info["error"]
            if abs(error) < ZONA_MUERTA_PX:
                corr = 0.0
                ultima_accion = "recto"
            else:
                corr = max(-CORR_MAX_MM, min(CORR_MAX_MM, error * GANANCIA))
                ultima_accion = "corrijo a la derecha" if corr > 0 else "corrijo a la izquierda"
            izq_mm = PASO_BASE_MM + corr
            der_mm = PASO_BASE_MM - corr
        else:
            intentos_busqueda += 1
            if intentos_busqueda > BUSQUEDA_MAX:
                parar_esp32()
                print("No encuentro el carril")
                estado = "DETENIDO: no encuentro el carril"
                return
            # sentido +1 = girar a la izquierda, -1 = a la derecha
            sentido = 1 if lado_estaciones == "izquierda" else -1
            if intentos_busqueda > BUSQUEDA_MAX // 3:
                sentido = -sentido      # ya miro hacia un lado: ahora el otro
            izq_mm = -sentido * PASO_BUSCAR_MM
            der_mm = sentido * PASO_BUSCAR_MM
            ultima_accion = "busco el carril (" + str(intentos_busqueda) + ")"

        if mandar_paso(izq_mm, der_mm):
            pasos += 1
            fallos_i2c = 0
            estado = "MOVIENDO"
            t_ref = ahora
        else:
            fallos_i2c += 1
            if fallos_i2c >= 5 and not freno_manual:
                parar_esp32()
                estado = "DETENIDO: perdi comunicacion con la ESP32"


def dibujar_estado(frame):
    alto, ancho = frame.shape[:2]
    franja = frame[alto - 85:alto, :]
    frame[alto - 85:alto, :] = cv2.addWeighted(franja, 0.4, np.zeros_like(franja), 0.6, 0)
    if meta is not None:
        texto_meta = TAGS[meta][0]
    else:
        texto_meta = "ninguna (sigo el carril)"
    cv2.putText(frame, "Estado: " + estado, (10, alto - 60), fuente, 0.55, C_BLANCO, 2)
    cv2.putText(frame, "Meta: " + texto_meta + "  |  Pasos: " + str(pasos),
                (10, alto - 36), fuente, 0.55, C_BLANCO, 2)
    cv2.putText(frame, "Accion: " + ultima_accion, (10, alto - 12), fuente, 0.55, C_BLANCO, 2)


# =====================================================================
#  Hilo de vision (corre aunque no tengas el navegador abierto)
# =====================================================================
ultimo_jpg = None
lock = threading.Lock()


def bucle_vision():
    global ultimo_jpg, estado
    while True:
        frame = cam.capture_array()
        frame, info = procesar(frame)
        confirmados = actualizar_tags(info["tags"])
        try:
            decidir(info, confirmados)
        except Exception as e:
            print("Error interno en decidir:", e)
            parar_esp32()
            estado = "DETENIDO: error interno"
        dibujar_estado(frame)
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


# =====================================================================
#  Pagina web
# =====================================================================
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
  <h2>Robot reactivo</h2>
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
    global freno_manual
    parar_esp32()
    reiniciar_estado()
    freno_manual = False
    return "Reiniciado: esperando el carril"


@app.route("/parar")
def parar():
    global estado, freno_manual
    freno_manual = True
    parar_esp32()
    estado = "DETENIDO: parada manual"
    return "Robot detenido"


if __name__ == "__main__":
    threading.Thread(target=bucle_vision, daemon=True).start()
    try:
        app.run(host="0.0.0.0", port=8000)
    finally:
        parar_esp32()   # al cerrar con Ctrl + C, manda parar
