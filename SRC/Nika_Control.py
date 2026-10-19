from flask import Flask, Response, request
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

# --- Navegacion automatica (milimetros de recorrido de rueda por paso) ---
PASO_BASE_MM = 60          # avance recto de cada paso (6 cm)
GANANCIA_LATERAL = 0.3     # mm de desplazamiento lateral por cada pixel de desvio
CORR_MAX_MM = 40           # maximo desplazamiento lateral por paso
GANANCIA_GIRO = 0.0        # 0 = no corrige el rumbo. Subelo (ej 0.1) cuando el giro este verificado
GIRO_MAX_MM = 30           # maximo giro por paso
ZONA_MUERTA_PX = 25        # si el desvio es menor que esto, no corrige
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
CMD_STOP = 0               # freno de los 4 motores a la vez
CMD_AVANZAR = 1
CMD_PASO = 2               # [avance_mm, lateral_mm, giro_mm]  (int16 x3)
CMD_MOVER = 3              # [avance, lateral, giro]  (int8 x3, -100..100)
ST_LIBRE = 0
ST_MOVIENDO = 1
ST_LISTO = 2
ST_TIEMPO = 3
ST_ERROR = 4

bus = SMBus(1)
lock_i2c = threading.Lock()
freno_manual = False       # True tras pulsar PARAR en automatico: bloquea todo avance
modo_manual = False        # True mientras se maneja con las flechas de la web


def i16(valor):
    """Convierte un entero (con signo) en 2 bytes para mandar por I2C."""
    v = int(valor) & 0xFFFF
    return [v & 0xFF, v >> 8]


def enviar(cmd, datos=()):
    """Unico punto por donde salen ordenes a la ESP32 (con sus bloqueos)."""
    with lock_i2c:
        if cmd != CMD_STOP:
            if freno_manual:
                return False
            if cmd == CMD_MOVER and not modo_manual:
                return False
            if cmd in (CMD_PASO, CMD_AVANZAR) and modo_manual:
                return False
        try:
            bus.write_i2c_block_data(DIR_ESP32, cmd, list(datos) or [0, 0])
            return True
        except OSError as e:
            print("Error I2C al enviar:", e)
            return False


def mandar_paso(avance_mm, lateral_mm, giro_mm):
    """Paso automatico. lateral + = derecha, giro + = horario (derecha)."""
    return enviar(CMD_PASO, i16(avance_mm) + i16(lateral_mm) + i16(giro_mm))


def mandar_manual(av, lat, giro):
    """Orden manual continua. Cada valor va de -100 a 100."""
    return enviar(CMD_MOVER, [av & 0xFF, lat & 0xFF, giro & 0xFF])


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
    info = {"carril": bool, "error": px, "rumbo": px, "tags": {id: tamano_px}}
      error > 0  -> el carril esta a la derecha del centro (cerca del robot)
      rumbo > 0  -> el carril se aleja hacia la derecha (lejos menos cerca)"""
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

    info = {"carril": False, "error": 0.0, "rumbo": 0.0, "tags": {}}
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
        info["error"] = float(cerca)
        info["rumbo"] = float(lejos - cerca)
        cv2.putText(frame, "Carril: error " + str(int(cerca)) + " px",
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
#  Memoria del robot y decisiones (modo automatico)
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


def limitar(valor, maximo):
    return max(-maximo, min(maximo, valor))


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

    # En manual manda la persona; tras PARAR o al terminar, no se hace nada
    if estado == "MANUAL":
        return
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
            rumbo = info["rumbo"]
            avance = PASO_BASE_MM
            lateral = 0.0
            giro = 0.0
            if abs(error) >= ZONA_MUERTA_PX:
                lateral = limitar(error * GANANCIA_LATERAL, CORR_MAX_MM)
            if GANANCIA_GIRO > 0 and abs(rumbo) >= ZONA_MUERTA_PX:
                giro = limitar(rumbo * GANANCIA_GIRO, GIRO_MAX_MM)
            if lateral == 0 and giro == 0:
                ultima_accion = "recto"
            else:
                ultima_accion = "corrijo " + ("a la derecha" if lateral > 0 else "a la izquierda" if lateral < 0 else "el rumbo")
        else:
            intentos_busqueda += 1
            if intentos_busqueda > BUSQUEDA_MAX:
                parar_esp32()
                print("No encuentro el carril")
                estado = "DETENIDO: no encuentro el carril"
                return
            # giro en el lugar: +1 = hacia la derecha, -1 = hacia la izquierda
            sentido = -1 if lado_estaciones == "izquierda" else 1
            if intentos_busqueda > BUSQUEDA_MAX // 3:
                sentido = -sentido      # ya miro hacia un lado: ahora el otro
            avance = 0.0
            lateral = 0.0
            giro = sentido * PASO_BUSCAR_MM
            ultima_accion = "busco el carril (" + str(intentos_busqueda) + ")"

        if mandar_paso(avance, lateral, giro):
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
<title>Nika</title>
<style>
  body { background:#111; color:#eee; font-family:sans-serif; text-align:center; margin:0; padding:16px; }
  img { max-width:100%; border-radius:8px; }
  button { font-size:20px; border:none; border-radius:10px; cursor:pointer; color:#fff;
           touch-action:none; user-select:none; -webkit-user-select:none; }
  .modo { padding:12px 24px; margin:6px; background:#37474f; }
  .modo.activo { background:#1565c0; }
  #panel { margin-top:10px; }
  #panel.off { opacity:0.35; pointer-events:none; }
  .dpad { display:grid; grid-template-columns:repeat(3, 84px); grid-template-rows:repeat(3, 84px);
          gap:8px; justify-content:center; margin:12px auto; }
  .dpad button { background:#455a64; font-size:30px; }
  .dpad button.on { background:#2e7d32; }
  .dpad .arriba { grid-column:2; grid-row:1; }
  .dpad .izq { grid-column:1; grid-row:2; }
  .dpad .centro { grid-column:2; grid-row:2; background:#c62828; font-size:17px; font-weight:bold; }
  .dpad .der { grid-column:3; grid-row:2; }
  .dpad .abajo { grid-column:2; grid-row:3; }
  .lat { max-width:420px; margin:14px auto; }
  .lat input { width:100%; height:36px; }
  #parar { background:#c62828; padding:14px 28px; margin:8px; }
  #msg { height:24px; }
  small { color:#aaa; }
</style>
</head>
<body>
  <h2>Nika</h2>
  <img src="/video">
  <div>
    <button class="modo activo" id="bAuto" onclick="modo('auto')">Automatico</button>
    <button class="modo" id="bMan" onclick="modo('manual')">Manual</button>
  </div>

  <div id="panel" class="off">
    <div class="dpad">
      <button class="arriba" data-eje="av" data-val="100">&#9650;</button>
      <button class="izq" data-eje="giro" data-val="-100">&#9664;</button>
      <button class="centro" id="freno">FRENO</button>
      <button class="der" data-eje="giro" data-val="100">&#9654;</button>
      <button class="abajo" data-eje="av" data-val="-100">&#9660;</button>
    </div>
    <div class="lat">
      <div>Movimiento horizontal: <b id="latv">0</b></div>
      <input type="range" id="lat" min="-100" max="100" step="5" value="0">
      <small>Al soltar vuelve al centro y frena</small>
    </div>
    <small>Teclado: flechas = avanzar / girar, A y D = horizontal, espacio = freno</small>
  </div>

  <div id="auto">
    <button id="parar" onclick="parar()">PARAR</button>
    <button class="modo" onclick="modo('auto')">Reiniciar</button>
  </div>
  <div id="msg"></div>

<script>
  let manual = false;
  const est = {av: 0, lat: 0, giro: 0};
  let ultimo = "0,0,0";
  const msg = t => { document.getElementById('msg').textContent = t; };
  const sl = document.getElementById('lat');

  function pedir(ruta) {
    return fetch(ruta).then(r => r.text()).catch(() => 'Error de conexion');
  }

  function modo(m) {
    manual = (m === 'manual');
    soltarTodo(false);
    document.getElementById('panel').classList.toggle('off', !manual);
    document.getElementById('bMan').classList.toggle('activo', manual);
    document.getElementById('bAuto').classList.toggle('activo', !manual);
    document.getElementById('auto').style.display = manual ? 'none' : 'block';
    pedir(manual ? '/manual' : '/reiniciar').then(msg);
  }

  function parar() { pedir('/parar').then(msg); }

  function enviar() {
    if (!manual) return;
    const k = est.av + "," + est.lat + "," + est.giro;
    if (k !== "0,0,0" || ultimo !== "0,0,0") {
      pedir('/mover?av=' + est.av + '&lat=' + est.lat + '&giro=' + est.giro)
        .then(t => { if (t !== 'ok') msg(t); });
    }
    ultimo = k;
  }
  setInterval(enviar, 150);

  function soltarTodo(avisar) {
    est.av = 0; est.lat = 0; est.giro = 0;
    sl.value = 0; document.getElementById('latv').textContent = 0;
    document.querySelectorAll('[data-eje]').forEach(b => b.classList.remove('on'));
    if (avisar) enviar();
  }

  // Flechas de la pantalla: mientras las mantienes, se mueve
  document.querySelectorAll('[data-eje]').forEach(b => {
    const eje = b.dataset.eje, val = parseInt(b.dataset.val);
    const soltar = () => { if (est[eje] === val) { est[eje] = 0; b.classList.remove('on'); enviar(); } };
    b.addEventListener('pointerdown', e => { e.preventDefault(); est[eje] = val; b.classList.add('on'); enviar(); });
    ['pointerup', 'pointerleave', 'pointercancel'].forEach(ev => b.addEventListener(ev, soltar));
  });

  // Freno
  document.getElementById('freno').addEventListener('pointerdown', e => {
    e.preventDefault(); soltarTodo(false); ultimo = "0,0,0"; parar();
  });

  // Deslizador horizontal: al soltarlo vuelve a 0
  sl.addEventListener('input', () => {
    est.lat = parseInt(sl.value);
    document.getElementById('latv').textContent = sl.value;
    enviar();
  });
  const soltarSlider = () => { sl.value = 0; est.lat = 0; document.getElementById('latv').textContent = 0; enviar(); };
  ['pointerup', 'pointercancel', 'touchend', 'mouseup'].forEach(ev => sl.addEventListener(ev, soltarSlider));

  // Teclado
  const teclas = { ArrowUp: ['av', 100], ArrowDown: ['av', -100], ArrowLeft: ['giro', -100],
                   ArrowRight: ['giro', 100], a: ['lat', -100], d: ['lat', 100] };
  document.addEventListener('keydown', e => {
    if (!manual || e.repeat) return;
    if (e.key === ' ') { e.preventDefault(); soltarTodo(false); ultimo = "0,0,0"; parar(); return; }
    const t = teclas[e.key.length === 1 ? e.key.toLowerCase() : e.key];
    if (t) { e.preventDefault(); est[t[0]] = t[1]; if (t[0] === 'lat') sl.value = t[1]; enviar(); }
  });
  document.addEventListener('keyup', e => {
    const t = teclas[e.key.length === 1 ? e.key.toLowerCase() : e.key];
    if (t) { est[t[0]] = 0; if (t[0] === 'lat') sl.value = 0; enviar(); }
  });
  window.addEventListener('blur', () => soltarTodo(true));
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
    """Vuelve al modo automatico desde cero."""
    global freno_manual, modo_manual
    parar_esp32()
    modo_manual = False
    reiniciar_estado()
    freno_manual = False
    return "Automatico: esperando el carril"


@app.route("/manual")
def activar_manual():
    """Pasa a manejo manual. Frena primero y bloquea la navegacion automatica."""
    global freno_manual, modo_manual, estado
    modo_manual = True            # desde ahora enviar() rechaza los pasos automaticos
    parar_esp32()
    freno_manual = False
    estado = "MANUAL"
    return "Modo manual activado"


@app.route("/mover")
def mover():
    """Orden manual continua: av, lat y giro de -100 a 100."""
    def valor(nombre):
        try:
            return int(max(-100, min(100, float(request.args.get(nombre, 0)))))
        except ValueError:
            return 0
    if not modo_manual:
        return "Primero activa el modo manual"
    ok = mandar_manual(valor("av"), valor("lat"), valor("giro"))
    return "ok" if ok else "La ESP32 no contesta"


@app.route("/parar")
def parar():
    """Freno de los 4 motores. En manual solo frena; en automatico ademas bloquea."""
    global estado, freno_manual
    if modo_manual:
        parar_esp32()
        return "Freno aplicado"
    freno_manual = True
    parar_esp32()
    estado = "DETENIDO: boton PARAR"
    return "Robot detenido"


if __name__ == "__main__":
    threading.Thread(target=bucle_vision, daemon=True).start()
    try:
        app.run(host="0.0.0.0", port=8000)
    finally:
        parar_esp32()   # al cerrar con Ctrl + C, frena los 4 motores