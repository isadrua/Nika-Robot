from flask import Flask, Response, request, jsonify
from picamera2 import Picamera2
from libcamera import Transform
import cv2
import numpy as np
import threading
import time
import os
import fcntl
import struct

app = Flask(__name__)

# =====================================================================
#  AJUSTES (los puedes cambiar)
# =====================================================================
# --- Vision del carril ---
DEPURAR = False            # True = muestra solo los pixeles rojos y amarillos
AREA_MINIMA = 300          # ignora manchas de color mas pequenas que esto
FRANJAS = 8                # franjas horizontales para medir el carril
ZONA_INICIO = 0.4          # ignora el 40% de arriba de la imagen

# --- Navegacion automatica CONTINUA (porcentajes de la velocidad calibrada) ---
VELOCIDAD_AUTO = 70        # velocidad de avance (0-100)
GANANCIA_LATERAL = 0.5     # % de desplazamiento lateral por cada pixel de desvio
LATERAL_MAX = 40           # maximo desplazamiento lateral (%)
GANANCIA_GIRO = 0.0        # 0 = no corrige el rumbo. Subelo (ej 0.1) cuando el giro este verificado
GIRO_MAX = 30              # maximo giro (%)
ZONA_MUERTA_PX = 20        # si el desvio es menor que esto, no corrige
SUAVIZADO = 0.4            # 0 a 1: que tan rapido sigue los cambios (menor = mas suave)
PERIODO_CMD_S = 0.08       # cada cuanto se manda una orden continua a la ESP32
FRAMES_PERDIDO = 6         # frames sin carril antes de frenar y buscar
VELOCIDAD_BUSQUEDA = 40    # velocidad del giro cuando busca el carril
BUSQUEDA_FASE1_S = 2.0     # segundos girando hacia el primer lado
BUSQUEDA_MAX_S = 6.0       # segundos de busqueda antes de rendirse
FRAMES_PARA_ARRANCAR = 15  # frames seguidos viendo el carril para arrancar
MAX_NAVEGACION_S = 600     # seguridad: maximo de segundos por recorrido

# --- Obstaculos (recuadro delante del robot: x1, x2, y1, y2 como fraccion de la imagen) ---
OBST_ROI = (0.25, 0.75, 0.50, 0.80)
OBST_UMBRAL = 40           # diferencia de color (Lab) para decir "esto no es suelo"
OBST_FRACCION = 0.15       # fraccion del recuadro distinta del suelo para decir "hay obstaculo"
OBST_FRAMES = 3            # frames seguidos para confirmar un obstaculo
OBST_LIBRE_FRAMES = 8      # frames seguidos sin obstaculo para darlo por retirado
ESPERA_LIBRE_S = 1.0       # segundos extra con el camino libre antes de reanudar

# --- Marcadores (tags) ---
FAMILIAS_ACTIVAS = ["AprilTag 36h11", "ArUco 6x6"]   # deja solo la tuya si lo sabes
FRAMES_CONFIRMAR_TAG = 4   # frames seguidos para creerle a un tag
TAG_MIN_PX = 25            # ignora tags mas pequenos que esto (falsos)
TAG_CERCA_PX = 70          # tag de estacion mas grande que esto = ya llegue
PAUSA_ESTACION_S = 2.0     # pausa al pasar por una estacion que no es la meta
IGNORAR_TAG_S = 8.0        # tras atender una estacion, no la repite en este tiempo

# --- Comunicacion ---
TELEMETRIA_S = 0.2         # cada cuanto se leen los encoders
FALLOS_COMUNICACION = 5    # lecturas fallidas seguidas para dar por perdida a la ESP32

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
C_GRIS = (170, 170, 170)

# =====================================================================
#  I2C con la ESP32 (lectura y escritura "crudas", sin registro)
# =====================================================================
DIR_ESP32 = 0x08
CMD_STOP = 0               # freno de los 4 motores a la vez
CMD_MOVER = 3              # [avance, lateral, giro]  (int8 x3, -100..100)
CMD_RESET_ENC = 4          # pone en 0 los contadores de encoder
TAM_TELEMETRIA = 25        # 1 estado + 4 pulsos (int32) + 4 pulsos/cm x100 (uint16)


class BusI2C:
    def __init__(self, numero, direccion):
        self.fd = os.open("/dev/i2c-%d" % numero, os.O_RDWR)
        fcntl.ioctl(self.fd, 0x0703, direccion)   # I2C_SLAVE

    def escribir(self, datos):
        os.write(self.fd, bytes(datos))

    def leer(self, cuantos):
        return os.read(self.fd, cuantos)


bus = BusI2C(1, DIR_ESP32)
lock_i2c = threading.Lock()
freno_manual = False       # True tras pulsar PARAR en automatico: bloquea todo avance
modo_manual = False        # True mientras se maneja con las flechas de la web


def enviar(cmd, datos=(), origen="sistema"):
    """Unico punto por donde salen ordenes a la ESP32 (con sus bloqueos).
    El freno y el reinicio de encoders siempre pasan; el movimiento no."""
    with lock_i2c:
        if cmd == CMD_MOVER:
            if freno_manual:
                return False
            if origen == "manual" and not modo_manual:
                return False
            if origen == "auto" and modo_manual:
                return False
        try:
            bus.escribir([cmd] + list(datos) if datos else [cmd, 0])
            return True
        except OSError as e:
            avisar_error("enviar", e)
            return False


def mandar_movimiento(av, lat, giro, origen):
    """Orden continua. av, lat y giro van de -100 a 100.
    lat + = derecha, giro + = horario (derecha)."""
    return enviar(CMD_MOVER, [av & 0xFF, lat & 0xFF, giro & 0xFF], origen)


def parar_esp32():
    return enviar(CMD_STOP)


_ultimo_aviso = 0.0


def avisar_error(que, e):
    """Imprime los errores de I2C, como maximo uno cada 2 segundos."""
    global _ultimo_aviso
    if time.time() - _ultimo_aviso > 2:
        _ultimo_aviso = time.time()
        print("Error I2C al", que + ":", e)


# ---------- Telemetria (encoders) ----------
tele = {"ok": False, "fallos": 0, "estado": 0, "t": 0.0,
        "pulsos": [0, 0, 0, 0], "cm": [None] * 4, "vel": [0.0] * 4}


def leer_telemetria():
    """Lee el paquete de la ESP32 y actualiza los encoders. Devuelve True si hubo respuesta."""
    with lock_i2c:
        try:
            datos = bus.leer(TAM_TELEMETRIA)
            error = None
        except OSError as e:
            datos, error = None, e
    ahora = time.time()
    if datos is None or len(datos) < TAM_TELEMETRIA:
        tele["fallos"] += 1
        tele["ok"] = False
        if error is not None:
            avisar_error("leer", error)
        return False

    est, p0, p1, p2, p3, k0, k1, k2, k3 = struct.unpack("<B4i4H", datos[:TAM_TELEMETRIA])
    pulsos = [p0, p1, p2, p3]
    cm = [(p / (k / 100.0)) if k > 0 else None for p, k in zip(pulsos, (k0, k1, k2, k3))]
    dt = ahora - tele["t"] if tele["t"] else 0.0
    vel = [0.0] * 4
    if dt > 0:
        for i in range(4):
            if cm[i] is not None and tele["cm"][i] is not None:
                vel[i] = max(0.0, cm[i] - tele["cm"][i]) / dt
    tele.update({"ok": True, "fallos": 0, "estado": est, "t": ahora,
                 "pulsos": pulsos, "cm": cm, "vel": vel})
    return True


def bucle_telemetria():
    while True:
        leer_telemetria()
        time.sleep(TELEMETRIA_S)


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

# ---------- Obstaculos: memoria del suelo ----------
ref_suelo = None           # color tipico del suelo (Lab), se aprende con el camino libre
pedir_calibracion = False  # True = en el proximo frame se aprende el suelo
obstaculo = False          # True cuando hay un obstaculo confirmado
obst_frac = 0.0
obst_cnt = 0
libre_cnt = 0


def limpiar(mascara):
    mascara = cv2.morphologyEx(mascara, cv2.MORPH_OPEN, kernel)
    return cv2.morphologyEx(mascara, cv2.MORPH_CLOSE, kernel)


def centro_x(mascara, y1, y2):
    m = cv2.moments(mascara[y1:y2, :], binaryImage=True)
    if m["m00"] < 50:
        return None
    return int(m["m10"] / m["m00"])


def procesar(frame, calibrar_suelo=False):
    """Dibuja lo que ve y devuelve (frame, info).
    info = {"carril": bool, "error": px, "rumbo": px, "tags": {id: tamano_px},
            "obst_frac": 0-1, "obst_eval": bool}
      error > 0  -> el carril esta a la derecha del centro (cerca del robot)
      rumbo > 0  -> el carril se aleja hacia la derecha (lejos menos cerca)"""
    global ref_suelo
    alto, ancho = frame.shape[:2]
    ox1, ox2 = int(OBST_ROI[0] * ancho), int(OBST_ROI[1] * ancho)
    oy1, oy2 = int(OBST_ROI[2] * alto), int(OBST_ROI[3] * alto)
    lab_roi = cv2.cvtColor(frame[oy1:oy2, ox1:ox2], cv2.COLOR_BGR2LAB).astype(np.float32)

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

    info = {"carril": False, "error": 0.0, "rumbo": 0.0, "tags": {},
            "obst_frac": 0.0, "obst_eval": False}
    cv2.line(frame, (ancho // 2, alto - 40), (ancho // 2, alto - 10), C_BLANCO, 2)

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
        cv2.putText(frame, "Carril: desvio " + str(int(cerca)) + " px",
                    (10, 30), fuente, 0.6, C_VERDE, 2)
    else:
        cv2.putText(frame, "Carril NO detectado", (10, 30), fuente, 0.7, C_ROJO, 2)

    # --- Tags (solo los de la tabla) ---
    excluir = cv2.dilate(cv2.bitwise_or(rojo, amarillo), kernel, iterations=2)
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
            p = puntos.astype(np.int32)
            cv2.fillPoly(excluir, [p.reshape(-1, 1, 2)], 255)
            cv2.polylines(frame, [p.reshape(-1, 1, 2)], True, color, 3)
            cv2.putText(frame, "ID " + str(id_tag), (int(p[0][0]), max(int(p[0][1]) - 10, 20)),
                        fuente, 0.7, color, 2)

    # --- Obstaculos: que tanto del recuadro NO se parece al suelo ---
    valido = excluir[oy1:oy2, ox1:ox2] == 0
    n_valido = int(np.count_nonzero(valido))
    if calibrar_suelo and n_valido > 300:
        ref_suelo = np.median(lab_roi[valido], axis=0).astype(np.float32)
    if ref_suelo is not None and n_valido > 300:
        diferencia = np.linalg.norm(lab_roi - ref_suelo, axis=2)
        malo = ((diferencia > OBST_UMBRAL) & valido).astype(np.uint8) * 255
        malo = cv2.morphologyEx(malo, cv2.MORPH_OPEN, kernel)
        info["obst_frac"] = float(np.count_nonzero(malo)) / n_valido
        info["obst_eval"] = True

    if ref_suelo is None:
        color_roi, texto_roi = C_GRIS, "Suelo sin calibrar"
    elif obstaculo:
        color_roi, texto_roi = C_ROJO, "OBSTACULO " + str(int(info["obst_frac"] * 100)) + "%"
    else:
        color_roi, texto_roi = C_VERDE, "libre " + str(int(info["obst_frac"] * 100)) + "%"
    cv2.rectangle(frame, (ox1, oy1), (ox2, oy2), color_roi, 2)
    cv2.putText(frame, texto_roi, (ox1 + 6, oy1 + 22), fuente, 0.6, color_roi, 2)
    return frame, info


def actualizar_obstaculo(info):
    """Confirma un obstaculo solo si se ve varios frames seguidos (y lo da por
    retirado cuando el camino queda libre varios frames seguidos)."""
    global obstaculo, obst_frac, obst_cnt, libre_cnt
    obst_frac = info["obst_frac"]
    if not info["obst_eval"]:
        obst_cnt = 0
        libre_cnt = 0
        obstaculo = False
        return
    if info["obst_frac"] >= OBST_FRACCION:
        obst_cnt += 1
        libre_cnt = 0
        if obst_cnt >= OBST_FRAMES:
            obstaculo = True
    else:
        libre_cnt += 1
        obst_cnt = 0
        if libre_cnt >= OBST_LIBRE_FRAMES:
            obstaculo = False


# =====================================================================
#  Memoria del robot y decisiones (modo automatico, movimiento continuo)
# =====================================================================
estado = "ESPERANDO"
meta = None                # id del tag de la estacion a la que debe llegar
lado_estaciones = None     # "izquierda" si vio el tag 12 o 13
frames_ok = 0
perdido_frames = 0
t_ref = 0.0
t_inicio_nav = 0.0
t_busqueda = 0.0
t_libre = None
t_ult_envio = 0.0
estado_previo = "NAVEGANDO"
ultima_accion = "-"
ultimo_cmd = (0, 0, 0)
lat_f = 0.0
giro_f = 0.0
ignorar_hasta = {}
contador_tags = {}
ultimo_info = {"carril": False, "error": 0.0}


def reiniciar_estado():
    global estado, meta, lado_estaciones, frames_ok, perdido_frames, t_ref
    global t_libre, ultima_accion, ultimo_cmd, lat_f, giro_f, ref_suelo
    global obstaculo, obst_cnt, libre_cnt
    estado = "ESPERANDO"
    meta = None
    lado_estaciones = None
    frames_ok = 0
    perdido_frames = 0
    t_ref = 0.0
    t_libre = None
    ultima_accion = "-"
    ultimo_cmd = (0, 0, 0)
    lat_f = 0.0
    giro_f = 0.0
    ref_suelo = None           # se vuelve a aprender el suelo en cada recorrido
    obstaculo = False
    obst_cnt = 0
    libre_cnt = 0
    ignorar_hasta.clear()
    contador_tags.clear()


def limitar(valor, maximo):
    return max(-maximo, min(maximo, valor))


def frenar():
    """Frena los 4 motores a la vez."""
    global ultimo_cmd
    ultimo_cmd = (0, 0, 0)
    return parar_esp32()


def enviar_continuo(av, lat, giro, ahora):
    """Manda la orden continua como mucho cada PERIODO_CMD_S (es tambien el
    'latido' que mantiene vivo al robot: si dejan de llegar, la ESP32 frena)."""
    global t_ult_envio, ultimo_cmd
    ultimo_cmd = (av, lat, giro)
    if ahora - t_ult_envio >= PERIODO_CMD_S:
        t_ult_envio = ahora
        mandar_movimiento(av, lat, giro, "auto")


def calcular_mando(info):
    """Del desvio del carril saca (avance, lateral, giro) en porcentaje.
    Se suaviza y se limita para que ninguna rueda invierta su giro mientras
    avanza (cada inversion es un pico de corriente)."""
    global lat_f, giro_f
    error = info["error"]
    rumbo = info["rumbo"]
    lat = 0.0 if abs(error) < ZONA_MUERTA_PX else error * GANANCIA_LATERAL
    giro = 0.0
    if GANANCIA_GIRO > 0 and abs(rumbo) >= ZONA_MUERTA_PX:
        giro = rumbo * GANANCIA_GIRO
    lat = limitar(lat, LATERAL_MAX)
    giro = limitar(giro, GIRO_MAX)
    lat_f = (1 - SUAVIZADO) * lat_f + SUAVIZADO * lat
    giro_f = (1 - SUAVIZADO) * giro_f + SUAVIZADO * giro
    tope = max(0, VELOCIDAD_AUTO - 5)
    suma = abs(lat_f) + abs(giro_f)
    if suma > tope and suma > 0:
        k = tope / suma
        lat_f *= k
        giro_f *= k
    return VELOCIDAD_AUTO, int(round(lat_f)), int(round(giro_f))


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


def revisar_estaciones(info, confirmados, ahora):
    """Devuelve True si cambio de estado (llego a la meta o paso por una estacion)."""
    global estado, t_ref, ultima_accion
    for id_tag in confirmados:
        if id_tag > 5 or ignorar_hasta.get(id_tag, 0) > ahora:
            continue
        if info["tags"].get(id_tag, 0) < TAG_CERCA_PX:
            continue   # se ve, pero todavia esta lejos
        nombre = TAGS[id_tag][0]
        ignorar_hasta[id_tag] = ahora + IGNORAR_TAG_S
        frenar()
        if meta is not None and id_tag == meta:
            print("Llegue a la meta:", nombre)
            estado = "TERMINADO: llegue a " + nombre
            ultima_accion = "llegada"
        else:
            print("Paso por", nombre)
            estado = "EN_ESTACION"
            ultima_accion = "paso por " + nombre
            t_ref = ahora
        return True
    return False


def hay_obstaculo_ahora(ahora):
    """Si hay obstaculo: frena y pasa al estado OBSTACULO. Devuelve True si frenó."""
    global estado, estado_previo, t_libre, ultima_accion
    if not obstaculo:
        return False
    frenar()
    estado_previo = estado
    estado = "OBSTACULO"
    t_libre = None
    ultima_accion = "obstaculo: me detengo y espero"
    print("Obstaculo detectado: me detengo")
    return True


def decidir(info, confirmados):
    global estado, frames_ok, perdido_frames, t_ref, t_inicio_nav, t_busqueda, t_libre
    global ultima_accion, lat_f, giro_f, pedir_calibracion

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
            if ref_suelo is None:
                pedir_calibracion = True    # aprende el suelo con el camino libre
            t_inicio_nav = ahora
            perdido_frames = 0
            lat_f = 0.0
            giro_f = 0.0
            estado = "NAVEGANDO"
            ultima_accion = "arranco"
            print("Carril estable: empiezo a navegar")
        return

    # ---- Seguridad comun a todo el recorrido ----
    if tele["fallos"] >= FALLOS_COMUNICACION:
        frenar()
        print("La ESP32 dejo de contestar: freno")
        estado = "DETENIDO: perdi comunicacion con la ESP32"
        return
    if ahora - t_inicio_nav > MAX_NAVEGACION_S:
        frenar()
        estado = "DETENIDO: tiempo maximo de recorrido"
        return

    # ---- Obstaculo: parado hasta que el camino quede libre ----
    if estado == "OBSTACULO":
        if obstaculo:
            t_libre = None
        elif t_libre is None:
            t_libre = ahora
        elif ahora - t_libre >= ESPERA_LIBRE_S:
            estado = estado_previo
            perdido_frames = 0
            lat_f = 0.0
            giro_f = 0.0
            t_busqueda = ahora
            ultima_accion = "obstaculo retirado: sigo"
            print("Obstaculo retirado: reanudo")
        return

    # ---- Pausa en una estacion por la que solo pasa ----
    if estado == "EN_ESTACION":
        if ahora - t_ref >= PAUSA_ESTACION_S:
            estado = "NAVEGANDO"
            perdido_frames = 0
            lat_f = 0.0
            giro_f = 0.0
        return

    # ---- Buscando el carril: gira en el lugar ----
    if estado == "BUSCANDO":
        if hay_obstaculo_ahora(ahora):
            return
        if info["carril"]:
            frenar()
            perdido_frames = 0
            lat_f = 0.0
            giro_f = 0.0
            estado = "NAVEGANDO"
            ultima_accion = "encontre el carril"
            return
        dt = ahora - t_busqueda
        if dt > BUSQUEDA_MAX_S:
            frenar()
            print("No encuentro el carril")
            estado = "DETENIDO: no encuentro el carril"
            return
        # +1 = girar a la derecha, -1 = a la izquierda
        sentido = -1 if lado_estaciones == "izquierda" else 1
        if dt > BUSQUEDA_FASE1_S:
            sentido = -sentido      # ya miro hacia un lado: ahora el otro
        enviar_continuo(0, 0, sentido * VELOCIDAD_BUSQUEDA, ahora)
        ultima_accion = "busco el carril (" + ("derecha" if sentido > 0 else "izquierda") + ")"
        return

    # ---- Navegando: avanza sin parar y corrige sobre la marcha ----
    if estado == "NAVEGANDO":
        leer_ordenes(confirmados)
        if hay_obstaculo_ahora(ahora):
            return
        if revisar_estaciones(info, confirmados, ahora):
            return
        if info["carril"]:
            perdido_frames = 0
            av, lat, giro = calcular_mando(info)
            enviar_continuo(av, lat, giro, ahora)
            if lat == 0 and giro == 0:
                ultima_accion = "recto"
            elif lat > 0:
                ultima_accion = "me desplazo a la derecha"
            elif lat < 0:
                ultima_accion = "me desplazo a la izquierda"
            else:
                ultima_accion = "corrijo el rumbo"
        else:
            perdido_frames += 1
            if perdido_frames > FRAMES_PERDIDO:
                frenar()
                estado = "BUSCANDO"
                t_busqueda = ahora
                ultima_accion = "perdi el carril: busco"
            else:
                enviar_continuo(*ultimo_cmd, ahora)   # sigue igual un instante
        return


# =====================================================================
#  Hilo de vision (corre aunque no tengas el navegador abierto)
# =====================================================================
ultimo_jpg = None
lock = threading.Lock()


def bucle_vision():
    global ultimo_jpg, estado, pedir_calibracion, ultimo_info
    while True:
        frame = cam.capture_array()
        calibrar = pedir_calibracion
        pedir_calibracion = False
        frame, info = procesar(frame, calibrar)
        actualizar_obstaculo(info)
        confirmados = actualizar_tags(info["tags"])
        ultimo_info = info
        try:
            decidir(info, confirmados)
        except Exception as e:
            print("Error interno en decidir:", e)
            parar_esp32()
            estado = "DETENIDO: error interno"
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
#  Pagina web (se adapta al tamano de la ventana, sin barras de desplazamiento)
# =====================================================================
PAGINA = """
<!DOCTYPE html>
<html lang="es">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">
<title>Nika</title>
<style>
  :root {
    --bg:#0e1116; --card:#171b22; --linea:#262c36; --txt:#e6e9ef; --suave:#8b95a5;
    --azul:#2f6fed; --verde:#2e9d57; --rojo:#d64545; --naranja:#d98a1c; --violeta:#7c5cd6;
    --b: 56px;
  }
  * { box-sizing:border-box; }
  html, body { height:100%; margin:0; overflow:hidden; background:var(--bg); color:var(--txt);
               font-family:system-ui, -apple-system, "Segoe UI", Roboto, sans-serif; font-size:14px; }
  .app { height:100vh; height:100dvh; padding:10px; gap:10px; display:grid;
         grid-template-columns:minmax(0,1fr) clamp(280px, 28vw, 400px);
         grid-template-rows:auto minmax(0,1fr); }
  header { grid-column:1 / -1; display:flex; align-items:center; gap:8px; min-width:0; }
  header h1 { margin:0 6px 0 0; font-size:20px; letter-spacing:.5px; }
  .chip { padding:5px 10px; border-radius:999px; background:#2a303b; font-size:13px; white-space:nowrap;
          overflow:hidden; text-overflow:ellipsis; min-width:0; flex:0 1 auto; }
  #chipEstado { flex:1 1 auto; }
  .chip.verde { background:var(--verde); } .chip.rojo { background:var(--rojo); }
  .chip.naranja { background:var(--naranja); } .chip.azul { background:var(--azul); }
  .chip.violeta { background:var(--violeta); } .chip.gris { background:#2a303b; color:var(--suave); }

  .video { position:relative; min-width:0; min-height:0; background:#000; border-radius:12px;
           overflow:hidden; display:flex; }
  .video img { width:100%; height:100%; object-fit:contain; display:block; }
  #toast { position:absolute; left:10px; bottom:10px; max-width:calc(100% - 20px); padding:6px 12px;
           background:rgba(0,0,0,.72); border-radius:8px; font-size:13px; display:none; }

  .panel { min-height:0; display:flex; flex-direction:column; gap:8px; }
  .card { background:var(--card); border:1px solid var(--linea); border-radius:12px; padding:9px; flex:none; min-width:0; }
  .modos { display:flex; gap:8px; }
  .modos button { flex:1; padding:10px 0; background:#2a303b; font-size:15px; }
  .modos button.activo { background:var(--azul); }

  .info { display:grid; grid-template-columns:auto 1fr; gap:3px 10px; font-size:13px; }
  .info span:nth-child(odd) { color:var(--suave); }
  .info span:nth-child(even) { overflow:hidden; text-overflow:ellipsis; white-space:nowrap; }

  .enc .titulo { color:var(--suave); font-size:12px; margin-bottom:5px; display:flex; justify-content:space-between; }
  .enc-grid { display:grid; grid-template-columns:repeat(4, minmax(0,1fr)); gap:6px; }
  .m { background:#10141a; border-radius:8px; padding:5px 3px; text-align:center; line-height:1.25; min-width:0; }
  .m b { font-size:12px; color:var(--suave); display:block; }
  .m .p { font-size:15px; font-weight:600; font-variant-numeric:tabular-nums; display:block; overflow:hidden; text-overflow:ellipsis; white-space:nowrap; }
  .m .c, .m .v { font-size:11px; color:var(--suave); display:block; white-space:nowrap; overflow:hidden; text-overflow:ellipsis; }

  .manual { flex:1 1 0; min-height:0; overflow:hidden; display:flex; flex-direction:column; align-items:center; justify-content:center; gap:8px; }
  body:not(.manual) .manual { opacity:.35; pointer-events:none; }
  .dpad { display:grid; grid-template-columns:repeat(3, var(--b)); grid-template-rows:repeat(3, var(--b)); gap:6px; }
  .dpad button { background:#3a4350; font-size:calc(var(--b) * .42); }
  .dpad button.on { background:var(--verde); }
  .dpad .arriba { grid-column:2; grid-row:1; } .dpad .izq { grid-column:1; grid-row:2; }
  .dpad .centro { grid-column:2; grid-row:2; background:var(--rojo); font-size:calc(var(--b) * .24); font-weight:700; }
  .dpad .der { grid-column:3; grid-row:2; } .dpad .abajo { grid-column:2; grid-row:3; }
  .lat { width:min(100%, 330px); text-align:center; font-size:12px; color:var(--suave); }
  .lat input { width:100%; height:30px; margin:2px 0 0; }
  .lat b { color:var(--txt); }

  .acciones { display:grid; grid-template-columns:1fr 1fr; gap:6px; }
  .acciones button { padding:9px 4px; font-size:13px; background:#2a303b; }
  .acciones .parar { background:var(--rojo); font-weight:700; }

  button { border:none; border-radius:10px; color:#fff; cursor:pointer; font-family:inherit;
           touch-action:manipulation; user-select:none; -webkit-user-select:none; }
  .dpad button, #sl { touch-action:none; }
  button:active { filter:brightness(1.25); }

  /* Poca altura: se quitan detalles para que quepa todo */
  @media (max-height:700px) {
    .enc .titulo { display:none; }
    .m .v { display:none; }
    .modos button { padding:7px 0; font-size:14px; }
    .card { padding:7px; }
  }

  /* Celular de lado (poca altura y mas ancho que alto): los controles en dos columnas */
  @media (max-height:520px) and (min-aspect-ratio:1/1) {
    .app { grid-template-columns:minmax(0,1fr) minmax(0,54vw); gap:6px; padding:6px; }
    .panel { display:grid; gap:6px; grid-template-columns:1fr 1fr; grid-template-rows:auto auto minmax(0,1fr);
             grid-template-areas:"modos manual" "enc manual" "acc manual"; }
    .modos { grid-area:modos; } .enc { grid-area:enc; } .manual { grid-area:manual; }
    .acciones { grid-area:acc; align-content:start; }
    .enc-grid { grid-template-columns:repeat(2, minmax(0,1fr)); }
    .info { display:none; }
    header h1 { font-size:16px; }
  }

  /* Pantalla vertical (celular): video arriba, controles abajo en dos columnas */
  @media (max-aspect-ratio:1/1) {
    .app { grid-template-columns:minmax(0,1fr); grid-template-rows:auto clamp(140px, 30dvh, 400px) minmax(0,1fr); }
    .panel { display:grid; gap:8px; grid-template-columns:1fr 1fr; grid-template-rows:auto auto minmax(0,1fr) auto;
             grid-template-areas:"modos modos" "enc enc" "manual info" "manual acc"; }
    .modos { grid-area:modos; } .enc { grid-area:enc; } .manual { grid-area:manual; }
    .info { grid-area:info; align-content:start; } .acciones { grid-area:acc; }
  }
</style>
</head>
<body>
<div class="app">
  <header>
    <h1>Nika</h1>
    <span class="chip gris" id="chipEstado">...</span>
    <span class="chip gris" id="chipObst">Suelo sin calibrar</span>
    <span class="chip gris" id="chipEsp">ESP32</span>
  </header>

  <div class="video">
    <img src="/video" alt="Camara de Nika">
    <div id="toast"></div>
  </div>

  <aside class="panel">
    <div class="card modos">
      <button id="bAuto" onclick="modo('auto')">Automatico</button>
      <button id="bMan" onclick="modo('manual')">Manual</button>
    </div>

    <div class="card enc">
      <div class="titulo"><span>Encoders (recorrido acumulado)</span></div>
      <div class="enc-grid">
        <div class="m"><b>M1</b><span class="p" id="p0">-</span><span class="c" id="c0">-</span><span class="v" id="v0">-</span></div>
        <div class="m"><b>M2</b><span class="p" id="p1">-</span><span class="c" id="c1">-</span><span class="v" id="v1">-</span></div>
        <div class="m"><b>M3</b><span class="p" id="p2">-</span><span class="c" id="c2">-</span><span class="v" id="v2">-</span></div>
        <div class="m"><b>M4</b><span class="p" id="p3">-</span><span class="c" id="c3">-</span><span class="v" id="v3">-</span></div>
      </div>
    </div>

    <div class="card manual">
      <div class="dpad">
        <button class="arriba" data-eje="av" data-val="100">&#9650;</button>
        <button class="izq" data-eje="giro" data-val="-100">&#9664;</button>
        <button class="centro" id="freno">FRENO</button>
        <button class="der" data-eje="giro" data-val="100">&#9654;</button>
        <button class="abajo" data-eje="av" data-val="-100">&#9660;</button>
      </div>
      <div class="lat">
        Horizontal: <b id="latv">0</b>
        <input type="range" id="sl" min="-100" max="100" step="5" value="0">
      </div>
    </div>

    <div class="card info">
      <span>Meta</span><span id="iMeta">-</span>
      <span>Accion</span><span id="iAccion">-</span>
      <span>Tiempo</span><span id="iTiempo">-</span>
    </div>

    <div class="card acciones">
      <button class="parar" onclick="parar()">PARAR</button>
      <button onclick="modo('auto')">Reiniciar</button>
      <button onclick="pedir('/calibrar_suelo').then(msg)">Calibrar suelo</button>
      <button onclick="pedir('/reset_encoders').then(msg)">Encoders a 0</button>
    </div>
  </aside>
</div>

<script>
  const $ = id => document.getElementById(id);
  let manual = false;
  const est = {av: 0, lat: 0, giro: 0};
  let ultimo = "0,0,0";
  const sl = $('sl');

  function msg(t) {
    const el = $('toast');
    el.textContent = t; el.style.display = t ? 'block' : 'none';
    clearTimeout(msg.t); msg.t = setTimeout(() => { el.style.display = 'none'; }, 4000);
  }
  function pedir(ruta) { return fetch(ruta).then(r => r.text()).catch(() => 'Error de conexion'); }
  function modo(m) { soltarTodo(false); pedir(m === 'manual' ? '/manual' : '/reiniciar').then(msg); }
  function parar() { soltarTodo(false); ultimo = "0,0,0"; pedir('/parar').then(msg); }

  // ---- Estado y encoders (se actualizan 4 veces por segundo) ----
  function clase(e) {
    if (e.startsWith('NAVEGANDO')) return 'verde';
    if (e.startsWith('OBSTACULO') || e.startsWith('DETENIDO')) return 'rojo';
    if (e.startsWith('BUSCANDO') || e.startsWith('EN_ESTACION')) return 'naranja';
    if (e.startsWith('TERMINADO')) return 'azul';
    if (e.startsWith('MANUAL')) return 'violeta';
    return 'gris';
  }
  const fmt = (v, d) => (v === null || v === undefined) ? '-' : v.toFixed(d);
  function actualizar() {
    fetch('/estado').then(r => r.json()).then(d => {
      manual = (d.modo === 'manual');
      document.body.classList.toggle('manual', manual);
      $('bMan').classList.toggle('activo', manual);
      $('bAuto').classList.toggle('activo', !manual);
      $('chipEstado').textContent = d.estado;
      $('chipEstado').className = 'chip ' + clase(d.estado);
      const o = $('chipObst');
      if (!d.suelo_ok) { o.textContent = 'Suelo sin calibrar'; o.className = 'chip gris'; }
      else if (d.obstaculo) { o.textContent = 'OBSTACULO ' + d.obst_pct + '%'; o.className = 'chip rojo'; }
      else { o.textContent = 'Camino libre ' + d.obst_pct + '%'; o.className = 'chip verde'; }
      $('chipEsp').textContent = d.esp_ok ? 'ESP32 OK' : 'ESP32 sin respuesta';
      $('chipEsp').className = 'chip ' + (d.esp_ok ? 'verde' : 'rojo');
      $('iMeta').textContent = d.meta || 'ninguna (sigo el carril)';
      $('iAccion').textContent = d.accion;
      $('iTiempo').textContent = d.tiempo + ' s';
      d.enc.forEach((e, i) => {
        $('p' + i).textContent = e.pulsos;
        $('c' + i).textContent = fmt(e.cm, 1) + ' cm';
        $('v' + i).textContent = fmt(e.vel, 1) + ' cm/s';
      });
    }).catch(() => {
      $('chipEsp').textContent = 'Sin conexion con Nika'; $('chipEsp').className = 'chip rojo';
    });
  }
  setInterval(actualizar, 250); actualizar();

  // ---- El tamano del d-pad se ajusta al espacio que quede libre ----
  const cajaManual = document.querySelector('.manual');
  function ajustar() {
    const h = cajaManual.clientHeight - 18, w = cajaManual.clientWidth - 18;
    const b = Math.max(30, Math.min(80, Math.floor(Math.min((h - 66 - 12) / 3, (w - 12) / 3))));
    document.documentElement.style.setProperty('--b', b + 'px');
  }
  new ResizeObserver(ajustar).observe(cajaManual);
  window.addEventListener('resize', ajustar);
  ajustar();

  // ---- Control manual continuo ----
  function enviar() {
    if (!manual) return;
    const k = est.av + "," + est.lat + "," + est.giro;
    if (k !== "0,0,0" || ultimo !== "0,0,0") {
      pedir('/mover?av=' + est.av + '&lat=' + est.lat + '&giro=' + est.giro)
        .then(t => { if (t !== 'ok') msg(t); });
    }
    ultimo = k;
  }
  setInterval(enviar, 100);

  function soltarTodo(avisar) {
    est.av = 0; est.lat = 0; est.giro = 0;
    sl.value = 0; $('latv').textContent = 0;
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
  $('freno').addEventListener('pointerdown', e => { e.preventDefault(); parar(); });

  // Deslizador horizontal: al soltarlo vuelve a 0
  sl.addEventListener('input', () => { est.lat = parseInt(sl.value); $('latv').textContent = sl.value; enviar(); });
  const soltarSlider = () => { sl.value = 0; est.lat = 0; $('latv').textContent = 0; enviar(); };
  ['pointerup', 'pointercancel', 'touchend', 'mouseup'].forEach(ev => sl.addEventListener(ev, soltarSlider));

  // Teclado
  const teclas = { ArrowUp: ['av', 100], ArrowDown: ['av', -100], ArrowLeft: ['giro', -100],
                   ArrowRight: ['giro', 100], a: ['lat', -100], d: ['lat', 100] };
  const buscar = e => teclas[e.key.length === 1 ? e.key.toLowerCase() : e.key];
  document.addEventListener('keydown', e => {
    if (!manual || e.repeat) return;
    if (e.key === ' ') { e.preventDefault(); parar(); return; }
    const t = buscar(e);
    if (t) { e.preventDefault(); est[t[0]] = t[1]; if (t[0] === 'lat') { sl.value = t[1]; $('latv').textContent = t[1]; } enviar(); }
  });
  document.addEventListener('keyup', e => {
    const t = buscar(e);
    if (t) { est[t[0]] = 0; if (t[0] === 'lat') { sl.value = 0; $('latv').textContent = 0; } enviar(); }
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


@app.route("/estado")
def estado_json():
    navegando = estado in ("NAVEGANDO", "BUSCANDO", "OBSTACULO", "EN_ESTACION")
    return jsonify({
        "estado": estado,
        "modo": "manual" if modo_manual else "auto",
        "meta": TAGS[meta][0] if meta is not None else None,
        "accion": ultima_accion,
        "tiempo": int(time.time() - t_inicio_nav) if navegando else 0,
        "carril": bool(ultimo_info.get("carril")),
        "obstaculo": bool(obstaculo),
        "obst_pct": int(obst_frac * 100),
        "suelo_ok": ref_suelo is not None,
        "esp_ok": bool(tele["ok"]),
        "enc": [{"pulsos": tele["pulsos"][i], "cm": tele["cm"][i], "vel": tele["vel"][i]}
                for i in range(4)],
    })


@app.route("/reiniciar")
def reiniciar():
    """Vuelve al modo automatico desde cero."""
    global freno_manual, modo_manual
    parar_esp32()
    modo_manual = False
    reiniciar_estado()
    freno_manual = False
    return "Automatico: esperando el carril (con el camino libre)"


@app.route("/manual")
def activar_manual():
    """Pasa a manejo manual. Frena primero y bloquea la navegacion automatica."""
    global freno_manual, modo_manual, estado
    modo_manual = True            # desde ahora enviar() rechaza las ordenes automaticas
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
    ok = mandar_movimiento(valor("av"), valor("lat"), valor("giro"), "manual")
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


@app.route("/calibrar_suelo")
def calibrar_suelo():
    """Aprende el color del suelo. El camino delante del robot debe estar libre."""
    global pedir_calibracion
    pedir_calibracion = True
    return "Aprendiendo el suelo: el camino delante debe estar libre"


@app.route("/reset_encoders")
def reset_encoders():
    """Pone en 0 los contadores de encoder de la ESP32."""
    ok = enviar(CMD_RESET_ENC)
    return "Encoders en 0" if ok else "La ESP32 no contesta"


if __name__ == "__main__":
    threading.Thread(target=bucle_telemetria, daemon=True).start()
    threading.Thread(target=bucle_vision, daemon=True).start()
    try:
        app.run(host="0.0.0.0", port=8000)
    finally:
        parar_esp32()   # al cerrar con Ctrl + C, frena los 4 motores