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
from gpiozero import Button

app = Flask(__name__)

# =====================================================================
#  AJUSTES (los puedes cambiar)
# =====================================================================
# --- Vision del carril ---
DEPURAR = False            # True = muestra solo los pixeles rojos y azules
AREA_MINIMA = 300          # ignora manchas de color mas pequenas que esto
FILTRAR_BLOQUES = True     # True = ignora lo que sea un BLOQUE grueso de color (robot azul, cajas, etc.). Las lineas de la pista son delgadas
GROSOR_MAX_PX = 40         # ancho maximo (px) que puede tener una linea de la pista. Mas grueso que esto = no es linea, se ignora
FRANJAS = 10               # franjas horizontales para medir el carril
ZONA_INICIO = 0.30         # ignora el 30% de arriba de la imagen
ROJA_A_LA_DERECHA = True   # True = la roja de MI carril esta a la derecha de la azul (la roja del otro carril se ignora)
ROJA_MARGEN_IZQ_PX = 60    # sin ver la azul, solo cuenta la roja que esta a la derecha de (centro de la imagen - esto)

# --- Curvas ---
IGNORAR_AZUL_EN_CURVA = True   # en una curva ignora la linea azul (interna) y se guia solo por la roja
CURVA_ENTRAR_PX = 30       # si la curva (rumbo) pasa de esto, es una curva
CURVA_SALIR_PX = 15        # si la curva baja de esto, ya es recta
CURVA_FRAMES_ENTRAR = 3    # frames seguidos para entrar en modo curva
CURVA_FRAMES_SALIR = 8     # frames seguidos de recta para salir del modo curva
ABRIR_CURVA_PX = 30        # cuanto se abre la curva hacia afuera (px). 0 = no se abre
CURVA_PERDIDA_S = 1.2      # si pierde las lineas en una curva, sigue girando este tiempo antes de buscar
COMPENSAR_CENTRO = False    # True = mide el desvio en el CENTRO FISICO del robot (no en lo que ve la camara)
CENTRO_A_FRENTE_CM = 12    # distancia del centro fisico del robot a su frente (cm)  <-- MEDIR
ANCHO_CARRIL_CM = 33       # distancia entre la linea roja y la azul = ancho de tu carril (cm)  <-- MEDIR
FRANJAS_AJUSTE = 4         # cuantas franjas cercanas usa para proyectar el carril hacia el centro del robot
ANCHO_MIN_PX = 40          # separacion minima entre roja y azul para creer que son las dos lineas
MIN_PX_UNA_LINEA = 120     # pixeles minimos para seguir el carril con UNA sola linea

# --- Navegacion automatica CONTINUA (porcentajes de la velocidad calibrada) ---
VELOCIDAD_AUTO = 70        # velocidad de avance en recta (0-100)
VELOCIDAD_CURVA_MIN = 40   # velocidad minima en curvas cerradas
K_CURVA = 0.25             # % de velocidad que se quita por cada pixel de curva (rumbo)
GANANCIA_LATERAL = 0.5     # % de desplazamiento lateral por cada pixel de desvio
LATERAL_MAX = 40           # maximo desplazamiento lateral (%)
GANANCIA_GIRO = 0.30       # % de giro por cada pixel de curva (rumbo). 0 = no sigue curvas girando
GIRO_MAX = 40              # maximo giro (%)
ZONA_MUERTA_PX = 20        # si el desvio es menor que esto, no corrige el desplazamiento
ZONA_MUERTA_RUMBO_PX = 12  # si la curva es menor que esto, no gira
SUAVIZADO = 0.6            # 0 a 1: que tan rapido sigue los cambios (menor = mas suave)
PERIODO_CMD_S = 0.06       # cada cuanto se manda una orden continua a la ESP32
FRAMES_PERDIDO = 6         # frames sin carril antes de frenar y buscar
VELOCIDAD_BUSQUEDA = 40    # velocidad del giro cuando busca el carril
BUSQUEDA_FASE1_S = 2.0     # segundos girando hacia el primer lado
BUSQUEDA_MAX_S = 6.0       # segundos de busqueda antes de rendirse
FRAMES_PARA_ARRANCAR = 15  # frames seguidos viendo el carril para arrancar
MAX_NAVEGACION_S = 600     # seguridad: maximo de segundos por recorrido

# --- Obstaculos: distancia estimada con la perspectiva del suelo ---
# Dos medidas de TU robot: (fila de la imagen donde toca el suelo un objeto, distancia en cm).
# Pon una caja a 30 cm y otra a 15 cm, mira en que fila de la imagen (0 arriba, 480 abajo)
# queda su base, y escribe aqui esos dos pares. Estos valores son aproximados.
# Para BAJAR la linea de 15 cm sube el segundo numero de la fila (337); para SUBIRLA, bajalo.
CAL_DIST = ((240, 30.0), (337, 15.0))
OBST_VER_CM = 40           # desde que distancia empieza a mirar (solo para mostrar la distancia)
OBST_STOP_CM = 15          # FRENA si un obstaculo esta a esta distancia o menos
OBST_UMBRAL = 40           # diferencia de color (Lab) para decir "esto no es suelo"
OBST_FRACCION = 0.12       # fraccion de la franja de peligro ocupada por algo que no es suelo
OBST_FILA_MIN_PX = 12      # pixeles que debe tener una fila para contarla como obstaculo
OBST_FRAMES = 3            # frames seguidos para confirmar un obstaculo
OBST_LIBRE_FRAMES = 8      # frames seguidos sin obstaculo para darlo por retirado
ESPERA_LIBRE_S = 1.0       # segundos extra con el camino libre antes de reanudar

# --- Marcadores (tags) ---
FAMILIAS_ACTIVAS = ["AprilTag 36h11", "ArUco 6x6"]   # deja solo la tuya si lo sabes
FRAMES_CONFIRMAR_TAG = 4   # frames seguidos para creerle a un tag
TAG_MIN_PX = 25            # ignora tags mas pequenos que esto (falsos)
PARAR_A_CM = 5             # distancia a la que debe quedar de la base (cm)
TAG_PX_A_PARAR = 70        # tamano (px) del tag de la META cuando Nika esta a PARAR_A_CM  <-- CALIBRAR
VELOCIDAD_APROXIMACION = 40  # velocidad maxima mientras ve el tag de la meta (para frenar con precision)
ACEPTAR_NUEVAS_ORDENES = False  # False = con una orden activa, ignora las demas ordenes hasta llegar
FRAMES_TAG_PERDIDO = 5     # si el tag de la meta desaparece estando muy cerca, cuenta como llegada tras estos frames

# --- Comunicacion ---
TELEMETRIA_S = 0.2         # cada cuanto se leen los encoders
FALLOS_COMUNICACION = 5    # lecturas fallidas seguidas para dar por perdida a la ESP32

# --- Final de carrera (sensor de carga) ---
PIN_FINAL_CARRERA = 18     # GPIO18 = pin fisico 12 (el otro terminal va a GND)
CARGADO_AL_PRESIONAR = True  # True: presionado = CARGADO. Si te sale al reves, ponlo en False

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
C_CELESTE = (255, 191, 0)      # azul claro (BGR) para dibujar la linea azul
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

# Final de carrera: pull-up interno, sin presionar = HIGH, presionado = LOW (conectado a GND)
try:
    final_carrera = Button(PIN_FINAL_CARRERA, pull_up=True, bounce_time=0.05)
except Exception as e:
    final_carrera = None
    print("No se pudo iniciar el final de carrera:", e)


def esta_cargado():
    """True si el final de carrera indica que Nika lleva carga. None si el sensor no funciona."""
    if final_carrera is None:
        return None
    return final_carrera.is_pressed == CARGADO_AL_PRESIONAR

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
                salto = cm[i] - tele["cm"][i]
                vel[i] = salto / dt if abs(salto) < 100 else 0.0   # un salto enorme = pusieron los contadores en 0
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
    transform=Transform(hflip=0, vflip=0)))
cam.start()

ROJO_1 = (np.array([0, 120, 70]), np.array([10, 255, 255]))
ROJO_2 = (np.array([170, 120, 70]), np.array([180, 255, 255]))
AZUL_CLARO = (np.array([92, 110, 90]), np.array([112, 255, 255]))   # azul claro fuerte (H de 92 a 112)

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

# ---------- Perspectiva del suelo: fila de la imagen <-> distancia en cm ----------
(_y1, _d1), (_y2, _d2) = CAL_DIST
HORIZ_Y = (_d2 * _y2 - _d1 * _y1) / (_d2 - _d1)     # fila del "horizonte"
K_DIST = _d1 * (_y1 - HORIZ_Y)                      # distancia = K_DIST / (fila - HORIZ_Y)


def fila_a_cm(fila):
    if fila <= HORIZ_Y + 1:
        return 999.0
    return K_DIST / (fila - HORIZ_Y)


def cm_a_fila(cm):
    return int(HORIZ_Y + K_DIST / max(cm, 1.0))


def tag_a_cm(tamano):
    """Distancia estimada a un tag segun su tamano en pixeles (mas grande = mas cerca).
    Se calibra con TAG_PX_A_PARAR: ese tamano equivale a PARAR_A_CM."""
    return PARAR_A_CM * TAG_PX_A_PARAR / max(tamano, 1.0)


# ---------- Obstaculos: memoria del suelo ----------
ref_suelo = None           # color tipico del suelo (Lab), se aprende con el camino libre
pedir_calibracion = False  # True = en el proximo frame se aprende el suelo
obstaculo = False          # True cuando hay un obstaculo confirmado
obst_frac = 0.0
obst_cm_val = None         # distancia estimada al obstaculo mas cercano (cm) o None
obst_cnt = 0
libre_cnt = 0

# ---------- Carril: lo que se aprende cuando se ven las dos lineas ----------
# semi[i] = (x_roja - x_azul) / 2 en la franja i. Con eso, si despues solo se ve
# UNA linea (por ejemplo en una curva), se calcula donde estaria el centro del carril.
semi = [None] * FRANJAS
C_MAGENTA = (255, 0, 255)


def limpiar(mascara):
    mascara = cv2.morphologyEx(mascara, cv2.MORPH_OPEN, kernel)
    return cv2.morphologyEx(mascara, cv2.MORPH_CLOSE, kernel)


def quitar_bloques(mascara):
    """Borra de la mascara las zonas GRUESAS (un robot, una caja): las lineas de la pista son delgadas.
    Devuelve (mascara_sin_bloques, zona_borrada o None, grosor_de_las_lineas_en_px)."""
    if not FILTRAR_BLOQUES:
        return mascara, None, 0.0
    dist = cv2.distanceTransform(mascara, cv2.DIST_L2, 3)        # a cuantos px del borde esta cada pixel
    nucleo = (dist > GROSOR_MAX_PX / 2.0).astype(np.uint8) * 255  # solo queda el centro de lo que es muy grueso
    if cv2.countNonZero(nucleo) > 0:
        lado = GROSOR_MAX_PX + 10
        bloques = cv2.dilate(nucleo, np.ones((lado, lado), np.uint8))   # se agranda para cubrir todo el bloque
        limpia = cv2.bitwise_and(mascara, cv2.bitwise_not(bloques))
    else:
        bloques = None
        limpia = mascara
    grosor = float(dist[limpia > 0].max() * 2) if cv2.countNonZero(limpia) > 0 else 0.0
    return limpia, bloques, grosor


def centro_x(mascara, y1, y2):
    m = cv2.moments(mascara[y1:y2, :], binaryImage=True)
    if m["m00"] < 50:
        return None
    return int(m["m10"] / m["m00"])


def centro_x_desde(mascara, y1, y2, x_min):
    """Como centro_x, pero solo mira las columnas desde x_min hacia la derecha."""
    x_min = max(0, int(x_min))
    m = cv2.moments(mascara[y1:y2, x_min:], binaryImage=True)
    if m["m00"] < 50:
        return None
    return int(m["m10"] / m["m00"]) + x_min


def semi_estimada(i):
    """Separacion aprendida para la franja i (o la de la franja mas cercana que la tenga)."""
    if semi[i] is not None:
        return semi[i]
    for d in range(1, FRANJAS):
        for j in (i - d, i + d):
            if 0 <= j < FRANJAS and semi[j] is not None:
                return semi[j]
    return None


def error_en_centro(centros, ancho, y_inicio, alto_franja):
    """El desvio que mide la camara es el de un punto ADELANTE del robot. Aqui se pasa cada
    franja a centimetros del suelo (la separacion roja-azul da la escala), se traza la recta
    del centro del carril y se mira donde pasa por el CENTRO FISICO del robot.
    Devuelve el desvio en 'pixeles equivalentes' (igual que antes) o None si no se puede."""
    puntos = []
    escala_cerca = None
    for c, ym in centros[-FRANJAS_AJUSTE:]:
        i = min(FRANJAS - 1, max(0, (ym - y_inicio) // alto_franja))
        ref = semi_estimada(i)
        if ref is None or abs(ref) < 5:
            continue
        escala = (ANCHO_CARRIL_CM / 2.0) / abs(ref)          # cm por pixel en esa franja
        x_cm = (c - ancho / 2.0) * escala                    # lado: + = carril a la derecha
        d_cm = fila_a_cm(ym) + CENTRO_A_FRENTE_CM            # distancia desde el CENTRO del robot
        puntos.append((d_cm, x_cm))
        escala_cerca = escala                                # la ultima es la franja mas cercana
    if len(puntos) < 2 or max(d for d, _ in puntos) - min(d for d, _ in puntos) < 3:
        return None
    ds = np.array([d for d, _ in puntos])
    xs = np.array([x for _, x in puntos])
    pendiente, x_en_centro = np.polyfit(ds, xs, 1)           # x = pendiente * d + x_en_centro
    x_en_centro = max(-ANCHO_CARRIL_CM, min(ANCHO_CARRIL_CM, float(x_en_centro)))
    return x_en_centro / escala_cerca


def analizar_carril(rojo, azul, ancho, alto):
    """Busca el centro del carril franja por franja:
       - se ven las dos lineas  -> el centro es el punto medio (y se aprende la separacion)
       - se ve solo una          -> el centro se calcula con la separacion aprendida
    Devuelve un diccionario con los puntos, el desvio (error) y la curva (rumbo)."""
    y_inicio = int(alto * ZONA_INICIO)
    alto_franja = (alto - y_inicio) // FRANJAS
    centros, izq, der, tipos = [], [], [], []
    n = {"ambas": 0, "roja": 0, "azul": 0}
    for i in range(FRANJAS):
        y1 = y_inicio + i * alto_franja
        y2 = y1 + alto_franja
        ym = (y1 + y2) // 2
        xa = centro_x(azul, y1, y2)
        if modo_curva and IGNORAR_AZUL_EN_CURVA:
            xa = None               # en curva la linea azul (interna) se ignora
        if ROJA_A_LA_DERECHA:
            # solo cuenta la roja que esta a la derecha de la azul (la del otro carril queda fuera)
            x_min_roja = (xa + ANCHO_MIN_PX // 2) if xa is not None else (ancho // 2 - ROJA_MARGEN_IZQ_PX)
        else:
            x_min_roja = 0
        xr = centro_x_desde(rojo, y1, y2, x_min_roja)
        c = None
        tipo = None
        mitad = 0.0
        if xr is not None and xa is not None and abs(xr - xa) >= ANCHO_MIN_PX:
            nuevo = (xr - xa) / 2.0
            if ROJA_A_LA_DERECHA:
                nuevo = abs(nuevo)
            semi[i] = nuevo if semi[i] is None else 0.9 * semi[i] + 0.1 * nuevo
            c, tipo, mitad = (xr + xa) / 2.0, "ambas", abs(xr - xa) / 2.0
        elif xr is not None and xa is None and cv2.countNonZero(rojo[y1:y2, x_min_roja:]) >= MIN_PX_UNA_LINEA:
            ref = semi_estimada(i)
            if ref is not None:
                if ROJA_A_LA_DERECHA:
                    ref = abs(ref)  # la roja es el borde derecho: el centro queda a la izquierda de ella
                c, tipo, mitad = xr - ref, "roja", abs(ref)
        elif xa is not None and xr is None and cv2.countNonZero(azul[y1:y2, :]) >= MIN_PX_UNA_LINEA:
            ref = semi_estimada(i)
            if ref is not None:
                if ROJA_A_LA_DERECHA:
                    ref = abs(ref)  # la azul es el borde izquierdo: el centro queda a la derecha de ella
                c, tipo, mitad = xa + ref, "azul", abs(ref)
        if c is not None:
            centros.append((c, ym))
            izq.append((c - mitad, ym))
            der.append((c + mitad, ym))
            tipos.append(tipo)
            n[tipo] += 1

    res = {"valido": len(centros) >= 2, "centros": centros, "izq": izq, "der": der,
           "tipos": tipos, "lineas": "ninguna", "error": 0.0, "error_camara": 0.0, "rumbo": 0.0}
    if not res["valido"]:
        return res
    if n["ambas"] >= n["roja"] + n["azul"]:
        res["lineas"] = "ambas"
    elif n["roja"] >= n["azul"]:
        res["lineas"] = "solo roja"
    else:
        res["lineas"] = "solo azul"
    cercanos = centros[-3:]                                   # las franjas mas cercanas al robot
    res["error"] = sum(c for c, _ in cercanos) / len(cercanos) - ancho / 2.0
    res["error_camara"] = res["error"]                         # lo que ve la camara (punto adelante)
    if COMPENSAR_CENTRO:
        e_centro = error_en_centro(centros, ancho, y_inicio, alto_franja)
        if e_centro is not None:
            res["error"] = e_centro                            # desvio en el centro fisico del robot
    if len(centros) >= 3:                                     # curva = cuanto se corre el carril hacia un lado
        xs = np.array([c for c, _ in centros], dtype=float)
        ys = np.array([y for _, y in centros], dtype=float)
        pendiente = np.polyfit(ys, xs, 1)[0]
        res["rumbo"] = float(-pendiente * (ys.max() - ys.min()))
    else:
        res["rumbo"] = float(centros[0][0] - centros[-1][0])
    return res


def procesar(frame, calibrar_suelo=False):
    """Dibuja lo que ve y devuelve (frame, info).
    info = {"carril": bool, "lineas": texto, "error": px, "rumbo": px, "tags": {id: tamano_px},
            "obst_frac": 0-1, "obst_cm": cm o None, "obst_eval": bool}
      error > 0  -> el carril esta a la derecha del centro (cerca del robot)
      (con ROJA_A_LA_DERECHA = True, la linea roja es siempre el borde derecho del carril)
      rumbo > 0  -> el carril se curva hacia la derecha (lejos menos cerca)"""
    global ref_suelo
    alto, ancho = frame.shape[:2]
    y_fin = alto - 6
    y_ver = max(0, min(cm_a_fila(OBST_VER_CM), y_fin - 40))
    y_stop = max(y_ver + 10, min(cm_a_fila(OBST_STOP_CM), y_fin - 10))
    lab_banda = cv2.cvtColor(frame[y_ver:y_fin, :], cv2.COLOR_BGR2LAB).astype(np.float32)

    gris = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    rojo = limpiar(cv2.inRange(hsv, *ROJO_1) | cv2.inRange(hsv, *ROJO_2))
    azul = limpiar(cv2.inRange(hsv, *AZUL_CLARO))
    rojo, bloques_r, grosor_r = quitar_bloques(rojo)    # quita robots/objetos gruesos rojos
    azul, bloques_a, grosor_a = quitar_bloques(azul)    # quita el robot azul y cosas gruesas azules

    if DEPURAR:
        frame = cv2.bitwise_and(frame, frame, mask=cv2.bitwise_or(rojo, azul))
        cv2.putText(frame, "grosor linea: roja " + str(int(grosor_r)) + " px, azul " + str(int(grosor_a)) +
                    " px (limite " + str(GROSOR_MAX_PX) + ")", (10, 80), fuente, 0.55, C_BLANCO, 2)

    # lo que se ignora se marca en gris con la palabra IGNORADO
    for bloques in (bloques_r, bloques_a):
        if bloques is not None:
            zonas, _ = cv2.findContours(bloques, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for z in zonas:
                if cv2.contourArea(z) < AREA_MINIMA:
                    continue
                cv2.drawContours(frame, [z], -1, C_GRIS, 3)
                zx, zy, zw, zh = cv2.boundingRect(z)
                cv2.putText(frame, "IGNORADO", (zx, max(zy - 8, 20)), fuente, 0.6, C_GRIS, 2)

    # --- Lineas roja y azul ---
    for mascara, color, nombre in ((rojo, C_ROJO, "Linea roja"),
                                   (azul, C_CELESTE, "Linea azul")):
        contornos, _ = cv2.findContours(mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in contornos:
            if cv2.contourArea(c) < AREA_MINIMA:
                continue
            cv2.drawContours(frame, [c], -1, color, 3)
            x, y, w, h = cv2.boundingRect(c)
            cv2.putText(frame, nombre, (x, max(y - 8, 20)), fuente, 0.6, color, 2)

    # --- Carril (con una o con las dos lineas) ---
    car = analizar_carril(rojo, azul, ancho, alto)
    info = {"carril": car["valido"], "lineas": car["lineas"], "error": car["error"], "rumbo": car["rumbo"],
            "tags": {}, "obst_frac": 0.0, "obst_cm": None, "obst_eval": False}
    cv2.line(frame, (ancho // 2, alto - 40), (ancho // 2, alto - 10), C_BLANCO, 2)

    corredor = np.zeros((alto, ancho), np.uint8)        # zona donde se vigilan los obstaculos
    if car["valido"]:
        poligono = np.array(car["izq"] + car["der"][::-1], np.int32)
        capa = frame.copy()
        cv2.fillPoly(capa, [poligono], C_VERDE)
        frame = cv2.addWeighted(capa, 0.3, frame, 0.7, 0)
        cv2.polylines(frame, [np.array(car["centros"], np.int32)], False, C_AZUL, 3)
        for (cx, cy), tipo in zip(car["centros"], car["tipos"]):
            cv2.circle(frame, (int(cx), int(cy)), 5, C_AZUL if tipo == "ambas" else C_MAGENTA, -1)
        cv2.putText(frame, ("CURVA " if modo_curva else "") + "Carril (" + car["lineas"] + "): desvio centro " + str(int(car["error"])) +
                    " px (camara " + str(int(car["error_camara"])) + "), curva " + str(int(car["rumbo"])),
                    (10, 30), fuente, 0.55, C_VERDE, 2)
        # el corredor sigue al carril, tambien en las curvas, y baja hasta el borde de la imagen
        cerca_izq, cerca_der = car["izq"][-1], car["der"][-1]
        pts = car["izq"] + [(cerca_izq[0], alto), (cerca_der[0], alto)] + car["der"][::-1]
        cv2.fillPoly(corredor, [np.array(pts, np.int32)], 255)
    else:
        cv2.putText(frame, "Carril NO detectado", (10, 30), fuente, 0.7, C_ROJO, 2)
        corredor[:, int(0.25 * ancho):int(0.75 * ancho)] = 255

    # --- Tags (solo los de la tabla) ---
    excluir = cv2.dilate(cv2.bitwise_or(rojo, azul), kernel, iterations=2)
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
            texto = "ID " + str(id_tag)
            grosor = 3
            if id_tag == meta:      # el tag de la meta se resalta y muestra su tamano y distancia
                color = C_AZUL
                grosor = 5
                texto += "  META  tam " + str(int(tamano)) + " px  ~" + str(int(tag_a_cm(tamano))) + " cm"
            p = puntos.astype(np.int32)
            cv2.fillPoly(excluir, [p.reshape(-1, 1, 2)], 255)
            cv2.polylines(frame, [p.reshape(-1, 1, 2)], True, color, grosor)
            cv2.putText(frame, texto, (int(p[0][0]), max(int(p[0][1]) - 10, 20)),
                        fuente, 0.7, color, 2)

    # --- Obstaculos: que tanto del corredor NO se parece al suelo ---
    banda = (corredor[y_ver:y_fin, :] > 0) & (excluir[y_ver:y_fin, :] == 0)
    n_banda = int(np.count_nonzero(banda))
    if calibrar_suelo and n_banda > 400:
        ref_suelo = np.median(lab_banda[banda], axis=0).astype(np.float32)
    if ref_suelo is not None and n_banda > 400:
        diferencia = np.linalg.norm(lab_banda - ref_suelo, axis=2)
        malo = ((diferencia > OBST_UMBRAL) & banda).astype(np.uint8) * 255
        malo = cv2.morphologyEx(malo, cv2.MORPH_OPEN, kernel)
        k0 = y_stop - y_ver                                  # desde aqui hacia abajo = franja de peligro
        v_stop = int(np.count_nonzero(banda[k0:, :]))
        m_stop = int(np.count_nonzero(malo[k0:, :]))
        info["obst_frac"] = (m_stop / v_stop) if v_stop > 200 else 0.0
        filas = np.where(np.count_nonzero(malo, axis=1) >= OBST_FILA_MIN_PX)[0]
        if len(filas):
            info["obst_cm"] = round(fila_a_cm(y_ver + int(filas.max())), 1)   # base del obstaculo = su punto mas cercano
        info["obst_eval"] = True

    cv2.line(frame, (0, y_stop), (ancho, y_stop), C_NARANJA, 1)
    cv2.putText(frame, "frena a " + str(int(OBST_STOP_CM)) + " cm", (ancho - 150, y_stop - 6), fuente, 0.5, C_NARANJA, 1)
    if ref_suelo is None:
        color_t, texto_t = C_GRIS, "Suelo sin calibrar"
    elif obstaculo:
        color_t, texto_t = C_ROJO, "OBSTACULO ~" + str(int(info["obst_cm"] or 0)) + " cm"
    elif info["obst_cm"] is not None:
        color_t, texto_t = C_NARANJA, "obstaculo a ~" + str(int(info["obst_cm"])) + " cm"
    else:
        color_t, texto_t = C_VERDE, "camino libre"
    cv2.putText(frame, texto_t, (10, 55), fuente, 0.6, color_t, 2)
    if estado.startswith("TERMINADO"):
        cv2.rectangle(frame, (0, 0), (ancho - 1, alto - 1), C_VERDE, 8)
        cv2.putText(frame, "LLEGUE A LA BASE", (ancho // 2 - 190, alto // 2), fuente, 1.2, C_VERDE, 3)
    return frame, info


def actualizar_obstaculo(info):
    """Confirma un obstaculo solo si se ve varios frames seguidos (y lo da por
    retirado cuando el camino queda libre varios frames seguidos)."""
    global obstaculo, obst_frac, obst_cm_val, obst_cnt, libre_cnt
    obst_frac = info["obst_frac"]
    obst_cm_val = info["obst_cm"]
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
av_f = float(VELOCIDAD_AUTO)
ultima_curva = 0          # +1 = la ultima curva iba a la derecha, -1 = a la izquierda
ignorar_hasta = {}
contador_tags = {}
ultimo_info = {"carril": False, "error": 0.0, "lineas": "ninguna"}
ultimo_tam_meta = 0.0     # ultimo tamano (px) con el que se vio el tag de la meta
frames_sin_meta = 0       # frames seguidos sin ver el tag de la meta
meta_cerca = False        # True cuando el tag de la meta ya se ve grande (la base esta cerca)
t_ult_freno = 0.0
modo_curva = False        # True mientras esta tomando una curva (ignora la linea azul)
curva_dir = 1             # +1 = la curva es a la derecha, -1 = a la izquierda
curva_frames = 0          # frames seguidos que se ve una curva
recta_frames = 0          # frames seguidos que se ve recta
t_perdido_curva = None    # desde cuando no ve lineas estando en una curva


def reiniciar_estado():
    global estado, meta, lado_estaciones, frames_ok, perdido_frames, t_ref
    global t_libre, ultima_accion, ultimo_cmd, lat_f, giro_f, av_f, ultima_curva, ref_suelo
    global obstaculo, obst_cm_val, obst_cnt, libre_cnt
    global ultimo_tam_meta, frames_sin_meta, meta_cerca
    global modo_curva, curva_dir, curva_frames, recta_frames, t_perdido_curva
    modo_curva = False
    curva_dir = 1
    curva_frames = 0
    recta_frames = 0
    t_perdido_curva = None
    estado = "ESPERANDO"
    meta = None
    ultimo_tam_meta = 0.0
    frames_sin_meta = 0
    meta_cerca = False
    lado_estaciones = None
    frames_ok = 0
    perdido_frames = 0
    t_ref = 0.0
    t_libre = None
    ultima_accion = "-"
    ultimo_cmd = (0, 0, 0)
    lat_f = 0.0
    giro_f = 0.0
    av_f = float(VELOCIDAD_AUTO)
    ultima_curva = 0
    semi[:] = [None] * FRANJAS   # se vuelve a aprender la separacion de las lineas
    ref_suelo = None           # se vuelve a aprender el suelo en cada recorrido
    obstaculo = False
    obst_cm_val = None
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


def actualizar_modo_curva(info):
    """Entra en modo curva cuando la curva (rumbo) es grande varios frames seguidos y sale
    cuando vuelve a ser recta varios frames seguidos (asi no parpadea entre uno y otro)."""
    global modo_curva, curva_dir, curva_frames, recta_frames
    if estado == "OBSTACULO":
        return                              # parado: se queda como estaba
    if estado != "NAVEGANDO":
        modo_curva = False
        curva_frames = 0
        recta_frames = 0
        return
    if not info["carril"]:
        return                              # sin lineas: se queda como estaba
    r = info["rumbo"]
    if abs(r) >= CURVA_SALIR_PX:
        curva_dir = 1 if r > 0 else -1
    if abs(r) >= CURVA_ENTRAR_PX:
        curva_frames += 1
        recta_frames = 0
    elif abs(r) < CURVA_SALIR_PX:
        recta_frames += 1
        curva_frames = 0
    if not modo_curva and curva_frames >= CURVA_FRAMES_ENTRAR:
        modo_curva = True
        print("Curva a la", "derecha" if curva_dir > 0 else "izquierda", ": ignoro la linea azul")
    elif modo_curva and recta_frames >= CURVA_FRAMES_SALIR:
        modo_curva = False
        print("Fin de la curva: vuelvo a guiarme por las dos lineas")


def calcular_mando(info):
    """Del carril saca (avance, lateral, giro) en porcentaje:
       - desvio (error) -> desplazamiento lateral
       - curva (rumbo)  -> giro, y en curvas cerradas baja la velocidad
    Todo se suaviza y se limita para que ninguna rueda invierta su giro mientras
    avanza (cada inversion es un pico de corriente)."""
    global lat_f, giro_f, av_f
    error = info["error"]
    rumbo = info["rumbo"]
    if modo_curva and ABRIR_CURVA_PX > 0:
        # se abre la curva: el objetivo se corre hacia AFUERA (a la izquierda en una curva a la
        # derecha y al reves). Mas fuerte cuanto mas cerrada es la curva.
        fuerza = min(1.0, abs(rumbo) / (2.0 * CURVA_ENTRAR_PX))
        error = error - curva_dir * ABRIR_CURVA_PX * fuerza
    lat = 0.0 if abs(error) < ZONA_MUERTA_PX else error * GANANCIA_LATERAL
    giro = 0.0 if abs(rumbo) < ZONA_MUERTA_RUMBO_PX else rumbo * GANANCIA_GIRO
    lat = limitar(lat, LATERAL_MAX)
    giro = limitar(giro, GIRO_MAX)
    av = max(VELOCIDAD_CURVA_MIN, VELOCIDAD_AUTO - K_CURVA * abs(rumbo))
    lat_f = (1 - SUAVIZADO) * lat_f + SUAVIZADO * lat
    giro_f = (1 - SUAVIZADO) * giro_f + SUAVIZADO * giro
    av_f = (1 - SUAVIZADO) * av_f + SUAVIZADO * av
    tope = max(0, av_f - 5)
    suma = abs(lat_f) + abs(giro_f)
    if suma > tope and suma > 0:
        k = tope / suma
        lat_f *= k
        giro_f *= k
    return int(round(av_f)), int(round(lat_f)), int(round(giro_f))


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
    global meta, lado_estaciones, ultima_accion, ultimo_tam_meta, frames_sin_meta
    for id_tag in confirmados:
        if id_tag in ORDEN_A_ESTACION:
            if meta is not None and not ACEPTAR_NUEVAS_ORDENES:
                continue            # ya tengo una orden: ignoro las otras hasta llegar
            nueva = ORDEN_A_ESTACION[id_tag]
            if meta != nueva:
                meta = nueva
                ultimo_tam_meta = 0.0
                frames_sin_meta = 0
                ultima_accion = "orden: " + TAGS[id_tag][0]
                print("Orden recibida:", TAGS[id_tag][0])
        elif id_tag in (12, 13):
            if lado_estaciones != "izquierda":
                lado_estaciones = "izquierda"
                print("Aviso: estaciones a la izquierda")


def llegar_a_meta(motivo):
    """Frena los 4 motores y marca el recorrido como terminado (la interfaz lo muestra)."""
    global estado, ultima_accion
    frenar()
    nombre = TAGS[meta][0]
    print("Llegue a la meta:", nombre, "(" + motivo + ")")
    estado = "TERMINADO: llegue a " + nombre
    ultima_accion = "llegada (" + motivo + ")"


def revisar_estaciones(info, confirmados, ahora):
    """Solo le importa el tag de la META; todos los demas tags se ignoran.
    Devuelve True si llego (y frena)."""
    global ultimo_tam_meta, frames_sin_meta
    if meta is None:
        return False                      # sin orden: no se detiene en ninguna estacion
    tam = info["tags"].get(meta)
    if tam is not None:                   # veo el tag de la meta
        frames_sin_meta = 0
        if meta in confirmados:
            ultimo_tam_meta = tam
            if tam >= TAG_PX_A_PARAR:     # ya esta a PARAR_A_CM o menos
                llegar_a_meta("a ~" + str(int(tag_a_cm(tam))) + " cm")
                return True
        return False
    # No veo la meta. Si ya estaba muy cerca, el tag pudo salirse de la imagen: cuenta como llegada
    if ultimo_tam_meta >= 0.7 * TAG_PX_A_PARAR:
        frames_sin_meta += 1
        if frames_sin_meta >= FRAMES_TAG_PERDIDO:
            llegar_a_meta("tag fuera de la imagen estando muy cerca")
            return True
    return False


def mantener_frenado():
    """Ya llego: repite la orden de freno cada medio segundo por seguridad."""
    global t_ult_freno
    ahora = time.time()
    if ahora - t_ult_freno >= 0.5:
        t_ult_freno = ahora
        parar_esp32()


def actualizar_meta_cerca(info):
    """meta_cerca = True si el tag de la meta se ve y esta a menos del doble de la distancia de
    frenado por obstaculo (asi la propia base no se toma por un obstaculo)."""
    global meta_cerca
    tam = info["tags"].get(meta) if meta is not None else None
    meta_cerca = tam is not None and tag_a_cm(tam) <= 2 * OBST_STOP_CM


def hay_obstaculo_ahora(ahora):
    """Si hay obstaculo: frena y pasa al estado OBSTACULO. Devuelve True si frenó."""
    global estado, estado_previo, t_libre, ultima_accion
    if not obstaculo:
        return False
    if meta_cerca:
        return False        # la base de la meta ya se ve cerca: no la tomo por un obstaculo
    frenar()
    estado_previo = estado
    estado = "OBSTACULO"
    t_libre = None
    ultima_accion = "obstaculo: me detengo y espero"
    print("Obstaculo detectado: me detengo")
    return True


def decidir(info, confirmados):
    global estado, frames_ok, perdido_frames, t_ref, t_inicio_nav, t_busqueda, t_libre
    global ultima_accion, lat_f, giro_f, av_f, ultima_curva, pedir_calibracion, t_perdido_curva

    # En manual manda la persona; tras PARAR o al terminar, no se hace nada
    if estado == "MANUAL":
        return
    if estado.startswith("TERMINADO"):
        mantener_frenado()
        return
    if estado.startswith("DETENIDO"):
        return

    ahora = time.time()
    actualizar_meta_cerca(info)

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
            av_f = float(VELOCIDAD_AUTO)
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
        # +1 = girar a la derecha, -1 = a la izquierda. Primero hacia donde iba la curva.
        if ultima_curva != 0:
            sentido = ultima_curva
        else:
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
            t_perdido_curva = None
            av, lat, giro = calcular_mando(info)
            if meta is not None and meta in info["tags"] and av > VELOCIDAD_APROXIMACION:
                k = VELOCIDAD_APROXIMACION / av     # va lento cerca de la base para frenar a tiempo
                av = VELOCIDAD_APROXIMACION
                lat = int(lat * k)
                giro = int(giro * k)
            enviar_continuo(av, lat, giro, ahora)
            if abs(info["rumbo"]) >= 15:
                ultima_curva = 1 if info["rumbo"] > 0 else -1
            if abs(giro) >= 5:
                ultima_accion = "sigo la curva a la " + ("derecha" if giro > 0 else "izquierda")
            elif lat > 0:
                ultima_accion = "me desplazo a la derecha"
            elif lat < 0:
                ultima_accion = "me desplazo a la izquierda"
            else:
                ultima_accion = "recto"
            if info["lineas"] != "ambas":
                ultima_accion += " (" + info["lineas"] + ")"
            if modo_curva:
                ultima_accion += " [curva: ignoro azul]"
        else:
            if modo_curva and CURVA_PERDIDA_S > 0:
                if t_perdido_curva is None:
                    t_perdido_curva = ahora
                if ahora - t_perdido_curva <= CURVA_PERDIDA_S:
                    enviar_continuo(*ultimo_cmd, ahora)      # sigue la curva aunque no vea las lineas
                    ultima_accion = "curva sin ver lineas: sigo girando"
                    return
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
        actualizar_modo_curva(info)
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
  #llegada { position:absolute; left:50%; top:12px; transform:translateX(-50%); padding:10px 22px;
             background:var(--verde); border-radius:12px; font-size:20px; font-weight:700; text-align:center;
             display:none; box-shadow:0 4px 18px rgba(0,0,0,.5); max-width:calc(100% - 20px); }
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
    <span class="chip gris" id="chipCarga">Carga ...</span>
  </header>

  <div class="video">
    <img src="/video" alt="Camara de Nika">
    <div id="llegada"></div>
    <div id="toast"></div>
  </div>

  <aside class="panel">
    <div class="card modos">
      <button id="bAuto" onclick="modo('auto')">Automatico</button>
      <button id="bMan" onclick="modo('manual')">Manual</button>
    </div>

    <div class="card enc">
      <div class="titulo"><span>Encoders (adelante +, atras -)</span></div>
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
      <span>Base a</span><span id="iDist">-</span>
      <span>Accion</span><span id="iAccion">-</span>
      <span>Tiempo</span><span id="iTiempo">-</span>
      <span>Lineas</span><span id="iLineas">-</span>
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
      else if (d.obstaculo) { o.textContent = 'OBSTACULO ~' + Math.round(d.obst_cm || 0) + ' cm'; o.className = 'chip rojo'; }
      else if (d.obst_cm) { o.textContent = 'Obstaculo a ~' + Math.round(d.obst_cm) + ' cm'; o.className = 'chip naranja'; }
      else { o.textContent = 'Camino libre'; o.className = 'chip verde'; }
      $('chipEsp').textContent = d.esp_ok ? 'ESP32 OK' : 'ESP32 sin respuesta';
      $('chipEsp').className = 'chip ' + (d.esp_ok ? 'verde' : 'rojo');
      const c = $('chipCarga');
      if (d.cargado === null) { c.textContent = 'Carga: sin sensor'; c.className = 'chip gris'; }
      else if (d.cargado) { c.textContent = 'CARGADO'; c.className = 'chip verde'; }
      else { c.textContent = 'SIN CARGA'; c.className = 'chip naranja'; }
      $('iMeta').textContent = d.meta || 'ninguna (sigo el carril)';
      $('iDist').textContent = (d.dist_meta_cm === null || d.dist_meta_cm === undefined)
        ? '-' : '~' + Math.round(d.dist_meta_cm) + ' cm (' + d.tam_meta + ' px)';
      const ll = $('llegada');
      if (d.llego) { ll.textContent = 'LLEGUE A LA BASE: ' + d.meta + ' (detenido)'; ll.style.display = 'block'; }
      else { ll.style.display = 'none'; }
      $('iAccion').textContent = d.accion;
      $('iTiempo').textContent = d.tiempo + ' s';
      $('iLineas').textContent = d.lineas;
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
    navegando = estado in ("NAVEGANDO", "BUSCANDO", "OBSTACULO")
    tam_meta = ultimo_info.get("tags", {}).get(meta) if meta is not None else None
    return jsonify({
        "estado": estado,
        "llego": estado.startswith("TERMINADO"),
        "tam_meta": int(tam_meta) if tam_meta is not None else None,
        "dist_meta_cm": round(tag_a_cm(tam_meta), 1) if tam_meta is not None else None,
        "modo": "manual" if modo_manual else "auto",
        "meta": TAGS[meta][0] if meta is not None else None,
        "accion": ultima_accion,
        "tiempo": int(time.time() - t_inicio_nav) if navegando else 0,
        "carril": bool(ultimo_info.get("carril")),
        "obstaculo": bool(obstaculo),
        "obst_pct": int(obst_frac * 100),
        "obst_cm": obst_cm_val,
        "lineas": ultimo_info.get("lineas", "ninguna"),
        "suelo_ok": ref_suelo is not None,
        "esp_ok": bool(tele["ok"]),
        "cargado": esta_cargado(),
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