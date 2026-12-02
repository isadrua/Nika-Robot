from flask import Flask, Response
from picamera2 import Picamera2
from libcamera import Transform
import cv2

app = Flask(__name__)

# ---- Tabla de tags: ID -> (nombre, tipo) ----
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

# Colores en formato BGR (asi los usa OpenCV)
VERDE = (0, 255, 0)        # tags de IDENTIFICACION
NARANJA = (0, 165, 255)    # tags de ORDEN
ROJO = (0, 0, 255)         # ID que no esta en la tabla

# ---- Camara (con la imagen girada 180 grados) ----
cam = Picamera2()
cam.configure(cam.create_preview_configuration(
    main={"format": "RGB888", "size": (640, 480)},
    transform=Transform(hflip=1, vflip=1)))
cam.start()

# ---- Detectores (probamos las dos familias) ----
familias = {
    "AprilTag 36h11": cv2.aruco.DICT_APRILTAG_36h11,
    "ArUco 6x6": cv2.aruco.DICT_6X6_250,
}
detectores = {}
for nombre, diccionario in familias.items():
    detectores[nombre] = cv2.aruco.ArucoDetector(
        cv2.aruco.getPredefinedDictionary(diccionario),
        cv2.aruco.DetectorParameters())

anteriores = set()

def generar_frames():
    global anteriores
    while True:
        frame = cam.capture_array()
        gris = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        lista = []

        for nombre_familia, det in detectores.items():
            esquinas, ids, _ = det.detectMarkers(gris)
            if ids is None:
                continue
            for esq, id_tag in zip(esquinas, ids.flatten()):
                id_tag = int(id_tag)
                if id_tag in TAGS:
                    nombre_tag, tipo = TAGS[id_tag]
                    color = VERDE if tipo == "IDENTIFICACION" else NARANJA
                    texto = "ID " + str(id_tag) + ": " + nombre_tag + " [" + tipo + "]"
                else:
                    color = ROJO
                    texto = "ID " + str(id_tag) + ": no esta en la tabla"

                # Recuadro e ID sobre el tag
                puntos = esq.reshape(4, 2).astype(int)
                cv2.polylines(frame, [puntos.reshape(-1, 1, 2)], True, color, 3)
                x, y = puntos[0]
                cv2.putText(frame, "ID " + str(id_tag), (int(x), max(int(y) - 10, 20)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)

                lista.append((id_tag, texto, color))

        # Lista de tags visibles arriba a la izquierda
        y_texto = 25
        for id_tag, texto, color in lista:
            cv2.putText(frame, texto, (10, y_texto),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
            y_texto += 25

        # Avisa en la terminal solo cuando cambian los tags visibles
        actuales = set(t[0] for t in lista)
        if actuales != anteriores:
            for id_tag in sorted(actuales - anteriores):
                print("Tag detectado:", id_tag, TAGS.get(id_tag, ("desconocido", ""))[0])
            anteriores = actuales

        ok, buffer = cv2.imencode(".jpg", frame)
        if not ok:
            continue
        yield (b"--frame\r\nContent-Type: image/jpeg\r\n\r\n"
               + buffer.tobytes() + b"\r\n")

@app.route("/")
def video():
    return Response(generar_frames(),
                    mimetype="multipart/x-mixed-replace; boundary=frame")

app.run(host="0.0.0.0", port=8000)