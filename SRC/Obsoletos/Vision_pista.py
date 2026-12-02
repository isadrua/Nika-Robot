from flask import Flask, Response
from picamera2 import Picamera2
from libcamera import Transform
import cv2
import numpy as np

app = Flask(__name__)

# ---------- AJUSTES (los puedes cambiar) ----------
DEPURAR = False        # True = muestra solo los pixeles rojos y amarillos detectados
AREA_MINIMA = 300      # ignora manchas mas pequenas que esto
FRANJAS = 8            # en cuantas franjas horizontales se mide el carril
ZONA_INICIO = 0.4      # 0.4 = ignora el 40% de arriba de la imagen

# Rangos de color en HSV: (minimo, maximo)
ROJO_1 = (np.array([0, 120, 70]), np.array([10, 255, 255]))
ROJO_2 = (np.array([170, 120, 70]), np.array([180, 255, 255]))
AMARILLO = (np.array([20, 100, 100]), np.array([35, 255, 255]))

# Colores para dibujar (formato BGR)
C_ROJO = (0, 0, 255)
C_AMARILLO = (0, 255, 255)
C_VERDE = (0, 255, 0)
C_AZUL = (255, 0, 0)

# ---------- Camara (imagen girada 180 grados) ----------
cam = Picamera2()
cam.configure(cam.create_preview_configuration(
    main={"format": "RGB888", "size": (640, 480)},
    transform=Transform(hflip=1, vflip=1)))
cam.start()

kernel = np.ones((5, 5), np.uint8)
fuente = cv2.FONT_HERSHEY_SIMPLEX

def limpiar(mascara):
    # Quita puntitos sueltos y rellena huecos pequenos
    mascara = cv2.morphologyEx(mascara, cv2.MORPH_OPEN, kernel)
    mascara = cv2.morphologyEx(mascara, cv2.MORPH_CLOSE, kernel)
    return mascara

def centro_x(mascara, y1, y2):
    # Posicion horizontal media del color dentro de una franja
    franja = mascara[y1:y2, :]
    m = cv2.moments(franja, binaryImage=True)
    if m["m00"] < 50:
        return None
    return int(m["m10"] / m["m00"])

def generar_frames():
    while True:
        frame = cam.capture_array()
        alto, ancho = frame.shape[:2]
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # Mascaras de color
        rojo = cv2.inRange(hsv, *ROJO_1) | cv2.inRange(hsv, *ROJO_2)
        amarillo = cv2.inRange(hsv, *AMARILLO)
        rojo = limpiar(rojo)
        amarillo = limpiar(amarillo)

        if DEPURAR:
            frame = cv2.bitwise_and(frame, frame, mask=cv2.bitwise_or(rojo, amarillo))

        # Contorno y nombre de cada linea
        for mascara, color, nombre in ((rojo, C_ROJO, "Linea roja"),
                                       (amarillo, C_AMARILLO, "Linea amarilla")):
            contornos, _ = cv2.findContours(
                mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for c in contornos:
                if cv2.contourArea(c) < AREA_MINIMA:
                    continue
                cv2.drawContours(frame, [c], -1, color, 3)
                x, y, w, h = cv2.boundingRect(c)
                cv2.putText(frame, nombre, (x, max(y - 8, 20)), fuente, 0.6, color, 2)

        # Medir el carril por franjas (de arriba hacia abajo)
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

        # Linea de referencia: centro de la imagen
        cv2.line(frame, (ancho // 2, alto - 40), (ancho // 2, alto), (255, 255, 255), 2)

        if len(centros) >= 2:
            # Carril rellenado en verde transparente
            poligono = np.array(izq + der[::-1], np.int32)
            capa = frame.copy()
            cv2.fillPoly(capa, [poligono], C_VERDE)
            frame = cv2.addWeighted(capa, 0.3, frame, 0.7, 0)

            # Linea central del carril
            cv2.polylines(frame, [np.array(centros, np.int32)], False, C_AZUL, 3)
            for punto in centros:
                cv2.circle(frame, punto, 5, C_AZUL, -1)

            # Desvio medido en la franja mas cercana al robot
            desvio = centros[-1][0] - ancho // 2
            if abs(desvio) < 20:
                lado = "centrado"
            elif desvio > 0:
                lado = "carril a la DERECHA"
            else:
                lado = "carril a la IZQUIERDA"
            cv2.putText(frame, "Carril detectado - " + lado + " (" + str(desvio) + " px)",
                        (10, 30), fuente, 0.6, C_VERDE, 2)
        else:
            cv2.putText(frame, "Carril NO detectado", (10, 30), fuente, 0.7, C_ROJO, 2)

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