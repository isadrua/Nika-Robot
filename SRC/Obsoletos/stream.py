from flask import Flask, Response
from picamera2 import Picamera2
import cv2

app = Flask(__name__)

cam = Picamera2()
cam.configure(cam.create_preview_configuration(
    main={"format": "RGB888", "size": (640, 480)}))
cam.start()

# Detector de QR normales
detector_qr = cv2.QRCodeDetector()

# Detectores de marcadores (probamos las dos familias)
familias = {
    "AprilTag 36h11": cv2.aruco.DICT_APRILTAG_36h11,
    "ArUco 6x6": cv2.aruco.DICT_6X6_250,
}
detectores = {}
for nombre, diccionario in familias.items():
    detectores[nombre] = cv2.aruco.ArucoDetector(
        cv2.aruco.getPredefinedDictionary(diccionario),
        cv2.aruco.DetectorParameters())

def generar_frames():
    while True:
        frame = cam.capture_array()
        gris = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        linea = 30

        # Marcadores AprilTag / ArUco
        for nombre, det in detectores.items():
            esquinas, ids, _ = det.detectMarkers(gris)
            if ids is not None:
                cv2.aruco.drawDetectedMarkers(frame, esquinas, ids)
                texto = nombre + " ID: " + str(ids.flatten().tolist())
                cv2.putText(frame, texto, (10, linea),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                linea += 30

        # QR normales
        texto_qr, puntos, _ = detector_qr.detectAndDecode(frame)
        if puntos is not None and texto_qr:
            puntos = puntos.astype(int).reshape(-1, 1, 2)
            cv2.polylines(frame, [puntos], True, (255, 0, 0), 3)
            cv2.putText(frame, "QR: " + texto_qr, (10, linea),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 0, 0), 2)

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