from picamera2 import Picamera2
import cv2

cam = Picamera2()
cam.configure(cam.create_preview_configuration(
    main={"format": "RGB888", "size": (640, 480)}))
cam.start()

detector = cv2.QRCodeDetector()
ultimo = ""

print("Buscando QR... (Ctrl + C para salir)")
while True:
    frame = cam.capture_array()
    texto, puntos, _ = detector.detectAndDecode(frame)
    if texto and texto != ultimo:
        print("QR detectado:", texto)
        ultimo = texto