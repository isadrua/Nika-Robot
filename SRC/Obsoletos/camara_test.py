from picamera2 import Picamera2
import time

cam = Picamera2()
cam.configure(cam.create_still_configuration())
cam.start()
time.sleep(2)
cam.capture_file("foto_python.jpg")
cam.stop()
print("Listo, foto guardada")