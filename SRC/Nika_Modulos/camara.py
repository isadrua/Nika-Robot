"""
camara.py  -  LA CAMARA Y SU GEOMETRIA
=======================================
1) Enciende la camara IMX219 y entrega un frame (imagen) cada vez que se le pide.
2) Convierte entre "fila de la imagen" y "distancia en cm en el suelo" usando las dos medidas
   de calibracion CAL_DIST del config.py (la perspectiva del suelo).
"""
import time

from config import TAMANO_CAPTURA, CAL_DIST, BLOQUEAR_EXPOSICION, px_y

cam = None


def iniciar():
    """Enciende la camara. Se llama una sola vez desde main.py."""
    global cam
    # Las dependencias de Raspberry solo se cargan al iniciar la camara.
    from picamera2 import Picamera2
    from libcamera import Transform

    cam = Picamera2()
    cam.configure(cam.create_preview_configuration(
        main={"format": "RGB888", "size": TAMANO_CAPTURA},
        transform=Transform(hflip=0, vflip=0)))
    configuracion = cam.camera_configuration()
    real = tuple(configuracion["main"]["size"])
    if real != TAMANO_CAPTURA:
        raise RuntimeError("La camara negocio %s; se esperaba %s" % (real, TAMANO_CAPTURA))
    cam.start()
    try:   # avisa que modo del sensor eligio la camara (si cambia, cambia el campo de vision)
        print("Camara: captura", TAMANO_CAPTURA, "| sensor", cam.camera_configuration().get("sensor"))
    except Exception:
        pass
    if BLOQUEAR_EXPOSICION:
        bloquear_exposicion()


def bloquear_exposicion():
    """Deja FIJAS la exposicion, la ganancia y el balance de blancos con lo que la camara eligio
    ahora. Asi el color del suelo y de las lineas no cambia de una curva a otra por la
    auto-exposicion. Hazlo con la pista bien iluminada y Nika sobre ella."""
    try:
        time.sleep(1.5)                                  # deja que la auto-exposicion se asiente
        md = cam.capture_metadata()
        cam.set_controls({"AeEnable": False, "AwbEnable": False,
                          "ExposureTime": md["ExposureTime"], "AnalogueGain": md["AnalogueGain"],
                          "ColourGains": md["ColourGains"]})
        return "Exposicion bloqueada: %d us, ganancia %.2f" % (md["ExposureTime"], md["AnalogueGain"])
    except Exception as e:
        return "No pude bloquear la exposicion: %s" % e


def liberar_exposicion():
    """Vuelve a la auto-exposicion y al balance de blancos automatico."""
    try:
        cam.set_controls({"AeEnable": True, "AwbEnable": True})
        return "Exposicion automatica"
    except Exception as e:
        return "No pude liberar la exposicion: %s" % e


def capturar():
    """Devuelve el frame actual a tamano TAMANO_CAPTURA (imagen de numpy)."""
    return cam.capture_array()


# ---------- Perspectiva del suelo: fila de la imagen <-> distancia en cm ----------
(_y1, _d1), (_y2, _d2) = CAL_DIST
HORIZ_Y = (_d2 * _y2 - _d1 * _y1) / (_d2 - _d1)     # fila del "horizonte"
K_DIST = _d1 * (_y1 - HORIZ_Y)                      # distancia = K_DIST / (fila - HORIZ_Y)


def fila_a_cm(fila):
    if fila <= HORIZ_Y + max(px_y(1), 1):
        return 999.0
    return K_DIST / (fila - HORIZ_Y)


def cm_a_fila(cm):
    return int(HORIZ_Y + K_DIST / max(cm, 1.0))
