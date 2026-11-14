"""Reproduce un video local con la vision de Nika, sin iniciar hardware.

No importa main, decisiones, movimiento, GPIO ni comunicacion. La salida permite
revisar una grabacion antes de probar cambios en el robot.
"""
import argparse
import csv
from pathlib import Path
import time

import cv2

from config import TAMANO_IMAGEN
from memoria import mem
import vision
import vision_obstaculos


def argumentos():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("video", type=Path, help="Grabacion local con relacion 4:3")
    parser.add_argument("--salida", type=Path, help="Video anotado .mp4 o .avi a 800 x 600")
    parser.add_argument("--csv", type=Path, help="Medidas y motivo de deteccion por fotograma")
    parser.add_argument("--calibrar-suelo-frames", type=int, default=0, metavar="N",
                        help="Aprender suelo en los primeros N frames, solo con carril confirmado; "
                             "esos frames deben mostrar el camino libre (por defecto: 0)")
    args = parser.parse_args()
    if args.calibrar_suelo_frames < 0:
        parser.error("--calibrar-suelo-frames debe ser cero o positivo")
    if not args.video.is_file():
        parser.error("No existe el archivo de entrada: %s" % args.video)
    rutas = [args.video.resolve()]
    for destino in (args.salida, args.csv):
        if destino is None:
            continue
        if destino.resolve() in rutas:
            parser.error("La entrada, el video de salida y el CSV deben tener rutas diferentes")
        rutas.append(destino.resolve())
        if destino.exists():
            parser.error("La salida ya existe; elige otro nombre: %s" % destino)
        if not destino.parent.is_dir():
            parser.error("No existe la carpeta de salida: %s" % destino.parent)
    if args.salida and args.salida.suffix.lower() not in (".mp4", ".avi"):
        parser.error("--salida debe terminar en .mp4 o .avi")
    return parser, args


def analizar(args):
    captura = cv2.VideoCapture(str(args.video))
    escritor = None
    archivo_csv = None
    try:
        if not captura.isOpened():
            raise ValueError("OpenCV no pudo abrir la grabacion")
        fps_video = float(captura.get(cv2.CAP_PROP_FPS))
        if not 0 < fps_video < 1000:
            fps_video = 20.0
            print("El video no declara FPS validos: la salida usara 20 FPS")
        total_declarado = max(0, int(captura.get(cv2.CAP_PROP_FRAME_COUNT)))
        if args.salida:
            codec = "mp4v" if args.salida.suffix.lower() == ".mp4" else "MJPG"
            escritor = cv2.VideoWriter(str(args.salida), cv2.VideoWriter_fourcc(*codec),
                                       fps_video, TAMANO_IMAGEN)
            if not escritor.isOpened():
                raise ValueError("No se pudo crear el video; revisa ruta y codec %s" % codec)
        columnas = ("frame", "segundos_video", "carril", "lineas", "error_px", "rumbo_px",
                    "confianza_carril", "motivo_carril", "obst_eval", "obst_frac", "obst_cm",
                    "obstaculo_confirmado", "vision_ms")
        registro = None
        if args.csv:
            archivo_csv = args.csv.open("w", newline="", encoding="utf-8")
            registro = csv.DictWriter(archivo_csv, fieldnames=columnas)
            registro.writeheader()
        mem.reiniciar()
        mem.estado = "NAVEGANDO"  # Solo contexto de vision: no se ejecuta el control.
        n_frames = n_validos = 0
        segundos_vision = 0.0
        while True:
            disponible, frame = captura.read()
            if not disponible:
                break
            alto, ancho = frame.shape[:2]
            if abs(ancho / float(alto) - 4.0 / 3.0) > 0.01:
                raise ValueError("El frame %d tiene formato %dx%d; se requiere 4:3 sin recortar" %
                                 (n_frames + 1, ancho, alto))
            inicio = time.perf_counter()
            dibujado, info = vision.procesar(frame,
                                            calibrar_suelo=n_frames < args.calibrar_suelo_frames)
            duracion = time.perf_counter() - inicio
            segundos_vision += duracion
            vision_obstaculos.actualizar_obstaculo(info)
            mem.ultimo_info = info
            n_frames += 1
            n_validos += bool(info["carril"])
            if escritor is not None:
                escritor.write(dibujado)
            if registro is not None:
                registro.writerow({"frame": n_frames,
                                    "segundos_video": round((n_frames - 1) / fps_video, 4),
                                    **{k: info[k] for k in columnas if k in info},
                                    "error_px": round(info["error"], 3),
                                    "rumbo_px": round(info["rumbo"], 3),
                                    "obstaculo_confirmado": mem.obstaculo,
                                    "vision_ms": round(duracion * 1000.0, 3)})
        if n_frames == 0:
            raise ValueError("El archivo no contiene fotogramas decodificables")
        if total_declarado and n_frames < total_declarado - 1:
            raise ValueError("Lectura interrumpida: se decodificaron %d de %d frames declarados; "
                             "las salidas contienen solo ese tramo" % (n_frames, total_declarado))
        print("Frames: %d | carril confirmado: %d (%.1f%%) | vision: %.1f FPS (%.1f ms/frame)" %
              (n_frames, n_validos, 100.0 * n_validos / n_frames,
               n_frames / max(segundos_vision, 1e-9), 1000.0 * segundos_vision / n_frames))
        if mem.ref_suelo is None:
            print("Suelo sin calibrar: este recorrido no evalua obstaculos. "
                  "Para evaluarlos, usa --calibrar-suelo-frames N con un inicio de camino libre.")
        print("Reproduccion de vision completada; no se enviaron ordenes a motores.")
    finally:
        captura.release()
        if escritor is not None:
            escritor.release()
        if archivo_csv is not None:
            archivo_csv.close()


def main():
    parser, args = argumentos()
    try:
        analizar(args)
    except (ValueError, OSError, cv2.error) as error:
        parser.exit(1, "Error: %s\n" % error)


if __name__ == "__main__":
    main()
