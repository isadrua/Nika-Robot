# Nika: cámara 800 × 600 y selección estructural de pista

Esta versión conserva la organización modular y cambia la captura y el análisis a **800 × 600**. Los ajustes históricos de 640 × 480 se convierten mediante `px_x`, `px_y` y `area_px` en `config.py`: longitudes ×1,25, superficies ×1,5625 y ganancias por píxel ÷1,25. Los centímetros, velocidades porcentuales y tiempos conservan su significado físico. Los tags también se miden en píxeles de 800 × 600.

## Por qué los objetos externos desviaban a Nika

La selección anterior elegía manchas por franja y podía combinar objetos distintos como si fueran líneas. Aceptaba un carril con dos franjas y, cuando fallaba el filtro, volvía a promediar todas las manchas rojas y azules. Algunos intentos también modificaban la separación aprendida antes de validar el resultado completo. Finalmente, las máscaras de todos esos colores se excluían del detector de obstáculos.

## Qué cambió

- `seguimiento_carril.py` propone parejas de líneas por color y busca una trayectoria continua entre franjas. Comprueba posición temporal, grosor, separación y perspectiva; permite curvas mediante continuidad local.
- La adquisición exige al menos cinco franjas, cuatro parejas rojo/azul y tres fotogramas compatibles. Necesita apoyo en la zona próxima y extensión vertical; un par corto o una sola línea sin historial no inicia el seguimiento.
- Una línea visible puede prolongar un modelo confirmado durante un máximo de ocho fotogramas sin suficientes parejas, usando la separación aprendida y corregida por perspectiva.
- Los intentos rechazados no enseñan una nueva separación ni un nuevo grosor. La búsqueda y el giro intencional del tag 13 permiten adquirir otro tramo con confirmación.
- No hay rescate mediante el promedio de todas las manchas. Una detección ambigua se rechaza.
- Al perder un carril fiable durante navegación normal, Nika frena en ese fotograma; posteriormente pasa al estado de búsqueda existente. El giro intencional del tag 13 conserva su maniobra programada.
- Para detectar obstáculos, se excluyen solo los píxeles seleccionados como líneas de pista y los tags. Los objetos rojos o azules dentro del corredor siguen participando en la comparación con el suelo.

Los parámetros `CARRIL_*`, `SALTO_MAX_PX`, `PRIOR_FRAMES_MAX`, los colores HSV y las calibraciones están en `config.py`. Se retiraron los antiguos ajustes de rescate y promedio sin validación. Una escena con demasiadas parejas plausibles se rechaza, sin preferir candidatos por orden de aparición. Las parejas concéntricas con separaciones distintas también cuentan como ambiguas. El aprendizaje del grosor baja más rápido de lo que sube para limitar la deriva causada por objetos pegados.

## Calibración en la Raspberry

La conversión conserva la geometría **solo si se mantienen la posición, inclinación y campo de visión de la cámara**. La IMX219 puede escoger un modo de sensor o recorte diferente; `camara.py` imprime el modo y verifica que la salida negociada sea 800 × 600.

Los puntos equivalentes de calibración son:

| Ajuste | Antes, 640 × 480 | Ahora, 800 × 600 |
| --- | ---: | ---: |
| Base de objeto a 30 cm | Fila 240 | Fila 300 |
| Base de objeto a 15 cm | Fila 337 | Fila 421,25 |
| Tag de meta a la distancia de parada | 70 px | 87,5 px |

Estas cifras son conversiones de la configuración recibida, no mediciones nuevas. Comprueba con objetos a 30 y 15 cm las filas donde tocan el suelo y actualiza `CAL_DIST` si difieren. Verifica también `TAG_PX_A_PARAR` a `PARAR_A_CM`. Calibra el color del suelo con el corredor libre. Si se cambia la posición o el campo de visión, repite las mediciones físicas.

Mantén las dependencias de Raspberry del proyecto original, incluyendo Picamera2/libcamera, GPIO, I2C, Flask, NumPy y una versión de OpenCV con `cv2.aruco.ArucoDetector`. Desde la carpeta `nika_modular`:

```bash
python3 main.py
```

La web sigue en `http://IP_DE_LA_RASPBERRY:8000`. Empieza la comprobación con las ruedas elevadas y luego a baja velocidad en la pista, observando curvas, oclusiones y distractores rojos/azules fuera y dentro del corredor.

## Pruebas sin hardware

La suite sintética no abre cámara, GPIO ni I2C y no envía movimiento:

```bash
python3 -m unittest discover -s tests -v
```

Para analizar una grabación local 4:3 usando el mismo procesamiento de visión:

```bash
python3 analizar_video.py prueba.mp4 --salida revisado.mp4 --csv medidas.csv
```

Las salidas no deben existir previamente ni compartir ruta con la entrada. El video anotado usa 800 × 600. El CSV incluye validez del carril, motivo de rechazo, desviación, rumbo, fracción de soporte y medidas de obstáculos. Los FPS impresos miden el procesamiento de visión en el equipo que ejecuta la herramienta, sin captura física ni transmisión web.

La referencia del suelo no se aprende por defecto. Para evaluar también obstáculos, graba el inicio con el camino libre y solicita una ventana suficiente para confirmar el carril:

```bash
python3 analizar_video.py prueba.mp4 --salida revisado.mp4 --csv medidas.csv --calibrar-suelo-frames 20
```

La herramienta ejecuta visión y confirmación de obstáculos; no simula la máquina de estados, los comandos de navegación ni la dinámica del robot.

## Límites de la validación

Las pruebas sintéticas verifican regresiones y contratos de geometría. No equivalen a una prueba con la IMX219 ni prueban que toda escena real quede resuelta. La continuidad y la perspectiva reducen las confusiones de color, pero un objeto que reproduzca la geometría visual de una pista puede seguir siendo ambiguo con una sola cámara. Grabar los casos problemáticos permite ajustar los umbrales con evidencia de la pista real. Comprueba también los FPS en la Raspberry: 800 × 600 contiene un 56,25 % más de píxeles que 640 × 480.
