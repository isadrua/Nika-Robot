"""
config.py  -  TODOS LOS AJUSTES Y CONSTANTES DE NIKA
=====================================================
Aqui NO hay logica, solo numeros y tablas. Si quieres cambiar como se comporta Nika
(velocidades, sensibilidad, distancias...) casi siempre solo tienes que tocar ESTE archivo.
Los demas modulos hacen:   import config   (o   from config import ...)
"""
import cv2
import numpy as np

# =====================================================================
#  AJUSTES (los puedes cambiar)
# =====================================================================
# --- Vision del carril ---
DEPURAR = False            # True = muestra solo los pixeles rojos y azules
AREA_MINIMA = 300          # ignora manchas de color mas pequenas que esto
FILTRAR_BLOQUES = False     # True = ignora lo que sea un BLOQUE grueso de color (robot azul, cajas, etc.). Las lineas de la pista son delgadas
GROSOR_MAX_PX = 40         # ancho maximo (px) que puede tener una linea de la pista. Mas grueso que esto = no es linea, se ignora
AREA_MIN_ANALISIS = 0    # borra manchas rojas/azules mas pequenas que esto (px) antes de analizar el carril. 0 = no borrar
LARGO_MIN_PX = 0          # una linea de la pista es LARGA: manchas rojas/azules con menos de este largo (px) se ignoran. 0 = no revisar
FILTRAR_FUERA_DE_PISTA = False  # True = el azul solo se acepta cerca de donde estaba la linea azul, y el rojo cerca de donde estaba la roja (frame anterior)
COMPUERTA_MARGEN_REL = 0.35    # cuanto se deja pasar a cada lado de CADA linea, como fraccion del ancho del carril (menos = mas estricto). Era 0.20: con pocos FPS o al corregir, la pista se mueve mas que eso entre frames y la compuerta la borraba
COMPUERTA_MARGEN_MIN_PX = 25   # margen minimo (px) a cada lado de cada linea
COMPUERTA_MARGEN_CURVA = 1.6   # en modo curva el margen se multiplica por esto (la pista se mueve mas entre frames y la franja esperada no sigue la curva)
COMPUERTA_DENTRO_MIN = 0.45    # una mancha solo se acepta si al menos esta fraccion de ella cae dentro de la franja de su linea (si solo asoma un poco, es un objeto pegado y se borra completa)
RESCATE_SIN_COMPUERTA = True   # True = si con la compuerta no se ve el carril, se reintenta EN EL MISMO FRAME sin compuerta (en vez de quedar ciego varios frames)
SEMI_RECHAZOS_REAPRENDER = 12  # si la separacion roja-azul medida es 'rara' tantos frames seguidos en una franja, se olvida la aprendida y se reaprende (evita quedar atrapado con un valor malo)
SEPARACION_TOL = 0       # si la distancia azul-roja difiere de la aprendida en mas de esta fraccion, una de las dos NO es de la pista y esa franja se salta. 0 = no revisar
COMPUERTA_FRAMES_PERDIDO = 2   # si pierde el carril tantos frames seguidos, olvida la zona y vuelve a buscar en toda la imagen. DEBE ser MENOR que FRAMES_PERDIDO: si no, Nika se rinde (BUSCANDO) en el mismo frame en que la compuerta se abre
FRANJAS = 10               # franjas horizontales para medir el carril
ZONA_INICIO = 0.30         # ignora el 30% de arriba de la imagen
ROJA_A_LA_DERECHA = True   # True = la roja de MI carril esta a la derecha de la azul (la roja del otro carril se ignora)
ROJA_MARGEN_IZQ_PX = 60    # sin ver la azul, solo cuenta la roja que esta a la derecha de (centro de la imagen - esto)

# --- Filtro de AGENTES EXTERNOS (medias rojas, zapatos azules... fuera de la pista) ---
# No borra pixeles: en cada franja separa lo rojo y lo azul en GRUPOS y elige cuales son las lineas
# de MI carril (la azul con la roja inmediatamente a su derecha, a la separacion aprendida).
# Lo que queda fuera de ese par (o pegado hacia afuera) se ignora. Si el filtro deja a Nika sin
# carril, se reintenta en el mismo frame a la manera antigua, asi que nunca ve menos que antes.
FILTRO_AGENTES = True      # False = como la version antigua (promedia TODO lo rojo y TODO lo azul)
FILTRO_FALLBACK = True     # True = si con el filtro no hay carril, reintenta sin el en el mismo frame
CLUSTER_GAP_PX = 4         # columnas vacias que separan dos grupos de color distintos
ANCHO_LINEA_TOL = 2.0      # un grupo mas ancho que esto x el ancho aprendido de la linea = linea + objeto pegado (se usa solo el borde de la linea)
SEP_PAR_TOL = 0.6          # el par azul-roja debe tener la separacion aprendida (+-esta fraccion); si no, no son las dos lineas
SEP_PAR_TOL_PEGADO = 0.12  # igual, pero cuando uno de los dos grupos es anormalmente ancho (objeto pegado o suelto): mucho mas estricto
SALTO_MAX_PX = 90          # con una sola linea visible, se queda con el grupo mas cercano al frame anterior (max. este salto)
PRIOR_FRAMES_MAX = 8       # frames sin carril antes de olvidar donde estaban las lineas

# --- Suelo: re-aprendizaje automatico (evita tener que pulsar 'Calibrar suelo' a mano) ---
# Mientras navega y el camino esta claramente libre, el color de referencia del suelo se va
# corrigiendo poco a poco hacia el que ve ahora (la luz cambia de una curva a otra). NO aprende
# nada si hay algo raro delante, asi que un obstaculo nunca se 'aprende' como suelo.
AUTO_RECALIBRAR_SUELO = True
AUTO_SUELO_CADA_S = 1.0    # cada cuantos segundos se corrige
AUTO_SUELO_ALFA = 0.25     # cuanto se acerca al color actual en cada correccion (0.25 = 25%)
AUTO_SUELO_MAX_MALO = 0.05 # solo corrige si menos de esta fraccion de la zona vigilada difiere del suelo
AUTO_SUELO_MAX_SALTO = 20  # ni aun asi acepta un cambio de color mayor que esto de una sola vez (Lab)
BLOQUEAR_EXPOSICION = False  # True = al arrancar fija exposicion y balance de blancos (el color no cambia de una curva a otra)

# --- Curvas ---
IGNORAR_AZUL_EN_CURVA = True   # en una curva ignora la linea azul (interna) y se guia solo por la roja
CURVA_ENTRAR_PX = 30       # si la curva (rumbo) pasa de esto, es una curva
CURVA_SALIR_PX = 15        # si la curva baja de esto, ya es recta
CURVA_FRAMES_ENTRAR = 3    # frames seguidos para entrar en modo curva
CURVA_FRAMES_SALIR = 8     # frames seguidos de recta para salir del modo curva
ABRIR_CURVA_PX = 45        # cuanto se abre la curva hacia afuera (px). 0 = no se abre. Era 30. En una curva a la IZQUIERDA 'afuera' es hacia la ROJA; en una a la derecha, hacia la azul
CURVA_SESGO_ROJA_PX = 0    # empuje EXTRA hacia la linea roja en cualquier curva (px). Util si quieres ir pegado a la roja tambien en curvas a la derecha. Negativo = se aleja de la roja
CURVA_PERDIDA_S = 1.2      # si pierde las lineas en una curva, sigue girando este tiempo antes de buscar
COMPENSAR_CENTRO = False    # True = mide el desvio en el CENTRO FISICO del robot (no en lo que ve la camara)
CENTRO_A_FRENTE_CM = 12    # distancia del centro fisico del robot a su frente (cm)  <-- MEDIR
ANCHO_CARRIL_CM = 33       # distancia entre la linea roja y la azul = ancho de tu carril (cm)  <-- MEDIR
FRANJAS_AJUSTE = 4         # cuantas franjas cercanas usa para proyectar el carril hacia el centro del robot
ANCHO_MIN_PX = 40          # separacion minima entre roja y azul para creer que son las dos lineas
MIN_PX_UNA_LINEA = 120     # pixeles minimos para seguir el carril con UNA sola linea
MASA_MIN_PX = 50           # pixeles minimos de color en una franja para creer que hay una linea (antes escrito a mano en el codigo)
SEMI_MIN_PX = 5            # semi-separacion minima (px) para fiarse de la separacion aprendida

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

# --- Obstaculos: distancia estimada con la perspectiva del suelo ---
# Dos medidas de TU robot: (fila de la imagen donde toca el suelo un objeto, distancia en cm).
# Pon una caja a 30 cm y otra a 15 cm, mira en que fila de la imagen (0 arriba, 480 abajo)
# queda su base, y escribe aqui esos dos pares. Estos valores son aproximados.
# Para BAJAR la linea de 15 cm sube el segundo numero de la fila (337); para SUBIRLA, bajalo.
CAL_DIST = ((240, 30.0), (337, 15.0))   # filas medidas en una imagen de 640x480 (se escalan solas a TAMANO_IMAGEN)
OBST_VER_CM = 40           # desde que distancia empieza a mirar (solo para mostrar la distancia)
OBST_STOP_CM = 15          # FRENA si un obstaculo esta a esta distancia o menos
OBST_UMBRAL = 40           # diferencia de color (Lab) para decir "esto no es suelo"
OBST_FRACCION = 0.12       # fraccion de la franja de peligro ocupada por algo que no es suelo
OBST_FILA_MIN_PX = 12      # pixeles que debe tener una fila para contarla como obstaculo
OBST_BANDA_MIN_PX = 400    # pixeles minimos de la zona vigilada para evaluar obstaculos (area)
OBST_PELIGRO_MIN_PX = 200  # pixeles minimos de la franja de peligro para medir la fraccion (area)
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
META_VENTANA = 10          # para reconocer la meta se miran los ultimos N frames (el tag parpadea con el robot en movimiento)
META_MIN_VISTAS = 2        # basta verla en este numero de esos frames (no tienen que ser seguidos) para reconocerla
META_PERDIDA_RATIO = 0.5   # si la meta desaparece habiendola visto al menos a esta fraccion de TAG_PX_A_PARAR, cuenta como llegada

# --- Comunicacion ---
TELEMETRIA_S = 0.2         # cada cuanto se leen los encoders
FALLOS_COMUNICACION = 5    # lecturas fallidas seguidas para dar por perdida a la ESP32

# --- Tag 13: INDICACION OBLIGATORIA de desvio ---
# Al confirmar el tag 13: si la orden es ir a las estaciones de DESCARGA 3 o 4, Nika DEBE girar a la
# izquierda (aunque pierda el carril un momento). Si la orden es cualquier otra, sigue derecho.
TAG_INDICACION = 13
TAG13_IZQUIERDA_ESTACIONES = (4, 5)  # estaciones (descarga 3 y 4) para las que el 13 manda girar a la izquierda
TAG13_PX_GIRAR = 0         # tamano (px) del tag 13 al que EMPIEZA el giro (lo ves en el video como 'tam xx px'). 0 = gira apenas lo confirma  <-- CALIBRAR
TAG13_PERDIDA_RATIO = 0.5  # si el tag 13 desaparece (sale de la imagen) habiendo llegado a esta fraccion de TAG13_PX_GIRAR, gira igual
TAG13_AVANCE = 40          # velocidad mientras gira (0 = gira en el lugar; con avance, TAG13_GIRO no debe pasar de AVANCE-5)
TAG13_GIRO = 35            # fuerza del giro a la izquierda (%)
TAG13_GIRO_MIN_S = 1.0     # el giro dura AL MENOS esto, ignorando el carril (evita volver a enganchar el carril viejo)  <-- CALIBRAR
TAG13_GIRO_MAX_S = 4.0     # si en este tiempo no encuentra el carril, deja de girar a ciegas y pasa a buscarlo (primero a la izquierda)
TAG13_FRAMES_OK = 5        # frames seguidos viendo un carril centrado para dar el giro por terminado
TAG13_ERROR_OK_PX = 120    # el carril nuevo cuenta si su desvio es menor que esto (px)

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
    13: ("Indicacion: descargas 3 y 4 a la izquierda", "INDICACION"),   # OBLIGATORIO: ver TAG_INDICACION abajo
}
# Cada orden apunta al tag de la estacion donde hay que llegar
# Estaciones: 0-1 = carga 1-2 | 2-3 = descarga 1-2 | 4-5 = descarga 3-4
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

# =====================================================================
#  Camara, colores de la pista y herramientas de dibujo
# =====================================================================
TAMANO_CAPTURA = (960, 720)  # (ancho, alto) con que la camara CAPTURA. Mas grande = ve tags mas lejos. Prueba (640, 480), (960, 720), (1280, 960)
TAMANO_IMAGEN = (960, 720)   # tamano con que se ANALIZAN lineas, obstaculos y tags (4:3). Puede ser igual a TAMANO_CAPTURA.
                             # Los ajustes en px de este archivo estan escritos para REF_ANCHO (640) y se escalan SOLOS (ver el final del archivo).
REF_ANCHO = 640              # ancho de la imagen en que estan escritos TODOS los ajustes en pixeles (NO lo cambies)
TAMANO_VIDEO_WEB = (640, 480)  # tamano del video que se envia a la pagina. Mas chico = menos carga para la Raspberry. Usa (960, 720) para verlo nitido
I2C_BUS = 1                  # /dev/i2c-1 en la Raspberry
PUERTO_WEB = 8000            # la pagina de Nika se abre en  http://IP_DE_LA_RASPBERRY:8000

# Rangos de color en HSV (H, S, V). El rojo da la vuelta en H, por eso tiene dos rangos.
ROJO_1 = (np.array([0, 120, 70]), np.array([10, 255, 255]))
ROJO_2 = (np.array([170, 120, 70]), np.array([180, 255, 255]))
AZUL_CLARO = (np.array([92, 110, 90]), np.array([112, 255, 255]))   # azul claro fuerte (H de 92 a 112)

KERNEL = np.ones((5, 5), np.uint8)       # "pincel" de 5x5 (a 640) para limpiar ruido en las mascaras; se agranda solo con la resolucion
FUENTE = cv2.FONT_HERSHEY_SIMPLEX        # letra para escribir textos sobre el video
C_MAGENTA = (255, 0, 255)
C_AMARILLO = (0, 255, 255)


# =====================================================================
#  ESCALADO AUTOMATICO A LA RESOLUCION DE ANALISIS   (no hace falta editarlo)
# =====================================================================
# TODOS los ajustes en pixeles de arriba estan escritos para una imagen de REF_ANCHO = 640 px de ancho
# ("unidades de referencia"), asi que tus calibraciones siguen valiendo. Aqui se convierten solos a la
# resolucion real (TAMANO_IMAGEN). Regla:
#   largos / anchos / filas ........ x ESC        (ESC = ancho_real / 640; a 960 -> 1.5)
#   areas / conteos de pixeles ..... x ESC al cuadrado   (a 960 -> 2.25)
#   el "pincel" KERNEL ............. 5 px a 640 -> 7 px a 960
# Lo que sale de la vision hacia el control (error, rumbo, tamano de los tags) se devuelve SIEMPRE en
# unidades de 640, por eso ZONA_MUERTA_PX, las ganancias, CURVA_*_PX, TAG_PX_A_PARAR, etc. no cambian.
ESC = TAMANO_IMAGEN[0] / float(REF_ANCHO)
if abs(TAMANO_IMAGEN[1] / float(TAMANO_IMAGEN[0]) - 0.75) > 0.01:
    print("AVISO: TAMANO_IMAGEN no es 4:3; el escalado asume la misma proporcion que 640x480")


def px(valor):
    """Un largo en px de referencia (640) -> px reales. Nunca menos de 1 (para grosores de linea)."""
    return max(1, int(round(valor * ESC)))


def fs(valor):
    """Tamano de letra de referencia -> tamano real."""
    return valor * ESC


for _n in ("ANCHO_MIN_PX", "ROJA_MARGEN_IZQ_PX", "GROSOR_MAX_PX", "LARGO_MIN_PX", "COMPUERTA_MARGEN_MIN_PX",
           "CLUSTER_GAP_PX", "SALTO_MAX_PX", "OBST_FILA_MIN_PX", "SEMI_MIN_PX"):
    globals()[_n] = int(round(globals()[_n] * ESC))
for _n in ("AREA_MINIMA", "AREA_MIN_ANALISIS", "MIN_PX_UNA_LINEA", "MASA_MIN_PX",
           "OBST_BANDA_MIN_PX", "OBST_PELIGRO_MIN_PX"):
    globals()[_n] = int(round(globals()[_n] * ESC * ESC))
CAL_DIST = tuple((fila * ESC, cm) for fila, cm in CAL_DIST)
_k = max(3, int(round(5 * ESC)))
if _k % 2 == 0:
    _k -= 1                                    # el pincel debe tener lado impar
KERNEL = np.ones((_k, _k), np.uint8)
