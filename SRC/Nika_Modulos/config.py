"""
config.py  -  TODOS LOS AJUSTES Y CONSTANTES DE NIKA
=====================================================
Aqui se centralizan numeros, tablas y conversiones de resolucion. Si quieres cambiar Nika
(velocidades, sensibilidad, distancias...) casi siempre solo tienes que tocar ESTE archivo.
Los demas modulos hacen:   import config   (o   from config import ...)
"""
import cv2
import numpy as np

# =====================================================================
#  GEOMETRIA DE IMAGEN (captura y analisis reales a 800 x 600)
# =====================================================================
# Los valores historicos se conservan como referencia para no alterar la respuesta
# fisica al aumentar la resolucion. Longitudes x1.25, superficies x1.5625 y
# ganancias por pixel /1.25. Los centimetros, porcentajes y segundos no se escalan.
TAMANO_REFERENCIA = (640, 480)
TAMANO_CAPTURA = (800, 600)
TAMANO_IMAGEN = (800, 600)
ESCALA_X = TAMANO_IMAGEN[0] / float(TAMANO_REFERENCIA[0])
ESCALA_Y = TAMANO_IMAGEN[1] / float(TAMANO_REFERENCIA[1])
ESCALA_AREA = ESCALA_X * ESCALA_Y


def px_x(valor):
    """Longitud horizontal historica -> pixeles de analisis."""
    return int(round(valor * ESCALA_X))


def px_y(valor):
    """Longitud vertical historica -> pixeles de analisis."""
    return int(round(valor * ESCALA_Y))


def area_px(valor):
    """Cuenta de pixeles historica -> superficie de analisis."""
    return int(round(valor * ESCALA_AREA))


def kernel_impar(lado):
    """Pincel de morfologia proporcional a la imagen y con centro definido."""
    ancho = max(1, px_x(lado))
    alto = max(1, px_y(lado))
    return np.ones((alto + (alto % 2 == 0), ancho + (ancho % 2 == 0)), np.uint8)


# =====================================================================
#  AJUSTES (los puedes cambiar)
# =====================================================================
# --- Vision del carril ---
DEPURAR = False            # True = muestra solo los pixeles rojos y azules
AREA_MINIMA = area_px(300)          # ignora manchas de color mas pequenas que esto
FILTRAR_BLOQUES = False     # True = ignora lo que sea un BLOQUE grueso de color (robot azul, cajas, etc.). Las lineas de la pista son delgadas
GROSOR_MAX_PX = px_x(40)         # ancho maximo (px) que puede tener una linea de la pista. Mas grueso que esto = no es linea, se ignora
AREA_MIN_ANALISIS = area_px(0)    # borra manchas rojas/azules mas pequenas que esto (px) antes de analizar el carril. 0 = no borrar
LARGO_MIN_PX = px_y(0)          # una linea de la pista es LARGA: manchas rojas/azules con menos de este largo (px) se ignoran. 0 = no revisar
FILTRAR_FUERA_DE_PISTA = True  # muestra bandas de diagnostico; la validacion estructural siempre esta activa
COMPUERTA_MARGEN_REL = 0.35    # cuanto se deja pasar a cada lado de CADA linea, como fraccion del ancho del carril (menos = mas estricto). Era 0.20: con pocos FPS o al corregir, la pista se mueve mas que eso entre frames y la compuerta la borraba
COMPUERTA_MARGEN_MIN_PX = px_x(25)   # margen minimo (px) a cada lado de cada linea
COMPUERTA_MARGEN_CURVA = 1.6   # en modo curva el margen se multiplica por esto (la pista se mueve mas entre frames y la franja esperada no sigue la curva)
COMPUERTA_FRAMES_PERDIDO = 2   # si pierde el carril tantos frames seguidos, olvida la zona y vuelve a buscar en toda la imagen. DEBE ser MENOR que FRAMES_PERDIDO: si no, Nika se rinde (BUSCANDO) en el mismo frame en que la compuerta se abre
FRANJAS = 10               # franjas horizontales para medir el carril
ZONA_INICIO = 0.30         # ignora el 30% de arriba de la imagen
ROJA_A_LA_DERECHA = True   # True = la roja de MI carril esta a la derecha de la azul (la roja del otro carril se ignora)

# --- Filtro de AGENTES EXTERNOS (medias rojas, zapatos azules... fuera de la pista) ---
# No borra pixeles: en cada franja separa lo rojo y lo azul en GRUPOS y elige cuales son las lineas
# de MI carril (la azul con la roja inmediatamente a su derecha, a la separacion aprendida).
# Lo que queda fuera de ese par (o pegado hacia afuera) se ignora. Una deteccion
# ambigua no se acepta relajando el filtro: se frena hasta confirmar un carril.
CLUSTER_GAP_PX = px_x(4)         # columnas vacias que separan dos grupos de color distintos
ANCHO_LINEA_TOL = 2.0      # un grupo mas ancho que esto x el ancho aprendido de la linea = linea + objeto pegado (se usa solo el borde de la linea)
SEP_PAR_TOL_PEGADO = 0.12  # igual, pero cuando uno de los dos grupos es anormalmente ancho (objeto pegado o suelto): mucho mas estricto
SALTO_MAX_PX = px_x(90)    # salto temporal maximo de CADA borde (tambien con dos lineas)
PRIOR_FRAMES_MAX = 8       # frames sin carril antes de olvidar donde estaban las lineas

# Evidencia estructural del carril: continuidad, perspectiva y confirmacion temporal.
CARRIL_MIN_FRANJAS = 5
CARRIL_MIN_PARES_INICIO = 4
CARRIL_CONFIRMAR_FRAMES = 3
CARRIL_COBERTURA_MIN = 0.6
CARRIL_ANCHO_LINEA_MAX_REL = 0.20
CARRIL_SEP_TOL = 0.30
CARRIL_PERSPECTIVA_TOL = 0.40
CARRIL_SALTO_FRANJA_PX = px_x(70)
CARRIL_CURVATURA_PX = px_x(32)
CARRIL_AMBIGUEDAD = 0.18
CARRIL_MAX_CANDIDATOS = 48  # si hay demasiadas parejas plausibles, frenar por ambiguedad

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
CURVA_ENTRAR_PX = px_x(30)       # si la curva (rumbo) pasa de esto, es una curva
CURVA_SALIR_PX = px_x(15)        # si la curva baja de esto, ya es recta
CURVA_FRAMES_ENTRAR = 3    # frames seguidos para entrar en modo curva
CURVA_FRAMES_SALIR = 8     # frames seguidos de recta para salir del modo curva
ABRIR_CURVA_PX = px_x(45)        # cuanto se abre la curva hacia afuera (px). 0 = no se abre. Era 30. En una curva a la IZQUIERDA 'afuera' es hacia la ROJA; en una a la derecha, hacia la azul
CURVA_SESGO_ROJA_PX = px_x(0)    # empuje EXTRA hacia la linea roja en cualquier curva (px). Util si quieres ir pegado a la roja tambien en curvas a la derecha. Negativo = se aleja de la roja
COMPENSAR_CENTRO = False    # True = mide el desvio en el CENTRO FISICO del robot (no en lo que ve la camara)
CENTRO_A_FRENTE_CM = 12    # distancia del centro fisico del robot a su frente (cm)  <-- MEDIR
ANCHO_CARRIL_CM = 33       # distancia entre la linea roja y la azul = ancho de tu carril (cm)  <-- MEDIR
FRANJAS_AJUSTE = 4         # cuantas franjas cercanas usa para proyectar el carril hacia el centro del robot
ANCHO_MIN_PX = px_x(40)          # separacion minima entre roja y azul para creer que son las dos lineas
MIN_PX_UNA_LINEA = area_px(120)  # masa minima de una cinta sola dentro de cada franja

# --- Navegacion automatica CONTINUA (porcentajes de la velocidad calibrada) ---
VELOCIDAD_AUTO = 70        # velocidad de avance en recta (0-100)
VELOCIDAD_CURVA_MIN = 40   # velocidad minima en curvas cerradas
K_CURVA = 0.25 / ESCALA_X             # % de velocidad que se quita por cada pixel de curva (rumbo)
GANANCIA_LATERAL = 0.5 / ESCALA_X     # % de desplazamiento lateral por cada pixel de desvio
LATERAL_MAX = 40           # maximo desplazamiento lateral (%)
GANANCIA_GIRO = 0.30 / ESCALA_X       # % de giro por cada pixel de curva (rumbo). 0 = no sigue curvas girando
GIRO_MAX = 40              # maximo giro (%)
ZONA_MUERTA_PX = px_x(20)        # si el desvio es menor que esto, no corrige el desplazamiento
ZONA_MUERTA_RUMBO_PX = px_x(12)  # si la curva es menor que esto, no gira
SUAVIZADO = 0.6            # 0 a 1: que tan rapido sigue los cambios (menor = mas suave)
PERIODO_CMD_S = 0.06       # cada cuanto se manda una orden continua a la ESP32
FRAMES_PERDIDO = 6         # frames sin carril antes de buscar; el freno es inmediato
VELOCIDAD_BUSQUEDA = 40    # velocidad del giro cuando busca el carril
BUSQUEDA_FASE1_S = 2.0     # segundos girando hacia el primer lado
BUSQUEDA_MAX_S = 6.0       # segundos de busqueda antes de rendirse
FRAMES_PARA_ARRANCAR = 15  # frames seguidos viendo el carril para arrancar

# --- Obstaculos: distancia estimada con la perspectiva del suelo ---
# Dos medidas de TU robot: (fila de la imagen donde toca el suelo un objeto, distancia en cm).
# Pon una caja a 30 cm y otra a 15 cm, mira en que fila de la imagen (0 arriba, 600 abajo)
# queda su base, y escribe aqui esos dos pares. Estos valores son aproximados.
# Equivalentes de las medidas originales, ya expresados a 800x600.
# Sustituye estas filas DIRECTAMENTE por las que midas en la imagen nueva.
# Si cambia campo de vision o inclinacion, es necesario repetir esas medidas.
CAL_DIST = ((300.0, 30.0), (421.25, 15.0))
OBST_VER_CM = 40           # desde que distancia empieza a mirar (solo para mostrar la distancia)
OBST_STOP_CM = 15          # FRENA si un obstaculo esta a esta distancia o menos
OBST_UMBRAL = 40           # diferencia de color (Lab) para decir "esto no es suelo"
OBST_FRACCION = 0.12       # fraccion de la franja de peligro ocupada por algo que no es suelo
OBST_FILA_MIN_PX = px_x(12)      # pixeles que debe tener una fila para contarla como obstaculo
OBST_FRAMES = 3            # frames seguidos para confirmar un obstaculo
OBST_LIBRE_FRAMES = 8      # frames seguidos sin obstaculo para darlo por retirado
ESPERA_LIBRE_S = 1.0       # segundos extra con el camino libre antes de reanudar

# --- Marcadores (tags) ---
FAMILIAS_ACTIVAS = ["AprilTag 36h11", "ArUco 6x6"]   # deja solo la tuya si lo sabes
FRAMES_CONFIRMAR_TAG = 4   # frames seguidos para creerle a un tag
TAG_MIN_PX = px_x(25)            # ignora tags mas pequenos que esto (falsos)
PARAR_A_CM = 5             # distancia a la que debe quedar de la base (cm)
TAG_PX_A_PARAR = 70 * ESCALA_X        # tamano (px) del tag de la META cuando Nika esta a PARAR_A_CM  <-- CALIBRAR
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
TAG13_PX_GIRAR = 0 * ESCALA_X         # tamano (px) del tag 13 al que EMPIEZA el giro (lo ves en el video como 'tam xx px'). 0 = gira apenas lo confirma  <-- CALIBRAR
TAG13_PERDIDA_RATIO = 0.5  # si el tag 13 desaparece (sale de la imagen) habiendo llegado a esta fraccion de TAG13_PX_GIRAR, gira igual
TAG13_AVANCE = 40          # velocidad mientras gira (0 = gira en el lugar; con avance, TAG13_GIRO no debe pasar de AVANCE-5)
TAG13_GIRO = 35            # fuerza del giro a la izquierda (%)
TAG13_GIRO_MIN_S = 1.0     # el giro dura AL MENOS esto, ignorando el carril (evita volver a enganchar el carril viejo)  <-- CALIBRAR
TAG13_GIRO_MAX_S = 4.0     # si en este tiempo no encuentra el carril, deja de girar a ciegas y pasa a buscarlo (primero a la izquierda)
TAG13_FRAMES_OK = 5        # frames seguidos viendo un carril centrado para dar el giro por terminado
TAG13_ERROR_OK_PX = px_x(120)    # el carril nuevo cuenta si su desvio es menor que esto (px)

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
I2C_BUS = 1                  # /dev/i2c-1 en la Raspberry
PUERTO_WEB = 8000            # la pagina de Nika se abre en  http://IP_DE_LA_RASPBERRY:8000

# Rangos de color en HSV (H, S, V). El rojo da la vuelta en H, por eso tiene dos rangos.
ROJO_1 = (np.array([0, 120, 70]), np.array([10, 255, 255]))
ROJO_2 = (np.array([170, 120, 70]), np.array([180, 255, 255]))
AZUL_CLARO = (np.array([92, 110, 90]), np.array([112, 255, 255]))   # azul claro fuerte (H de 92 a 112)

KERNEL = kernel_impar(5)               # pincel 7x7 equivalente al 5x5 historico
FUENTE = cv2.FONT_HERSHEY_SIMPLEX        # letra para escribir textos sobre el video
C_MAGENTA = (255, 0, 255)
C_AMARILLO = (0, 255, 255)
