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
AREA_MIN_ANALISIS = 45   # borra manchas rojas/azules mas pequenas que esto (px) antes de analizar el carril. 0 = no borrar
LARGO_MIN_PX = 18         # una linea de la pista es LARGA: manchas rojas/azules con menos de este largo (px) se ignoran. 0 = no revisar
FILTRAR_FUERA_DE_PISTA = True   # True = el azul solo se acepta cerca de donde estaba la linea azul, y el rojo cerca de donde estaba la roja (frame anterior)
COMPUERTA_MARGEN_REL = 0.32    # cuanto se deja pasar a cada lado de CADA linea, como fraccion del ancho del carril (menos = mas estricto). Era 0.20: con pocos FPS o al corregir, la pista se mueve mas que eso entre frames y la compuerta la borraba
COMPUERTA_MARGEN_MIN_PX = 20   # margen minimo (px) a cada lado de cada linea
COMPUERTA_MARGEN_CURVA = 1.6   # en modo curva el margen se multiplica por esto (la pista se mueve mas entre frames y la franja esperada no sigue la curva)
COMPUERTA_DENTRO_MIN = 0.40    # una mancha solo se acepta si al menos esta fraccion de ella cae dentro de la franja de su linea (si solo asoma un poco, es un objeto pegado y se borra completa)
RESCATE_SIN_COMPUERTA = True   # True = si con la compuerta no se ve el carril, se reintenta EN EL MISMO FRAME sin compuerta (en vez de quedar ciego varios frames)
SEMI_RECHAZOS_REAPRENDER = 12  # si la separacion roja-azul medida es 'rara' tantos frames seguidos en una franja, se olvida la aprendida y se reaprende (evita quedar atrapado con un valor malo)
SEPARACION_TOL = 0.60     # si la distancia azul-roja difiere de la aprendida en mas de esta fraccion, una de las dos NO es de la pista y esa franja se salta. 0 = no revisar
COMPUERTA_FRAMES_PERDIDO = 2   # si pierde el carril tantos frames seguidos, olvida la zona y vuelve a buscar en toda la imagen. DEBE ser MENOR que FRAMES_PERDIDO: si no, Nika se rinde (BUSCANDO) en el mismo frame en que la compuerta se abre
FRANJAS = 10               # franjas horizontales para medir el carril
ZONA_INICIO = 0.30         # ignora el 30% de arriba de la imagen
ROJA_A_LA_DERECHA = True   # True = la roja de MI carril esta a la derecha de la azul (la roja del otro carril se ignora)
ROJA_MARGEN_IZQ_PX = 110    # sin ver la azul, solo cuenta la roja que esta a la derecha de (centro de la imagen - esto)

# --- Mejoras para NO PERDER la pista (nuevas) ---
# 1) Color con "histeresis": un pixel muy rojo/azul (rango normal, de abajo) SIEMPRE cuenta. Ademas, los pixeles
#    algo mas apagados (sombra, mucha luz, lejos) tambien cuentan SI estan pegados a un pedazo fuerte de la misma linea.
#    Asi la linea no se "corta" cuando pasa por una sombra o un reflejo, y no se cuelan colores raros sueltos.
USAR_HISTERESIS_COLOR = True   # False = como antes (solo el rango normal)
ROJO_DEBIL_1 = (np.array([0, 100, 60]), np.array([10, 255, 255]))
ROJO_DEBIL_2 = (np.array([170, 110, 60]), np.array([180, 255, 255]))
AZUL_DEBIL = (np.array([88, 85, 70]), np.array([117, 255, 255]))
# 2) Limpieza de la mascara mas fina: antes el "pincel" de 5x5 borraba las lineas lejanas (delgadas). Ahora se limpia
#    con uno de 3x3 y se cierran los huecos a lo largo de la linea con uno vertical.
KERNEL_FINO = np.ones((3, 3), np.uint8)
KERNEL_UNIR_V = np.ones((9, 3), np.uint8)
# 3) En CURVA (la azul se ignora) la roja puede irse mucho hacia el lado: se deja buscar mas a la izquierda y se acepta un salto mayor
ROJA_MARGEN_IZQ_CURVA_PX = 220   # como ROJA_MARGEN_IZQ_PX pero solo dentro de una curva (antes la roja de una curva a la IZQUIERDA se cortaba)
SALTO_MAX_CURVA_PX = 140         # como SALTO_MAX_PX pero dentro de una curva

# --- Que tanto caso le hace a las franjas LEJANAS (nuevo) ---
# La curva (rumbo) se calcula con las RUMBO_MAX_FRANJAS franjas validas mas CERCANAS y, dentro de ellas, las
# mas cercanas pesan mas. Asi un objeto o una linea lejana ya no mueve el volante. El numero que sale se
# sigue expresando como antes (como si la recta midiera RUMBO_ESPAN_PX de alto), por eso CURVA_ENTRAR_PX,
# las ganancias, etc. siguen valiendo igual.
RUMBO_MAX_FRANJAS = 7      # cuantas franjas (las mas cercanas al robot) se usan para medir la curva
RUMBO_PESO_CERCA = 3.0     # la franja mas cercana pesa esto veces mas que la mas lejana (1 = todas iguales)
RUMBO_MAX_PX = 300         # tope del rumbo (curva) en px: en el registro aparecian picos de 400-700 px (ruido al ver una sola linea en curva cerrada) que sacudian el giro. Ningun giro real pasa de esto
RUMBO_ESPAN_PX = 300       # alto de referencia con el que se expresa el rumbo (no lo cambies si no cambias todo lo demas)

# --- Video y pantalla (nuevo) ---
VIDEO_INFO = False         # False = pantalla LIMPIA (solo lo esencial). True = todos los textos y ayudas de depuracion (tam de tags, px de color, compuerta...)
STREAM_ANCHO = 400         # ancho (px) del video que se ENVIA al navegador (el robot analiza siempre 640x480; esto solo baja el peso del streaming)
STREAM_CALIDAD_JPG = 40    # calidad JPG del streaming (1-100). Menos = mas liviano y menos delay
STREAM_FPS_MAX = 15        # maximo de cuadros por segundo que se dibujan y envian al navegador

# --- RECTA vs CURVA (nuevo) ---
# En CURVA el robot se mide y se mueve exactamente como antes (mira lejos, suavizado de antes). En RECTA usa estos valores:
# se guia mas por las franjas cercanas y corrige mas rapido. "Recta" = rumbo menor que CURVA_ENTRAR_PX y sin modo curva.
PUNTOS_GUIA_RECTA = 2         # en recta el desvio se mide con las N franjas mas cercanas (en curva se usan PUNTOS_GUIA)
GANANCIA_LATERAL_RECTA = 0.75
ZONA_MUERTA_RECTA_PX = 10
LATERAL_MAX_RECTA = 50
SUAVIZADO_RECTA = 0.7
# Los filtros mas estrictos (ignorar objetos de afuera) valen en RECTA. En CURVA (o entrando a una: rumbo del frame anterior
# mayor que CURVA_PREVIA_FRAC * CURVA_ENTRAR_PX) se usan estos, mas flojos, porque en curva la pista se ve mas ancha, inclinada y corrida.
CURVA_PREVIA_FRAC = 0.6
COMPUERTA_MARGEN_REL_CURVA = 0.35
COMPUERTA_MARGEN_MIN_PX_CURVA = 25
COMPUERTA_DENTRO_MIN_CURVA = 0.45
SEPARACION_TOL_CURVA = 0
ANCHO_LINEA_TOL_CURVA = 2.0
LARGO_MIN_PX_CURVA = 0        # en curva la linea sale del cuadro y queda en pedazos cortos: no se borran
AREA_MIN_ANALISIS_CURVA = 0

# --- Camara: cola de frames (nuevo) ---
# False = como antes (no se saltan frames, mas FPS utiles para ver tags). True = siempre el frame mas nuevo (menos delay)
# pero la camara puede entregar menos frames por segundo. Con BUFFERS bajos la cola vieja es corta y casi no hay delay.
CAMARA_SIN_COLA = False
CAMARA_BUFFERS = 3

# --- Navegacion en RECTA: clasica o rapida (nuevo) ---
# False = como antes de los ajustes de "corregir mas rapido" (error con 3 franjas, giro suave, mismo suavizado).
# True  = usa los valores *_RECTA de arriba y los de aqui (se guia solo por lo cercano y corrige mas rapido).
RECTA_AVANCE_CAUTELA = 38    # avance con referencia cercana debil o al arrancar
RECTA_RAMPA_INICIAL_S = 3.0  # segundos hasta el avance normal con buena referencia
MODO_RECTA_RAPIDO = True
GANANCIA_GIRO_RECTA_RAPIDA = 0.40
ZONA_MUERTA_RUMBO_RECTA_RAPIDA_PX = 8

# --- Que se dibuja en el video con la pantalla limpia (VIDEO_INFO = False) ---
VIDEO_CARRIL = True        # True = dibuja las lineas roja/azul detectadas, el carril en verde y la linea azul del centro. False = casi nada

# --- Tags 6 y 7 (indicaciones de giro) mas faciles de ver (nuevo) ---
# Los tags se ven muy poco tiempo al pasar (a 25 px estan a ~14 cm). Para estos dos se acepta un tamano minimo menor.
TAG_MIN_PX_ESPECIAL = {6: 16, 7: 16, 0: 16, 1: 16, 2: 16, 3: 16, 4: 16, 5: 16}   # 6 y 7: giros | 0 a 5: estaciones (asi las lee desde ~22 cm y alcanza a bajar la velocidad antes de llegar al faro)

# --- Camara: menos borron al moverse (nuevo) ---
# Con la exposicion bloqueada se limita el tiempo de exposicion (menos borron = los tags se leen en movimiento) y se sube
# la ganancia para que la imagen siga igual de clara (a cambio de algo mas de ruido). 0 = no limitar (como antes).
EXPOSICION_MAX_US = 8000

# --- Curvas: empezar a girar mas tarde y salir sin pasarse ---
# El giro ya NO se calcula con toda la pista visible (hasta ~45 cm adelante: por eso empezaba a girar mucho antes de la curva)
# sino con las RUMBO_GIRO_FRANJAS franjas mas cercanas. Menos franjas = mira mas cerca = empieza a girar mas tarde.
# La velocidad y el modo curva siguen usando todo lo que ve (asi frena a tiempo).
GIRO_CON_RUMBO_CERCANO = True   # False = como antes (giro con todas las franjas)
GIRO_MEZCLA_LEJOS = 0.35        # 0 a 1: cuanta ANTICIPACION se mezcla con el rumbo cercano. 0 = solo lo cercano (reacciona tarde y se pasa al salir),
                                # 1 = como antes (toda la pista: gira muy pronto). Si aun gira pronto: 0.2. Si se va hacia afuera: 0.5
GIRO_MIN_SOLO_AL_SALIR = True   # True = el giro minimo (GIRO_MIN_CURVA) solo se aplica al SALIR de la curva, no al entrar (antes forzaba el giro apenas detectaba la curva)
LOG_CURVAS = True               # guarda registro_curvas.csv con lo que ve y manda en cada ciclo (se baja en http://IP:8000/registro). Ponlo en False cuando termines de afinar
RUMBO_GIRO_FRANJAS = 5          # de 10. Si aun gira muy pronto: 4. Si gira tarde y se sale por fuera: 6 o 7
ABRIR_CURVA_SALIDA_SUAVE = True # True = el empuje hacia AFUERA de la curva se va quitando mientras sale (los frames de recta), para que no se abra de mas

# --- Curvas de PISTA: abrirlas mas (nuevo) ---
# Cuanto se corre el objetivo hacia AFUERA de la curva (px). Mas = curva mas abierta (menos se cierra).
ABRIR_CURVA_DER_PX = 48    # curvas a la DERECHA (afuera = hacia la azul). Antes 35
ABRIR_CURVA_IZQ_PX = 38    # curvas a la IZQUIERDA (afuera = hacia la roja; cuidado: mucho = se pega a la roja). Antes 35

# --- Estaciones por INFRARROJO (IR) ---
# Los pines (RX = BCM 23, TX = BCM 24), los pulsos por estacion y los tiempos del protocolo estan en estaciones_ir.py.
# Secuencia: lee el tag de la estacion de su orden -> BAJA la velocidad (VELOCIDAD_APROXIMACION) y escucha el receptor IR
# -> en cuanto el receptor ve el FARO de la base, FRENA -> manda los pulsos de esa estacion (2 carga 1, 3 carga 2, 4 a 7 descargas)
# -> espera los 9 pulsos que manda la base al terminar la carga/descarga (es lo unico que contesta) -> espera la condicion del
# final de carrera (solo despues de una estacion, no al iniciar) -> sigue su camino.
IR_ACTIVO = True            # False = SOLO para probar el carril sin la base: nunca se detiene en estaciones
ESTACION_AVANCE_FARO_CM = 1.0
ESTACION_ESPERA_REINTENTO_S = 8.0
APROX_MEMORIA_S = 22.0       # tras ver por ultima vez el tag de su estacion, sigue lento buscando el faro durante estos segundos (si no lo encuentra, vuelve a la velocidad normal y lo reintenta en la siguiente vuelta)
IR_OMITIR_OLVIDAR_S = 3.0   # la estacion recien atendida se ignora hasta que se deja de ver este tiempo (evita frenar otra vez con el mismo faro)
ESTACIONES_CARGA = (0, 1)   # tags de las estaciones de CARGA. El resto (2 a 5) son de descarga
CARGA_ESPERA_DESCARGADO_S = 15.0  # en una estacion de DESCARGA: segundos extra con el final de carrera en "descargado" antes de arrancar (precaucion)

# --- Filtro de AGENTES EXTERNOS (medias rojas, zapatos azules... fuera de la pista) ---
# No borra pixeles: en cada franja separa lo rojo y lo azul en GRUPOS y elige cuales son las lineas
# de MI carril (la azul con la roja inmediatamente a su derecha, a la separacion aprendida).
# Lo que queda fuera de ese par (o pegado hacia afuera) se ignora. Si el filtro deja a Nika sin
# carril, se reintenta en el mismo frame a la manera antigua, asi que nunca ve menos que antes.
FILTRO_AGENTES = True      # False = como la version antigua (promedia TODO lo rojo y TODO lo azul)
FILTRO_FALLBACK = True     # True = si con el filtro no hay carril, reintenta sin el en el mismo frame
CLUSTER_GAP_PX = 4         # columnas vacias que separan dos grupos de color distintos
ANCHO_LINEA_TOL = 1.7      # un grupo mas ancho que esto x el ancho aprendido de la linea = linea + objeto pegado (se usa solo el borde de la linea)
SEP_PAR_TOL = 0.55          # el par azul-roja debe tener la separacion aprendida (+-esta fraccion); si no, no son las dos lineas
SEP_PAR_TOL_PEGADO = 0.25  # igual, pero cuando uno de los dos grupos es anormalmente ancho (objeto pegado o suelto): mucho mas estricto
SALTO_MAX_PX = 100          # con una sola linea visible, se queda con el grupo mas cercano al frame anterior (max. este salto)
PRIOR_FRAMES_MAX = 3       # frames sin carril antes de olvidar donde estaban las lineas

# --- Suelo: re-aprendizaje automatico (evita tener que pulsar 'Calibrar suelo' a mano) ---
# Mientras navega y el camino esta claramente libre, el color de referencia del suelo se va
# corrigiendo poco a poco hacia el que ve ahora (la luz cambia de una curva a otra). NO aprende
# nada si hay algo raro delante, asi que un obstaculo nunca se 'aprende' como suelo.
AUTO_RECALIBRAR_SUELO = True
AUTO_SUELO_CADA_S = 0.8    # cada cuantos segundos se corrige
AUTO_SUELO_ALFA = 0.25     # cuanto se acerca al color actual en cada correccion (0.25 = 25%)
AUTO_SUELO_MAX_MALO = 0.05 # solo corrige si menos de esta fraccion de la zona vigilada difiere del suelo
AUTO_SUELO_MAX_SALTO = 20  # ni aun asi acepta un cambio de color mayor que esto de una sola vez (Lab)
BLOQUEAR_EXPOSICION = True  # True = al arrancar fija exposicion y balance de blancos (el color no cambia de una curva a otra)

# --- Curvas ---
IGNORAR_AZUL_EN_CURVA = True   # en una curva ignora la linea azul (interna) y se guia solo por la roja
SOLO_CURVAS_IZQUIERDA = True   # v10.4: la pista solo tiene curvas a la izquierda; un rumbo a la derecha nunca activa el modo curva
ERROR_MAX_PX = 120         # v10.4: tope del desvio (px) antes de convertirlo en lateral
CURVA_ENTRAR_PX = 30       # si la curva (rumbo) pasa de esto, es una curva
CURVA_SALIR_PX = 15        # si la curva baja de esto, ya es recta
CURVA_FRAMES_ENTRAR = 3    # frames seguidos para entrar en modo curva
CURVA_FRAMES_SALIR = 8     # frames seguidos de recta para salir del modo curva
ABRIR_CURVA_PX = 35        # (ya no se usa directo: ver ABRIR_CURVA_DER_PX y ABRIR_CURVA_IZQ_PX) | cuanto se abre la curva hacia afuera (px). 0 = no se abre. Era 45 (se acercaba demasiado a la roja). En una curva a la IZQUIERDA 'afuera' es hacia la ROJA; en una a la derecha, hacia la azul
CURVA_SALIDA_S = 0.65          # duracion de la salida desde que se endereza el tramo cercano
CURVA_GIRO_SALIDA = 26         # mando minimo inicial de giro al salir (%)
CURVA_ESPERA_GIRO_S = 0.4       # v10.4 (era 1.0). Con el rumbo cercano ya activo la curva se detecta mas tarde, asi que casi no hace falta esperar. Si ahora gira MUY pronto: 0.6 | si gira tarde: 0.2
CURVA_RAMPA_GIRO_S = 0.5        # tiempo para alcanzar el giro solicitado tras la espera
CURVA_SESGO_ROJA_PX = -12    # empuje EXTRA hacia la linea roja en cualquier curva (px). Util si quieres ir pegado a la roja tambien en curvas a la derecha. Negativo = se aleja de la roja
GIRO_MIN_CURVA = 14        # giro minimo (%) que mantiene dentro de una curva aunque la camara ya vea recta adelante (evita irse de largo al SALIR). 0 = apagado
VELOCIDAD_MAX_CURVA = 55   # velocidad maxima (%) mientras esta en modo curva (no acelera antes de terminar de salir)
CURVA_PERDIDA_S = 1.2      # si pierde las lineas en una curva, sigue girando este tiempo antes de buscar
COMPENSAR_CENTRO = False    # True = mide el desvio en el CENTRO FISICO del robot (no en lo que ve la camara)
CENTRO_A_FRENTE_CM = 12    # distancia del centro fisico del robot a su frente (cm)  <-- MEDIR
ANCHO_CARRIL_CM = 33       # distancia entre la linea roja y la azul = ancho de tu carril (cm)  <-- MEDIR
FRANJAS_AJUSTE = 4         # cuantas franjas cercanas usa para proyectar el carril hacia el centro del robot
ANCHO_MIN_PX = 40          # separacion minima entre roja y azul para creer que son las dos lineas
MIN_PX_UNA_LINEA = 60      # pixeles minimos para seguir el carril con UNA sola linea

# --- Navegacion automatica CONTINUA (porcentajes de la velocidad calibrada) ---
VELOCIDAD_AUTO = 70        # velocidad de avance en recta (0-100)
VELOCIDAD_CURVA_MIN = 40   # velocidad minima en curvas cerradas
K_CURVA = 0.25             # % de velocidad que se quita por cada pixel de curva (rumbo)
GANANCIA_LATERAL = 0.5    # % de desplazamiento lateral por cada pixel de desvio
LATERAL_MAX = 40           # maximo desplazamiento lateral (%)
GANANCIA_GIRO_RECTA = 0.30  # giro por pixel de curva cuando va en RECTA (rumbo menor que CURVA_ENTRAR_PX): el valor de siempre, para que centre bien
ZONA_MUERTA_RUMBO_RECTA_PX = 12  # en recta, si la curva es menor que esto no gira (como antes). Dentro de una curva se usa ZONA_MUERTA_RUMBO_PX
PUNTOS_GUIA = 3            # cuantos puntos guia (franjas validas MAS CERCANAS al robot) se promedian para el desvio del centro del carril
GANANCIA_GIRO = 0.40       # % de giro por cada pixel de curva (rumbo). 0 = no sigue curvas girando
GIRO_MAX = 50              # maximo giro (%)
ZONA_MUERTA_PX = 20        # si el desvio es menor que esto, no corrige el desplazamiento
ZONA_MUERTA_RUMBO_PX = 8  # si la curva es menor que esto, no gira
SUAVIZADO = 0.6            # 0 a 1: que tan rapido sigue los cambios (menor = mas suave)
PERIODO_CMD_S = 0.06       # cada cuanto se manda una orden continua a la ESP32
FRAMES_PERDIDO = 10        # frames sin carril antes de frenar y buscar
VELOCIDAD_BUSQUEDA = 40    # velocidad del giro cuando busca el carril
BUSQUEDA_FASE1_S = 2.0     # segundos girando hacia el primer lado
BUSQUEDA_MAX_S = 6.0       # segundos de busqueda antes de rendirse
FRAMES_PARA_ARRANCAR = 15  # frames seguidos viendo el carril para arrancar

# --- Obstaculos: distancia estimada con la perspectiva del suelo ---
# Dos medidas de TU robot: (fila de la imagen donde toca el suelo un objeto, distancia en cm).
# Pon una caja a 30 cm y otra a 15 cm, mira en que fila de la imagen (0 arriba, 480 abajo)
# queda su base, y escribe aqui esos dos pares. Estos valores son aproximados.
# Para BAJAR la linea de 15 cm sube el segundo numero de la fila (337); para SUBIRLA, bajalo.
CAL_DIST = ((240, 30.0), (337, 15.0))
OBST_VER_CM = 40           # desde que distancia empieza a mirar (solo para mostrar la distancia)
OBST_STOP_CM = 15          # FRENA si un obstaculo esta a esta distancia o menos
OBST_UMBRAL = 40           # diferencia de color (Lab) para decir "esto no es suelo"
OBST_FRACCION = 0.12       # fraccion de la franja de peligro ocupada por algo que no es suelo
OBST_FILA_MIN_PX = 12      # pixeles que debe tener una fila para contarla como obstaculo
OBST_FRAMES = 3            # frames seguidos para confirmar un obstaculo
OBST_LIBRE_FRAMES = 8      # frames seguidos sin obstaculo para darlo por retirado
ESPERA_LIBRE_S = 1.0       # segundos extra con el camino libre antes de reanudar

# --- Marcadores (tags) ---
FAMILIAS_ACTIVAS = ["AprilTag 36h11"]   # solo se usan AprilTag 36h11 (IDs 0 a 13)
FRAMES_CONFIRMAR_TAG = 4   # frames seguidos para creerle a un tag (identificacion e indicacion)
ORDEN_VENTANA = 8          # los tags de ORDEN (8 a 13) se miran en los ultimos N frames, porque con el robot en movimiento se ven muy poco tiempo
ORDEN_MIN_VISTAS = 2       # basta ver el tag de orden en este numero de esos frames (no tienen que ser seguidos) para aceptar la orden. Mas = mas seguro pero mas exigente
TAG_MIN_PX = 25            # ignora tags mas pequenos que esto (falsos)
ESTACION_PARAR_TRAS_QR_S = 7.3
ESTACION_CARGA_PARAR_TRAS_QR_S = 5.5
VELOCIDAD_APROXIMACION = 8  # velocidad maxima (%) mientras busca el faro IR de su estacion (tras leer el tag de la meta). Era 5: con tan poca fuerza los motores casi no mueven al robot y parecia que 'frenaba' al ver el tag. Si aun se queda parado, subelo de 1 en 1 (9, 10...)
APROX_PULSOS = True    # True = aproximacion a pulsos (avanza y pausa). False = lento continuo como antes
APROX_AV_PULSO = 20    # fuerza (%) mientras avanza en cada pulso
APROX_ON_S = 0.20      # segundos avanzando
APROX_OFF_S = 0.30     # segundos parado escuchando el faro. Mas pausa = mas lento
APROX_AL_PERDER_TAG = True   # True = la aproximacion lenta empieza al DEJAR de ver el tag. False = apenas lo reconoce (como antes)
APROX_PERDIDO_S = 5        # segundos sin ver el tag para darlo por pasado
ACEPTAR_NUEVAS_ORDENES = False  # False = con una orden activa, ignora las demas ordenes hasta llegar
META_VENTANA = 10          # para reconocer la meta se miran los ultimos N frames (el tag parpadea con el robot en movimiento)
META_MIN_VISTAS = 2        # basta verla en este numero de esos frames (no tienen que ser seguidos) para reconocerla

# --- Comunicacion ---
TELEMETRIA_S = 0.08        # cada cuanto se leen los encoders
FALLOS_COMUNICACION = 5    # lecturas fallidas seguidas para dar por perdida a la ESP32: frena y ESPERA; cuando vuelve, reanuda sola
ERRORES_CICLO_MAX = 5      # errores seguidos en el ciclo (camara, vision, decision) antes de dar el robot por DETENIDO. Un error suelto solo frena y reintenta

# --- Tags de indicacion (6): cuando aplica ---
# Al confirmar el tag 13: si la orden es ir a las estaciones de DESCARGA 3 o 4, Nika DEBE girar a la
# izquierda (aunque pierda el carril un momento). Si la orden es cualquier otra, sigue derecho.
TAG_INDICACION = 6          # tag que obliga a girar a la izquierda cuando la orden es descarga 3 o 4 (solo indicacion; ya NO es una orden)
TAG13_VENTANA = 10         # para reconocer el 13 se miran los ultimos N frames (el tag parpadea con el robot en movimiento)
TAG13_MIN_VISTAS = 1       # (solo para el texto del video) ya basta verlo UNA vez
TAG13_IZQUIERDA_ESTACIONES = (4, 5)  # estaciones (descarga 3 y 4) para las que el 13 manda girar a la izquierda
TAG13_PERDIDA_RATIO = 0.5  # si el tag 13 desaparece (sale de la imagen) habiendo llegado a esta fraccion de TAG13_PX_GIRAR, gira igual

# --- Tags 6 y 7: AVANZAR por tiempo y GIRAR 90 grados a la izquierda EN EL SITIO ---
# Al activarse la maniobra, avanza durante TAG_AVANCE_S[tag] segundos,
# frena un instante -> gira 90 grados a la izquierda sobre su eje -> sigue el carril nuevo.
# El tag 6 solo lo hace si la orden es ir a descarga 3 o 4 (TAG13_IZQUIERDA_ESTACIONES). El 7 siempre.
TAG_GIRO_PX = {6: 25, 7: 60}            # tamano (px) del tag al que EMPIEZA a contar el avance. Si el tag desaparece antes (sale de la imagen) habiendo llegado a la mitad de este tamano, cuenta igual  <-- CALIBRAR
TAG_AVANCE_S = {6: 5.0, 7: 8.6}       # segundos de avance antes del giro
TAG_AVANCE_VEL = 35                     # velocidad (%) durante ese avance
TAG_AVANCE_SEGUIR_CARRIL = (6,)         # tags que corrigen con el carril durante el avance
TAG_PAUSA_S = 0.3                       # frena este tiempo entre el avance y el giro (que se asiente antes de girar)
GIRO_90_CM = 17.5                       # <-- CALIBRAR: recorrido medio de cada rueda (cm) para girar 90 grados. Se calibra con /probar_giro (ver explicacion)
GIRO_VEL = 35                           # fuerza (%) del giro en el sitio
GIRO_ANTICIPO_CM = 2.0                  # manda frenar este poco antes de completar los 90 grados (el giro aun se desliza al frenar)
TAG_GIRO_TIMEOUT_S = 6.0                # seguridad: si el giro no se completa en este tiempo, se detiene
TAG_AVANCE_TRAS_PERDERLO = (6, 7)         # tags cuyo avance de TAG_AVANCE_S empieza cuando DEJA DE VERLOS (no cuando los ve). El resto cuenta como antes (al medir TAG_GIRO_PX)
TAG_PERDIDO_S = 0.3                     # segundos sin verlo para darlo por pasado (evita que un parpadeo del tag cuente como 'ya no lo veo'). Al confirmar la perdida empieza el avance cronometrado
TAG_GIRO_MEMORIA_S = 1.5                # si el tag parpadea (deja de verse), sigue 'armado' este tiempo
VELOCIDAD_APROX_TAG = 45                # velocidad maxima mientras se acerca a un tag de giro (ya lo vio pero aun no empieza el avance)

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
    13: ("Ir a estacion de carga 1", "ORDEN"),
    12: ("Ir a estacion de carga 2", "ORDEN"),
    7: ("Giro obligatorio a la izquierda", "INDICACION"),
    8: ("Ir a estacion de descarga 1", "ORDEN"),
    9: ("Ir a estacion de descarga 2", "ORDEN"),
    10: ("Ir a estacion de descarga 3", "ORDEN"),
    11: ("Ir a estacion de descarga 4", "ORDEN"),
    6: ("Indicacion: descargas 3 y 4 a la izquierda", "INDICACION"),   # OBLIGATORIO: ver TAG_INDICACION abajo
}
# Cada orden apunta al tag de la estacion donde hay que llegar
# Estaciones: 0-1 = carga 1-2 | 2-3 = descarga 1-2 | 4-5 = descarga 3-4
ORDEN_A_ESTACION = {13: 0, 12: 1, 8: 2, 9: 3, 10: 4, 11: 5}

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
TAMANO_CAPTURA = (640, 480)  # (ancho, alto) con que la camara CAPTURA. Mas grande = ve tags mas lejos. Prueba (640, 480), (960, 720), (1280, 960)
TAMANO_IMAGEN = (640, 480)   # tamano con que se ANALIZAN las lineas y obstaculos. NO lo cambies: todos los ajustes en px estan calibrados para 640x480
I2C_BUS = 1                  # /dev/i2c-1 en la Raspberry
PUERTO_WEB = 8000            # la pagina de Nika se abre en  http://IP_DE_LA_RASPBERRY:8000

# Rangos de color en HSV (H, S, V). El rojo da la vuelta en H, por eso tiene dos rangos.
ROJO_1 = (np.array([0, 135, 90]), np.array([8, 255, 255]))      # antes [0,120,70]-[10,...]. Mas saturacion/brillo minimos y menos H = no toma cafe ni piel
ROJO_2 = (np.array([172, 150, 90]), np.array([180, 255, 255]))
AZUL_CLARO = (np.array([90, 90, 75]), np.array([115, 255, 255]))   # azul claro fuerte (H de 90 a 115)  # azul claro fuerte (H de 90 a 115)  # azul claro fuerte (H de 90 a 115)

KERNEL = np.ones((5, 5), np.uint8)       # "pincel" 5x5 para limpiar ruido en las mascaras
FUENTE = cv2.FONT_HERSHEY_SIMPLEX        # letra para escribir textos sobre el video
C_MAGENTA = (255, 0, 255)
C_AMARILLO = (0, 255, 255)