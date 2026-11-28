"""
memoria.py  -  LA MEMORIA COMPARTIDA DE NIKA
=============================================
Antes, todas las variables que el robot "recuerda" (en que estado esta, cual es su meta,
si ve un obstaculo, si esta en una curva...) eran variables sueltas en un solo archivo.
Ahora que el codigo esta dividido en modulos, todas viven aqui, en un solo objeto llamado  mem.

Cualquier modulo las lee y las cambia asi:

    from memoria import mem
    print(mem.estado)          # leer
    mem.estado = "NAVEGANDO"   # cambiar
"""
import threading

from config import FRANJAS, VELOCIDAD_AUTO


class Memoria:
    def __init__(self):
        # Cerrojo: el ciclo del robot y los botones de la web (otro hilo) nunca tocan la memoria a la vez
        self.cerrojo = threading.RLock()
        # ---- Control desde la pagina web ----
        self.freno_manual = False      # True tras pulsar PARAR en automatico: bloquea todo avance
        self.modo_manual = False       # True mientras se maneja con las flechas de la web

        # ---- Encoders (los llena comunicacion.py) ----
        self.tele = {"ok": False, "fallos": 0, "estado": 0, "t": 0.0,
                     "pulsos": [0, 0, 0, 0], "cm": [None] * 4, "vel": [0.0] * 4}

        # ---- Pedidos entre modulos ----
        self.pedir_calibracion = False  # True = en el proximo frame se aprende el color del suelo

        # ---- Cosas que NO se borran al reiniciar el recorrido ----
        self.t_inicio_nav = 0.0
        self.t_busqueda = 0.0
        self.t_ult_envio = 0.0
        self.t_ult_freno = 0.0
        self.estado_previo = "NAVEGANDO"
        self.ultimo_info = {"carril": False, "error": 0.0, "lineas": "ninguna"}

        # ---- Cosas que SI se borran al reiniciar ----
        self.reiniciar()

    def reiniciar(self):
        """Vuelve al estado inicial (boton Reiniciar de la web)."""
        # El reinicio puede ocurrir con el robot en otra posicion. Borra las
        # referencias visuales del frame anterior para que no cierre la busqueda
        # del carril sobre una compuerta o curva que ya no corresponde.
        self.ultimo_info = {"carril": False, "error": 0.0, "lineas": "ninguna"}
        self.modo_curva = False
        self.curva_dir = 1
        self.inicio_curva_s = None
        self.salida_curva_s = None
        self.sentido_entrada_curva = 0
        self.curva_frames = self.recta_frames = 0
        self.t_perdido_curva = None
        self.prev_xr = [None] * FRANJAS
        self.prev_xa = [None] * FRANJAS
        self.prev_perdido = 0
        self.compuerta = None
        self.compuerta_perdido = 0
        self.lat_f = self.giro_f = 0.0
        self.av_f = float(VELOCIDAD_AUTO)
        self.ultimo_cmd = (0, 0, 0)
        # El ancho y la separacion de las lineas aprendidos se conservan.
        # Estado general y orden recibida
        self.estado = "ESPERANDO"
        self.meta = None                # id del tag de la estacion a la que debe llegar
        self.visto13_t = 0.0            # ultima vez (hora) que la camara vio el tag de indicacion
        self.hist13 = []                # tamano del tag 13 en los ultimos frames (None = no se vio)
        self.tag_giro_activo = None     # tag (6 o 7) cuya maniobra (avanzar + girar 90) esta en marcha; -1 = prueba de giro
        self.fase_tag = None            # fase de la maniobra: "AVANCE" | "PAUSA" | "GIRO"
        self.tag_ini_cm = None          # lectura de los encoders (cm) al empezar la fase actual
        self.t_fase = 0.0               # hora en que empezo la fase actual
        self.ultimo_giro_tag = {}
        self.t13 = None                 # tag 13: None = no visto | "armado" | "girando" | "hecho"
        self.t13_inicio = 0.0
        self.tam13_max = 0.0
        self.frames_sin13 = 0
        self.frames_ok13 = 0
        self.aviso13 = False
        self.hist_orden = {}            # id de tag de ORDEN -> lista de True/False: se vio o no en los ultimos ORDEN_VENTANA frames
        self.armado_tam = {}            # tags de giro (6, 7) ya vistos pero que aun no empiezan la curva: id -> mayor tamano visto (px)
        self.avance_restante_s = 0.0    # segundos pendientes al frenar por un obstaculo
        self.armado_t = {}              # id -> ultima vez (hora) que se vio
        self.frames_ok = 0
        self.perdido_frames = 0
        self.t_ref = 0.0
        self.t_libre = None
        self.ultima_accion = "-"
        # Estaciones: aproximacion lenta, faro IR, pulsos y salida
        self.meta_armada = False        # True = ya reconocio el tag de su estacion: la aproximacion lenta empieza cuando DEJA de verlo
        self.meta_visto_t = 0.0         # ultima vez (reloj monotonico) que vio el tag de su estacion
        self.aprox_hasta = 0.0          # hasta cuando (hora) sigue en aproximacion lenta buscando el faro (se renueva al ver el tag de su estacion)
        self.estacion_cercana = None    # id del tag de la estacion frente a la que freno (None = ninguna)
        self.estacion_salida = None     # estacion en la que esta esperando la condicion del final de carrera para arrancar
        self.descargado_desde = None    # desde cuando el final de carrera marca "descargado" (para los 2 s de precaucion)
        self.comm_perdida = False       # True mientras la ESP32 no contesta (al volver reanuda sola)
        self.estacion_omitida = None    # estacion que ya atendio: no se vuelve a parar en ella hasta dejar de verla
        self.omitida_visto_en = 0.0     # ultima vez (hora) que se vio la estacion omitida
        self.intercambio_ir = None      # intercambio de pulsos en curso (lo maneja estaciones_ir.py)
        self.aprox_modo = ""            # como se esta aproximando: pulsos / continuo (solo para la web)
        self.ir_rx = False              # el receptor IR ve luz ahora (se copia cada ciclo, solo para la web)
        self.ir_tx = False              # el emisor IR esta encendido ahora
        self.ir_racha = 0.0             # segundos seguidos que lleva viendo luz
        self.ir_ultima = 0.0            # duracion de la ultima racha de luz terminada
        self.faro_freno = False         # True = el hilo IR frenó al ver el faro: se bloquean las ordenes AUTO de avance hasta que decisiones.py toma el control
        self.faro_visto = False         # True mientras el receptor IR ve la luz continua del faro (solo para mostrarlo en la web)
        self.orden_consumida = None     # tag de orden ya cumplido: no se vuelve a aceptar mientras siga a la vista
        self.ultimo_tam_meta = 0.0      # ultimo tamano (px) con el que se vio el tag de la meta
        self.hist_meta = []             # tamano del tag de la meta en los ultimos frames (None = no se vio)
        # Movimiento suavizado
        self.ultimo_cmd = (0, 0, 0)
        self.lat_f = 0.0
        self.giro_f = 0.0
        self.av_f = float(VELOCIDAD_AUTO)
        self.ultima_curva = 0           # +1 = la ultima curva iba a la derecha, -1 = a la izquierda
        # Curvas
        self.modo_curva = False         # True mientras toma una curva (ignora la linea azul)
        self.curva_dir = 1              # +1 = curva a la derecha, -1 = a la izquierda
        self.inicio_curva_s = None      # reloj monotonico al detectar la entrada de una curva
        self.salida_curva_s = None      # inicio de recta visible tras un giro activo
        self.sentido_entrada_curva = 0
        self.curva_frames = 0
        self.recta_frames = 0
        self.t_perdido_curva = None     # desde cuando no ve lineas estando en una curva
        # Carril: separacion roja-azul aprendida por franja
        self.semi = [None] * FRANJAS
        self.semi_rechazos = [0] * FRANJAS   # frames seguidos en que la medida de esa franja no cuadro con la aprendida
        # Filtro de agentes externos: donde estaban las lineas en el frame anterior y que tan anchas son
        self.prev_xr = [None] * FRANJAS      # x de la linea roja por franja (frame anterior)
        self.prev_xa = [None] * FRANJAS      # x de la linea azul por franja (frame anterior)
        self.prev_perdido = 0                # frames seguidos sin carril
        self.w_rojo = [None] * FRANJAS       # ancho tipico (px) de la linea roja por franja
        self.w_azul = [None] * FRANJAS       # ancho tipico (px) de la linea azul por franja
        # Carril del frame anterior (zona donde se espera la pista; ignora lo de afuera)
        self.compuerta = None
        self.compuerta_perdido = 0
        # Obstaculos
        self.ref_suelo = None           # color tipico del suelo (Lab), se aprende con el camino libre
        self.t_auto_suelo = 0.0         # ultima vez que se corrigio solo la referencia del suelo
        self.obstaculo = False          # True cuando hay un obstaculo confirmado
        self.obst_frac = 0.0
        self.obst_cm_val = None         # distancia estimada al obstaculo mas cercano (cm) o None
        self.obst_cnt = 0
        self.libre_cnt = 0
        # Tags
        self.contador_tags = {}


mem = Memoria()