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
from config import FRANJAS, VELOCIDAD_AUTO


class Memoria:
    def __init__(self):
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
        # Estado general y orden recibida
        self.estado = "ESPERANDO"
        self.meta = None                # id del tag de la estacion a la que debe llegar
        self.lado_estaciones = None     # "izquierda" si vio el tag 12 o 13
        self.frames_ok = 0
        self.perdido_frames = 0
        self.t_ref = 0.0
        self.t_libre = None
        self.ultima_accion = "-"
        # Llegada a la meta
        self.ultimo_tam_meta = 0.0      # ultimo tamano (px) con el que se vio el tag de la meta
        self.frames_sin_meta = 0        # frames seguidos sin ver el tag de la meta
        # Movimiento suavizado
        self.ultimo_cmd = (0, 0, 0)
        self.lat_f = 0.0
        self.giro_f = 0.0
        self.av_f = float(VELOCIDAD_AUTO)
        self.ultima_curva = 0           # +1 = la ultima curva iba a la derecha, -1 = a la izquierda
        # Curvas
        self.modo_curva = False         # True mientras toma una curva (ignora la linea azul)
        self.curva_dir = 1              # +1 = curva a la derecha, -1 = a la izquierda
        self.curva_frames = 0
        self.recta_frames = 0
        self.t_perdido_curva = None     # desde cuando no ve lineas estando en una curva
        # Carril: separacion roja-azul aprendida por franja
        self.semi = [None] * FRANJAS
        # Obstaculos
        self.ref_suelo = None           # color tipico del suelo (Lab), se aprende con el camino libre
        self.obstaculo = False          # True cuando hay un obstaculo confirmado
        self.obst_frac = 0.0
        self.obst_cm_val = None         # distancia estimada al obstaculo mas cercano (cm) o None
        self.obst_cnt = 0
        self.libre_cnt = 0
        # Tags
        self.ignorar_hasta = {}
        self.contador_tags = {}


mem = Memoria()
