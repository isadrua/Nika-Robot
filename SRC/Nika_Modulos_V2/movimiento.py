"""
movimiento.py  -  COMO SE MUEVE NIKA
=====================================
Convierte lo que ve la camara (desvio y curva) en ordenes de movimiento:
   avance, lateral y giro, cada uno de -100 a 100.
Tambien sabe frenar y decide si Nika esta en "modo curva".
Este modulo NO decide *que* hacer (eso es decisiones.py); solo sabe *como* moverse.
"""
import time

from config import (VELOCIDAD_AUTO, VELOCIDAD_CURVA_MIN, K_CURVA, GANANCIA_LATERAL, GANANCIA_GIRO, GANANCIA_GIRO_RECTA, ZONA_MUERTA_RUMBO_RECTA_PX,
                    ZONA_MUERTA_PX, ZONA_MUERTA_RUMBO_PX, LATERAL_MAX, GIRO_MAX, SUAVIZADO,
                    ABRIR_CURVA_DER_PX, ABRIR_CURVA_IZQ_PX, GIRO_MIN_CURVA, VELOCIDAD_MAX_CURVA, CURVA_SESGO_ROJA_PX, CURVA_ENTRAR_PX, CURVA_SALIR_PX, CURVA_FRAMES_ENTRAR,
                    CURVA_FRAMES_SALIR, PERIODO_CMD_S, GANANCIA_LATERAL_RECTA, ZONA_MUERTA_RECTA_PX, LATERAL_MAX_RECTA, SUAVIZADO_RECTA,
                    MODO_RECTA_RAPIDO, GANANCIA_GIRO_RECTA_RAPIDA, ZONA_MUERTA_RUMBO_RECTA_RAPIDA_PX,
                    GIRO_CON_RUMBO_CERCANO, ABRIR_CURVA_SALIDA_SUAVE, GIRO_MEZCLA_LEJOS, GIRO_MIN_SOLO_AL_SALIR)
from config import CURVA_ESPERA_GIRO_S, CURVA_RAMPA_GIRO_S, CURVA_SALIDA_S, CURVA_GIRO_SALIDA
import config as _cfg
from memoria import mem
import comunicacion
import registro


# Sesgo hacia el centro/derecha del carril para dejar mas margen a la linea azul.
# El codigo resta este valor al error, por eso un valor negativo desplaza el objetivo a la derecha.
SESGO_LATERAL_PX = getattr(_cfg, "SESGO_LATERAL_PX", -20)
SOLO_CURVAS_IZQUIERDA = getattr(_cfg, "SOLO_CURVAS_IZQUIERDA", True)   # la pista solo tiene curvas a la izquierda
ERROR_MAX_PX = getattr(_cfg, "ERROR_MAX_PX", 120)                       # tope del desvio (en el registro llegaba a -528 px)


def sentido_recuperacion():
    """En esta pista nunca invertir la busqueda hacia la derecha."""
    if SOLO_CURVAS_IZQUIERDA:
        return -1
    if mem.modo_curva:
        return mem.curva_dir
    return mem.ultima_curva or -1


def recuperar_curva(ahora):
    """Sin imagen no avanzar a ciegas: girar en el sitio hacia el interior."""
    fuerza = min(35, max(25, abs(mem.ultimo_cmd[2])))
    enviar_continuo(0, 0, sentido_recuperacion() * fuerza, ahora)


def limitar(valor, maximo):
    """Recorta valor para que quede entre -maximo y +maximo."""
    return max(-maximo, min(maximo, valor))


# ---------- Frenar y mandar ordenes ----------
def frenar():
    """Frena los 4 motores a la vez."""
    mem.inicio_curva_s = None
    mem.ultimo_cmd = (0, 0, 0)
    return comunicacion.parar_esp32()


def mantener_frenado():
    """Ya llego: repite la orden de freno cada medio segundo por seguridad."""
    ahora = time.time()
    if ahora - mem.t_ult_freno >= 0.5:
        mem.t_ult_freno = ahora
        comunicacion.parar_esp32()


def enviar_continuo(av, lat, giro, ahora):
    """Manda la orden continua como mucho cada PERIODO_CMD_S (es tambien el
    'latido' que mantiene vivo al robot: si dejan de llegar, la ESP32 frena)."""
    mem.ultimo_cmd = (av, lat, giro)
    if ahora - mem.t_ult_envio >= PERIODO_CMD_S:
        mem.t_ult_envio = ahora
        comunicacion.mandar_movimiento(av, lat, giro, "auto")


# ---------- Curvas ----------
def _avanzando_tag6():
    return (mem.estado.startswith("MANIOBRA") and mem.fase_tag == "AVANCE"
            and mem.tag_giro_activo == 6)


def actualizar_modo_curva(info):
    """Confirma la curva con el tramo cercano y rearma la espera para cada entrada."""
    avance_tag6 = _avanzando_tag6()
    siguiendo_carril = mem.estado == "NAVEGANDO" or avance_tag6
    if not siguiendo_carril or not info["carril"]:
        mem.salida_curva_s = None
        mem.curva_frames = mem.recta_frames = 0
        # El tag 6 usa la curva activa para recuperarse si pierde la imagen.
        if not (avance_tag6 and mem.modo_curva):
            mem.inicio_curva_s = None
        if not siguiendo_carril and mem.estado != "OBSTACULO":
            mem.modo_curva = False
        return
    cerca = info.get("rumbo_cerca", info["rumbo"])
    sentido = 1 if cerca > 0 else -1
    ahora = time.monotonic()
    fuerte = abs(cerca) >= CURVA_ENTRAR_PX and (cerca < 0 or not SOLO_CURVAS_IZQUIERDA)   # rumbo > 0 (derecha) = ruido
    if mem.modo_curva:
        recta_confirmada = mem.salida_curva_s is not None and ahora - mem.salida_curva_s >= 0.18
        siguiente = fuerte and (sentido != mem.curva_dir or recta_confirmada)
        if mem.inicio_curva_s is None or siguiente:
            mem.modo_curva = False
        elif cerca * mem.curva_dir >= CURVA_SALIR_PX:
            mem.recta_frames = 0
            mem.salida_curva_s = None
            return
        else:
            mem.recta_frames += 1
            if mem.salida_curva_s is None:
                mem.salida_curva_s = ahora
            if ahora - mem.salida_curva_s < CURVA_SALIDA_S:
                return
            mem.modo_curva = False
        mem.curva_frames = 0
        mem.inicio_curva_s = mem.salida_curva_s = None

    if not fuerte:
        mem.curva_frames = 0
        mem.inicio_curva_s = None
        return
    if mem.curva_frames == 0 or sentido != mem.sentido_entrada_curva:
        mem.inicio_curva_s = ahora
        mem.sentido_entrada_curva = sentido
        mem.curva_frames = 0
    mem.curva_frames += 1
    mem.recta_frames = 0
    mem.curva_dir = sentido
    mem.modo_curva = mem.curva_frames >= CURVA_FRAMES_ENTRAR


# ---------- Del carril a las ruedas ----------
def calcular_mando(info):
    """Del carril saca (avance, lateral, giro) en porcentaje:
       - desvio (error) -> desplazamiento lateral
       - curva (rumbo)  -> giro, y en curvas cerradas baja la velocidad
    Todo se suaviza y se limita para que ninguna rueda invierta su giro mientras
    avanza (cada inversion es un pico de corriente)."""
    # CURVA: se mide y se mueve como siempre (error con 3 franjas, rumbo con todas). RECTA: valores mas rapidos
    # y mirando casi solo lo cercano. "Curva" = modo curva o rumbo grande (el rumbo de siempre decide).
    navegando = mem.estado == "NAVEGANDO" or _avanzando_tag6()
    zona_curva = mem.modo_curva or abs(info["rumbo"]) >= CURVA_ENTRAR_PX
    if navegando:
        rumbo_cerca = info.get("rumbo_cerca", info["rumbo"])
        # Empieza a girar desde el primer frame con curva cercana. La confirmacion
        # de mem.modo_curva sigue controlando cuando se ignora la linea azul.
        curva_detectada = abs(rumbo_cerca) >= CURVA_ENTRAR_PX
        if SOLO_CURVAS_IZQUIERDA:
            curva_detectada = rumbo_cerca <= -CURVA_ENTRAR_PX
        zona_curva = mem.modo_curva or mem.curva_frames > 0 or curva_detectada
    if zona_curva or not MODO_RECTA_RAPIDO:
        error, rumbo = info["error"], info["rumbo"]
        gan_lat, zm_lat, lat_max, suav = GANANCIA_LATERAL, ZONA_MUERTA_PX, LATERAL_MAX, SUAVIZADO
    else:
        error, rumbo = info.get("error_recta", info["error"]), info.get("rumbo_recta", info["rumbo"])
        gan_lat, zm_lat, lat_max, suav = GANANCIA_LATERAL_RECTA, ZONA_MUERTA_RECTA_PX, LATERAL_MAX_RECTA, SUAVIZADO_RECTA
    # Rumbo "efectivo": el que decide el giro y el empuje hacia afuera. Es el de las franjas CERCANAS mas un poco
    # (GIRO_MEZCLA_LEJOS) de lo que se ve al fondo: esa pizca de anticipacion amortigua la salida de la curva.
    rumbo_ef = rumbo
    if GIRO_CON_RUMBO_CERCANO and "rumbo_cerca" in info and (zona_curva or not MODO_RECTA_RAPIDO):
        cerca = info["rumbo_cerca"]
        rumbo_ef = cerca + GIRO_MEZCLA_LEJOS * (rumbo - cerca)
    curva_pista = zona_curva and navegando
    entrada = 1.0
    if curva_pista:
        ahora = time.monotonic()
        margen = 0.18  # fraccion del ancho a partir de la cual anticipar el giro
        urgencia = 0.0
        if "extremos_roja" in info and mem.salida_curva_s is None and rumbo_ef * mem.curva_dir > 0:
            izquierda, derecha = info["extremos_roja"]
            distancia = izquierda if mem.curva_dir < 0 else 1.0 - derecha
            urgencia = max(0.0, min(1.0, 1.0 - distancia / margen))
        espera = CURVA_ESPERA_GIRO_S * (1.0 - 0.5 * urgencia)
        transcurrido = ahora - mem.inicio_curva_s - espera
        entrada = min(1.0, max(0.0, transcurrido / CURVA_RAMPA_GIRO_S))
        # Dos franjas cercanas para centrar el chasis aun mientras espera para girar.
        error = info.get("error_recta", error)
        gan_lat, zm_lat = GANANCIA_LATERAL_RECTA, ZONA_MUERTA_RECTA_PX
    elif navegando:
        rumbo_ef = info.get("rumbo_cerca", rumbo)
    if mem.modo_curva:
        # se abre la curva: el objetivo se corre hacia AFUERA (a la izquierda en una curva a la
        # derecha y al reves). Mas fuerte cuanto mas cerrada es la curva.
        # Ademas, el sesgo extra hacia la roja (si se configura) vale para las curvas a ambos lados.
        fuerza = min(1.0, abs(rumbo_ef) / (2.0 * CURVA_ENTRAR_PX))
        if ABRIR_CURVA_SALIDA_SUAVE:
            # al salir (frames de recta seguidos) el empuje hacia afuera se va quitando, igual que el giro minimo
            fuerza *= max(0.0, 1.0 - mem.recta_frames / float(CURVA_FRAMES_SALIR))
        abrir = ABRIR_CURVA_DER_PX if mem.curva_dir > 0 else ABRIR_CURVA_IZQ_PX
        error = error - mem.curva_dir * abrir * fuerza * entrada + CURVA_SESGO_ROJA_PX * fuerza
    error = error - SESGO_LATERAL_PX          # valor negativo empuja hacia el centro/derecha del carril
    # Un centimetro adicional hacia la izquierda, segun la escala cerca del robot.
    semianchos = [s for s in mem.semi[-_cfg.PUNTOS_GUIA_RECTA:] if s is not None]
    if semianchos and _cfg.ANCHO_CARRIL_CM > 0:
        error -= 2 * sum(semianchos) / len(semianchos) / _cfg.ANCHO_CARRIL_CM
    error = limitar(error, ERROR_MAX_PX)      # un desvio absurdo (linea fuera de la imagen) no debe disparar el lateral
    lat = 0.0 if abs(error) < zm_lat else error * gan_lat * 1.20
    # En RECTA (sin curva) se usa el giro suave de siempre; asi no zigzaguea y centra bien. En cuanto la
    # curva es seria (rumbo >= CURVA_ENTRAR_PX) o ya esta en modo curva, se usa el giro fuerte de curvas.
    if zona_curva:
        gan_giro, zona_muerta = GANANCIA_GIRO * 1.15, ZONA_MUERTA_RUMBO_PX
    elif MODO_RECTA_RAPIDO:
        gan_giro, zona_muerta = GANANCIA_GIRO_RECTA_RAPIDA, ZONA_MUERTA_RUMBO_RECTA_RAPIDA_PX
    else:
        gan_giro, zona_muerta = GANANCIA_GIRO_RECTA, ZONA_MUERTA_RUMBO_RECTA_PX
    giro = 0.0 if abs(rumbo_ef) < zona_muerta else rumbo_ef * gan_giro
    if curva_pista and giro * mem.curva_dir > 0 and "extremos_roja" in info:
        giro *= 1.10 + 0.10 * urgencia
    if navegando and not zona_curva and abs(info["rumbo"]) >= CURVA_SALIR_PX:
        giro = 0.0
    if curva_pista and mem.salida_curva_s is not None:
        # Solo prolongar un giro que ya comenzo. Mantenerlo durante media salida
        # y retirarlo gradualmente durante la segunda mitad.
        progreso = (ahora - mem.salida_curva_s) / CURVA_SALIDA_S
        entrada = min(entrada, max(0.0, (mem.salida_curva_s - mem.inicio_curva_s
                                         - CURVA_ESPERA_GIRO_S) / CURVA_RAMPA_GIRO_S))
        fuerza_salida = min(1.0, max(0.0, 2 * (1 - progreso)))
        giro = mem.curva_dir * max(giro * mem.curva_dir, CURVA_GIRO_SALIDA * fuerza_salida)
        # Con el borde rojo a la derecha, un centro cercano a la izquierda
        # indica deriva hacia el rojo. Anticipar la correccion justo al salir.
        desvio_cerca = info.get("error_recta", info["error"])
        if desvio_cerca < -0.5 * zm_lat and entrada > 0:
            refuerzo = min(5.0, -desvio_cerca * 0.4)
            lat -= refuerzo * fuerza_salida * entrada

    lat = limitar(lat, lat_max)
    giro = limitar(giro, GIRO_MAX)
    av = max(VELOCIDAD_CURVA_MIN, VELOCIDAD_AUTO - K_CURVA * abs(rumbo))
    if mem.modo_curva:
        av = min(av, VELOCIDAD_MAX_CURVA)
    suav_lat = SUAVIZADO_RECTA if curva_pista else suav
    mem.lat_f = (1 - suav_lat) * mem.lat_f + suav_lat * lat
    mem.giro_f = (1 - suav) * mem.giro_f + suav * giro * entrada
    if entrada == 0.0:
        mem.giro_f = 0.0
    mem.av_f = (1 - suav) * mem.av_f + suav * av
    tope = max(0, mem.av_f - 5)
    suma = abs(mem.lat_f) + abs(mem.giro_f)
    if suma > tope and suma > 0:
        k = tope / suma
        mem.lat_f *= k
        mem.giro_f *= k
    salida = int(round(mem.av_f)), int(round(mem.lat_f)), int(round(mem.giro_f))
    registro.anotar(round(registro.desde_inicio(), 2), mem.estado.split(":")[0], int(mem.modo_curva), mem.curva_dir,
                    mem.recta_frames, round(info["rumbo"], 1), round(info.get("rumbo_cerca", info["rumbo"]), 1),
                    round(rumbo_ef, 1), round(info["error"], 1), info["lineas"].replace(" ", "_"), *salida)
    return salida
