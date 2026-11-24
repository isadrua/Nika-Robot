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
                    MODO_RECTA_RAPIDO, GANANCIA_GIRO_RECTA_RAPIDA, ZONA_MUERTA_RUMBO_RECTA_RAPIDA_PX)
from memoria import mem
import comunicacion


def limitar(valor, maximo):
    """Recorta valor para que quede entre -maximo y +maximo."""
    return max(-maximo, min(maximo, valor))


# ---------- Frenar y mandar ordenes ----------
def frenar():
    """Frena los 4 motores a la vez."""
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
def rumbo_de_control(info):
    # La direccion bajo las ruedas pesa mas que el tramo visible por delante.
    return 0.3 * info["rumbo"] + 0.7 * info.get("rumbo_recta", info["rumbo"])


def actualizar_modo_curva(info):
    """Entra en modo curva cuando la curva (rumbo) es grande varios frames seguidos y sale
    cuando vuelve a ser recta varios frames seguidos (asi no parpadea entre uno y otro)."""
    if mem.estado == "OBSTACULO":
        return                              # parado: se queda como estaba
    if mem.estado not in ("NAVEGANDO", "APROXIMANDO"):
        mem.modo_curva = False
        mem.curva_frames = 0
        mem.recta_frames = 0
        return
    if not info["carril"]:
        return                              # sin lineas: se queda como estaba
    r = rumbo_de_control(info)
    if abs(r) >= CURVA_SALIR_PX:
        mem.curva_dir = 1 if r > 0 else -1
    if abs(r) >= CURVA_ENTRAR_PX:
        mem.curva_frames += 1
        mem.recta_frames = 0
    elif abs(r) < CURVA_SALIR_PX:
        mem.recta_frames += 1
        mem.curva_frames = 0
    if not mem.modo_curva and mem.curva_frames >= CURVA_FRAMES_ENTRAR:
        mem.modo_curva = True
        print("Curva a la", "derecha" if mem.curva_dir > 0 else "izquierda", ": ignoro la linea azul")
    elif mem.modo_curva and mem.recta_frames >= CURVA_FRAMES_SALIR:
        mem.modo_curva = False
        print("Fin de la curva: vuelvo a guiarme por las dos lineas")


# ---------- Del carril a las ruedas ----------
def calcular_mando(info):
    """Del carril saca (avance, lateral, giro) en porcentaje:
       - desvio (error) -> desplazamiento lateral
       - curva (rumbo)  -> giro, y en curvas cerradas baja la velocidad
    Todo se suaviza y se limita para que ninguna rueda invierta su giro mientras
    avanza (cada inversion es un pico de corriente)."""
    # CURVA: se mide y se mueve como siempre (error con 3 franjas, rumbo con todas). RECTA: valores mas rapidos
    # y mirando casi solo lo cercano. "Curva" = modo curva o rumbo grande (el rumbo de siempre decide).
    zona_curva = mem.modo_curva or max(abs(info["rumbo"]), abs(rumbo_de_control(info))) >= CURVA_ENTRAR_PX
    if zona_curva or not MODO_RECTA_RAPIDO:
        error, rumbo = info["error"], rumbo_de_control(info)
        gan_lat, zm_lat, lat_max, suav = GANANCIA_LATERAL, ZONA_MUERTA_PX, LATERAL_MAX, SUAVIZADO
    else:
        error, rumbo = info.get("error_recta", info["error"]), info.get("rumbo_recta", info["rumbo"])
        gan_lat, zm_lat, lat_max, suav = GANANCIA_LATERAL_RECTA, ZONA_MUERTA_RECTA_PX, LATERAL_MAX_RECTA, SUAVIZADO_RECTA
    if zona_curva:
        # se abre la curva: el objetivo se corre hacia AFUERA (a la izquierda en una curva a la
        # derecha y al reves). Mas fuerte cuanto mas cerrada es la curva.
        # Ademas, el sesgo extra hacia la roja (si se configura) vale para las curvas a ambos lados.
        fuerza = min(1.0, abs(rumbo) / (2.0 * CURVA_ENTRAR_PX))
        sentido = 1 if info["rumbo"] >= 0 else -1
        # Al salir, si las franjas proximas aun doblan mas que las lejanas,
        # retire el desplazamiento exterior y centrese con el carril proximo.
        cerca = info.get("rumbo_recta", rumbo)
        if abs(cerca) > abs(info["rumbo"]):
            fuerza *= abs(info["rumbo"]) / max(1.0, abs(cerca))
            error = info.get("error_recta", error)
        abrir = ABRIR_CURVA_DER_PX if sentido > 0 else ABRIR_CURVA_IZQ_PX
        error = error - sentido * abrir * fuerza + CURVA_SESGO_ROJA_PX * fuerza
    lat = 0.0 if abs(error) < zm_lat else error * gan_lat
    # En RECTA (sin curva) se usa el giro suave de siempre; asi no zigzaguea y centra bien. En cuanto la
    # curva es seria (rumbo >= CURVA_ENTRAR_PX) o ya esta en modo curva, se usa el giro fuerte de curvas.
    if zona_curva:
        gan_giro, zona_muerta = GANANCIA_GIRO, ZONA_MUERTA_RUMBO_PX
    elif MODO_RECTA_RAPIDO:
        gan_giro, zona_muerta = GANANCIA_GIRO_RECTA_RAPIDA, ZONA_MUERTA_RUMBO_RECTA_RAPIDA_PX
    else:
        gan_giro, zona_muerta = GANANCIA_GIRO_RECTA, ZONA_MUERTA_RUMBO_RECTA_PX
    giro = 0.0 if abs(rumbo) < zona_muerta else rumbo * gan_giro
    if mem.modo_curva and GIRO_MIN_CURVA > 0:
        # la camara ve la pista ANTES de que el robot llegue: al final de la curva ya ve recta
        # adelante pero el robot todavia esta girando. Se mantiene un giro minimo en el sentido de
        # la curva y se va quitando poco a poco mientras sale (segun los frames de recta).
        resto = max(0.0, 1.0 - mem.recta_frames / float(CURVA_FRAMES_SALIR))
        if abs(giro) < GIRO_MIN_CURVA * resto:
            giro = mem.curva_dir * GIRO_MIN_CURVA * resto
    lat = limitar(lat, lat_max)
    giro = limitar(giro, GIRO_MAX)
    av = max(VELOCIDAD_CURVA_MIN, VELOCIDAD_AUTO - K_CURVA * abs(rumbo))
    if mem.modo_curva:
        av = min(av, VELOCIDAD_MAX_CURVA)
    mem.lat_f = (1 - suav) * mem.lat_f + suav * lat
    mem.giro_f = (1 - suav) * mem.giro_f + suav * giro
    mem.av_f = (1 - suav) * mem.av_f + suav * av
    tope = max(0, mem.av_f - 5)
    suma = abs(mem.lat_f) + abs(mem.giro_f)
    if suma > tope and suma > 0:
        k = tope / suma
        mem.lat_f *= k
        mem.giro_f *= k
    return int(round(mem.av_f)), int(round(mem.lat_f)), int(round(mem.giro_f))