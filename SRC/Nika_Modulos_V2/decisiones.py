"""
decisiones.py  -  EL CEREBRO DE NIKA (que hacer en cada momento)
==================================================================
Es una "maquina de estados". Nika siempre esta en UN estado y en cada frame decidir() mira
lo que ve la camara y decide que hacer:

    ESPERANDO   -> espera ver el carril unos frames y arranca
    NAVEGANDO   -> sigue el carril, lee ordenes, vigila obstaculos y busca su estacion
                   (al leer el tag de su estacion baja la velocidad y busca el faro IR)
    BUSCANDO    -> perdio el carril: gira en el lugar para encontrarlo
    OBSTACULO   -> hay algo en el camino: frenada, espera a que se retire
    MANIOBRA    -> tag 6 o 7: avanza por tiempo, frena y gira 90 grados a la izquierda en el sitio
    ESTACION_IR -> detecto el faro y freno: manda los pulsos de su estacion y espera los 9 pulsos de la base
                   (la base los manda al terminar la carga/descarga; no contesta nada mas)
    ESTACION_SALIDA -> ya recibio los 9 pulsos: espera la condicion del final de carrera para arrancar
                   (carga: debe estar CARGADO | descarga: debe estar DESCARGADO y pasan 2 s mas)
    DETENIDO    -> algo fallo (no encuentra el carril, error del IR...) o se pulso PARAR
    MANUAL      -> manda la persona desde la web

Si la ESP32 deja de contestar, Nika frena y ESPERA; cuando vuelve a contestar reanuda sola.
"""
import time
from statistics import median

from config import (TAGS, ORDEN_A_ESTACION, ACEPTAR_NUEVAS_ORDENES, FRAMES_CONFIRMAR_TAG, FRAMES_PARA_ARRANCAR,
                    FALLOS_COMUNICACION, ESPERA_LIBRE_S, BUSQUEDA_MAX_S, BUSQUEDA_FASE1_S,
                    VELOCIDAD_BUSQUEDA, VELOCIDAD_AUTO, VELOCIDAD_APROXIMACION, FRAMES_PERDIDO,
                    CURVA_PERDIDA_S, META_VENTANA, META_MIN_VISTAS,
                    TAG_INDICACION, TAG13_IZQUIERDA_ESTACIONES,
                    TAG13_PERDIDA_RATIO, TAG13_VENTANA,
                    TAG_GIRO_PX, TAG_GIRO_MEMORIA_S, VELOCIDAD_APROX_TAG, ORDEN_VENTANA, ORDEN_MIN_VISTAS,
                    TAG_AVANCE_S, TAG_AVANCE_VEL, TAG_AVANCE_SEGUIR_CARRIL, TAG_PAUSA_S,
                    GIRO_90_CM, GIRO_VEL, GIRO_ANTICIPO_CM, TAG_GIRO_TIMEOUT_S,
                    IR_ACTIVO, IR_OMITIR_OLVIDAR_S, APROX_MEMORIA_S,
                    ESTACIONES_CARGA, CARGA_ESPERA_DESCARGADO_S,
                    TAG_AVANCE_TRAS_PERDERLO, TAG_PERDIDO_S)
from config import RECTA_AVANCE_CAUTELA, RECTA_RAMPA_INICIAL_S
from config import APROX_PULSOS, APROX_AV_PULSO, APROX_ON_S, APROX_OFF_S
import config as _cfg
SESGO_LATERAL_PX = getattr(_cfg, "SESGO_LATERAL_PX", 12)   # igual que en movimiento.py
APROX_AL_PERDER_TAG = getattr(_cfg, "APROX_AL_PERDER_TAG", True)   # True = la aproximacion lenta empieza al DEJAR de ver el tag
APROX_PERDIDO_S = getattr(_cfg, "APROX_PERDIDO_S", 0.4)            # segundos sin ver el tag para darlo por pasado
APROX_PULSOS_EN_CURVA = getattr(_cfg, "APROX_PULSOS_EN_CURVA", True)   # True = los pasitos tambien en curva
from memoria import mem
import movimiento
import comunicacion
from sensores import esta_cargado


# =====================================================================
#  Tags y ordenes
# =====================================================================
def actualizar_tags(vistos):
    """Solo cree en un tag cuando lo ve varios frames. Un frame sin verlo NO borra lo acumulado
    (resta 1), porque con el robot en movimiento los tags parpadean. Devuelve los ids confirmados."""
    # El tag de indicacion se anota en CADA frame, en cualquier estado (navegando, esquivando, etc.)
    # y basta verlo UNA vez: asi no se pierde aunque la camara lo vea apenas un instante.
    tam13 = vistos.get(TAG_INDICACION)
    mem.hist13.append(tam13)
    del mem.hist13[:-TAG13_VENTANA]
    if tam13 is not None:
        mem.visto13_t = time.time()
    contador = mem.contador_tags
    tope = FRAMES_CONFIRMAR_TAG + 3
    for id_tag in list(contador):
        if id_tag not in vistos:
            contador[id_tag] = max(0, contador[id_tag] - 1)
    for id_tag in vistos:
        contador[id_tag] = min(tope, contador.get(id_tag, 0) + 1)
    confirmados = [i for i, c in contador.items() if c >= FRAMES_CONFIRMAR_TAG]
    # Los tags de ORDEN se aceptan con verlos ORDEN_MIN_VISTAS veces en los ultimos ORDEN_VENTANA frames
    # (no hace falta que sean seguidos): con el robot en movimiento el tag se ve muy poco tiempo.
    for id_tag in ORDEN_A_ESTACION:
        h = mem.hist_orden.setdefault(id_tag, [])
        h.append(id_tag in vistos)
        del h[:-ORDEN_VENTANA]
        if sum(h) >= ORDEN_MIN_VISTAS and id_tag not in confirmados:
            confirmados.append(id_tag)
    return confirmados


def leer_ordenes(confirmados):
    """Los tags de ORDEN fijan la meta."""
    if mem.orden_consumida not in confirmados:
        mem.orden_consumida = None                  # el tag ya no se ve: la proxima vez que aparezca vale como orden nueva
    for id_tag in confirmados:
        if id_tag in ORDEN_A_ESTACION and id_tag != mem.orden_consumida:
            if mem.meta is not None and not ACEPTAR_NUEVAS_ORDENES:
                continue            # ya tengo una orden: ignoro las otras hasta llegar
            nueva = ORDEN_A_ESTACION[id_tag]
            if mem.meta != nueva:
                mem.meta = nueva
                mem.ultimo_tam_meta = 0.0
                mem.aprox_hasta = 0.0
                mem.meta_armada = False
                mem.hist_meta = []
                mem.ultima_accion = "orden: " + TAGS[id_tag][0]
                print("Orden recibida:", TAGS[id_tag][0])


# =====================================================================
#  Tags 6 y 7: avanzar unos cm (encoders) y girar 90 grados a la izquierda en el sitio
# =====================================================================
def _giro_cm(inicio):
    """Cuanto ha girado Nika desde 'inicio': recorrido medio de las ruedas en cm, sin signo (en un giro
    en el sitio las ruedas van unas hacia adelante y otras hacia atras, todas la misma distancia)."""
    if inicio is None or not mem.tele["ok"]:
        return None
    recorridos = [abs(a - i) for a, i in zip(mem.tele["cm"], inicio) if a is not None and i is not None]
    if len(recorridos) < 2:
        return None
    return float(median(recorridos))


def _cambiar_fase(fase, estado, ahora):
    mem.fase_tag = fase
    mem.estado = estado
    mem.t_fase = ahora
    mem.tag_ini_cm = list(mem.tele["cm"]) if fase == "GIRO" else None


def iniciar_maniobra(tag, ahora):
    """Avanza durante el tiempo del tag y luego frena y gira sobre su eje."""
    mem.armado_tam.clear()
    mem.armado_t.clear()
    mem.tag_giro_activo = tag
    mem.ultimo_giro_tag[tag] = ahora
    mem.t13 = "girando"
    mem.t_ult_envio = 0.0
    mem.ultima_curva = -1
    if tag != TAG_INDICACION:
        mem.lat_f = mem.giro_f = 0.0
        mem.modo_curva = False
    mem.tag6_rectas = 0
    mem.tag6_contando = False
    duracion = TAG_AVANCE_S[tag]
    if duracion > 0:
        _cambiar_fase("AVANCE", "MANIOBRA: avanzo %g s (tag %d)" % (duracion, tag), ahora)
        mem.avance_restante_s = duracion
        mem.t_fase = time.monotonic()
    else:
        movimiento.frenar()
        _cambiar_fase("PAUSA", "MANIOBRA: freno antes de girar (tag %d)" % tag, ahora)


def iniciar_giro_prueba():
    """Solo para calibrar GIRO_90_CM: gira 90 grados a la izquierda ahora mismo (ruta /probar_giro)."""
    ahora = time.time()
    mem.armado_tam.clear()
    mem.armado_t.clear()
    mem.tag_giro_activo = -1
    mem.t_ult_envio = 0.0
    mem.lat_f = mem.giro_f = 0.0
    mem.modo_curva = False
    movimiento.frenar()
    _cambiar_fase("PAUSA", "MANIOBRA: prueba de giro de 90 grados", ahora)


def _abortar_maniobra(motivo):
    movimiento.frenar()
    print("Maniobra cancelada:", motivo)
    mem.tag_giro_activo = None
    mem.fase_tag = None
    mem.tag_ini_cm = None
    mem.estado = "DETENIDO: " + motivo


def _terminar_maniobra(girado_cm, ahora):
    movimiento.frenar()
    tag = mem.tag_giro_activo
    mem.tag_giro_activo = None
    mem.fase_tag = None
    mem.tag_ini_cm = None
    mem.armado_tam.clear()
    mem.armado_t.clear()
    if tag == -1:                                   # solo era la prueba de giro
        print("Prueba de giro: las ruedas recorrieron %.1f cm en promedio (GIRO_90_CM = %.1f)" % (girado_cm, GIRO_90_CM))
        mem.ultima_accion = "prueba de giro: ruedas %.1f cm. Mide cuantos grados giro de verdad" % girado_cm
        mem.estado = "DETENIDO: prueba de giro terminada"
        return
    print("Tag %d: giro de 90 grados listo (las ruedas recorrieron %.1f cm)" % (tag, girado_cm))
    mem.ultimo_giro_tag[tag] = ahora
    mem.t13 = "hecho"
    mem.estado = "NAVEGANDO"
    mem.perdido_frames = 0
    mem.lat_f = mem.giro_f = 0.0
    mem.t_perdido_curva = None
    mem.modo_curva = False
    mem.curva_frames = mem.recta_frames = 0
    mem.t_ult_envio = 0.0
    mem.ultima_curva = -1                           # si no ve carril, buscara primero hacia la izquierda
    mem.ultima_accion = "tag %d: giro listo, sigo el carril" % tag


def _avance_tag6(info, ahora):
    """No abandona el carril al ver el 6. Conserva el tiempo de avance y solo gira en recta estable."""
    reloj = time.monotonic()
    dt = max(0.0, reloj - mem.t_fase)
    mem.t_fase = reloj
    recta = (info["carril"] and info.get("referencia_cercana", True)
             and not mem.modo_curva and mem.curva_frames == 0
             and abs(info.get("rumbo_cerca", info["rumbo"])) < _cfg.CURVA_SALIR_PX
             and abs(info["rumbo"]) < _cfg.CURVA_ENTRAR_PX)
    mem.tag6_rectas = mem.tag6_rectas + 1 if recta else 0
    estable = mem.tag6_rectas >= 3
    if info["carril"] and mem.tag6_contando:
        # No contar pausas largas del proceso como avance real.
        mem.avance_restante_s = max(0.0, mem.avance_restante_s - min(dt, 0.25))
    mem.tag6_contando = False
    if not info["carril"]:
        if mem.modo_curva and CURVA_PERDIDA_S > 0:
            if mem.t_perdido_curva is None:
                mem.t_perdido_curva = ahora
            if ahora - mem.t_perdido_curva <= CURVA_PERDIDA_S:
                movimiento.recuperar_curva(ahora)
                mem.ultima_accion = "tag 6: recupero curva; reloj pausado"
                return True
        mem.perdido_frames += 1
        movimiento.frenar()
        mem.ultima_accion = "tag 6: espero recuperar el carril; reloj pausado"
        if mem.perdido_frames > FRAMES_PERDIDO:
            _abortar_maniobra("tag 6: carril perdido")
        return True
    mem.perdido_frames = 0
    mem.t_perdido_curva = None
    if estable and mem.avance_restante_s <= 0:
        movimiento.frenar()
        _cambiar_fase("PAUSA", "MANIOBRA: freno antes de girar (tag 6)", ahora)
        return True
    av, lat, giro = movimiento.calcular_mando(info)
    if not (mem.modo_curva or mem.curva_frames > 0):
        k = min(1.0, TAG_AVANCE_VEL / float(max(av, 1)))
        av, lat, giro = round(av * k), round(lat * k), round(giro * k)
    movimiento.enviar_continuo(av, lat, giro, ahora)
    mem.tag6_contando = av > 0
    mem.ultima_accion = ("tag 6: sigo carril, faltan %.1f s" % mem.avance_restante_s
                        if estable else "tag 6: termino curva / confirmo recta (%.1f s)" % mem.avance_restante_s)
    return True


def ejecutar_maniobra(info, ahora):
    """Estado MANIOBRA. Fases: AVANCE (por tiempo) -> PAUSA (frena un instante) -> GIRO (90 grados en el sitio)."""
    tag = mem.tag_giro_activo
    if mem.fase_tag == "AVANCE":
        if tag == TAG_INDICACION:
            return _avance_tag6(info, ahora)
        if tag == 7 and tag in info["tags"]:
            mem.avance_restante_s = TAG_AVANCE_S[tag]
            mem.t_fase = time.monotonic()
        restante = mem.avance_restante_s - (time.monotonic() - mem.t_fase)
        if restante <= 0:
            movimiento.frenar()
            _cambiar_fase("PAUSA", "MANIOBRA: freno antes de girar (tag %d)" % tag, ahora)
        else:
            av, lat, giro = TAG_AVANCE_VEL, 0, 0
            if tag in TAG_AVANCE_SEGUIR_CARRIL and info["carril"]:
                av2, lat2, giro2 = movimiento.calcular_mando(info)      # corrige con el carril, pero a la velocidad del avance
                k = min(1.0, TAG_AVANCE_VEL / float(max(av2, 1)))
                av, lat, giro = int(av2 * k), int(lat2 * k), int(giro2 * k)
            movimiento.enviar_continuo(av, lat, giro, ahora)
            mem.ultima_accion = "avance tag %d: faltan %.1f s" % (tag, restante)
    elif mem.fase_tag == "PAUSA":
        movimiento.mantener_frenado()
        if ahora - mem.t_fase >= TAG_PAUSA_S:
            nombre = "(tag %d)" % tag if tag != -1 else "(prueba)"
            _cambiar_fase("GIRO", "MANIOBRA: giro 90 grados a la izquierda " + nombre, ahora)
            mem.t_ult_envio = 0.0
    elif mem.fase_tag == "GIRO":
        girado = _giro_cm(mem.tag_ini_cm)
        if girado is None and ahora - mem.t_fase > 1.0:
            _abortar_maniobra("sin lectura de encoders en el giro")
        elif girado is not None and girado >= GIRO_90_CM - GIRO_ANTICIPO_CM:
            _terminar_maniobra(girado, ahora)
        elif ahora - mem.t_fase >= TAG_GIRO_TIMEOUT_S:
            _abortar_maniobra("no complete el giro (ruedas: %s cm de %.0f)" % ("?" if girado is None else "%.0f" % girado, GIRO_90_CM))
        else:
            movimiento.enviar_continuo(0, 0, -GIRO_VEL, ahora)         # giro negativo = a la izquierda
            grados = 0 if girado is None else int(90 * girado / GIRO_90_CM)
            mem.ultima_accion = "giro a la izquierda: ~%d de 90 grados" % grados
    else:
        _abortar_maniobra("maniobra sin fase")
    return True


def revisar_tags_giro(info, ahora):
    """Arma el tag al verlo y aplica el criterio de disparo configurado.
    El 6 solo se arma para descarga 3 o 4."""
    vistos = info["tags"]
    for tag in list(mem.ultimo_giro_tag):
        if tag in vistos:
            mem.ultimo_giro_tag[tag] = ahora
        elif ahora - mem.ultimo_giro_tag[tag] >= 2.0:
            del mem.ultimo_giro_tag[tag]
    # Olvida los tags 'armados' que dejaron de verse hace mas de TAG_GIRO_MEMORIA_S
    for tag in list(mem.armado_t):
        if tag not in vistos and ahora - mem.armado_t[tag] > TAG_GIRO_MEMORIA_S:
            mem.armado_t.pop(tag, None)
            mem.armado_tam.pop(tag, None)
    if not mem.armado_tam and mem.t13 == "armado":
        mem.t13 = None
    for tag in (7, TAG_INDICACION):
        if tag in mem.ultimo_giro_tag:
            continue
        if tag == TAG_INDICACION and mem.meta not in TAG13_IZQUIERDA_ESTACIONES:
            continue
        tam = vistos.get(tag)
        if tam is not None:                           # lo veo ahora: anoto el mayor tamano
            mem.armado_tam[tag] = max(mem.armado_tam.get(tag, 0.0), tam)
            mem.armado_t[tag] = ahora
            if mem.t13 is None:
                mem.t13 = "armado"
        if tag not in mem.armado_tam:
            continue
        px = TAG_GIRO_PX.get(tag, 0)
        if tag in TAG_AVANCE_TRAS_PERDERLO:
            # no empieza mientras lo vea: espera a que deje de verlo (habiendo estado cerca) un instante
            umbral = px if tag == 7 else TAG13_PERDIDA_RATIO * px
            ausencia = ahora - mem.armado_t[tag]
            espera = 0.6 if tag == 7 else TAG_PERDIDO_S
            llego = tam is None and mem.armado_tam[tag] >= umbral and ausencia >= espera
            if llego:
                if tag == TAG_INDICACION and (mem.estado != "NAVEGANDO" or not info["carril"]):
                    continue
                iniciar_maniobra(tag, ahora)
                if tag == TAG_INDICACION:
                    # Los 2 s incluyen la confirmacion de perdida del tag (0.3 s).
                    mem.avance_restante_s = max(0.0, mem.avance_restante_s - ausencia)
                elif tag == 7:
                    mem.avance_restante_s -= ausencia  # Contar desde la ultima lectura.
                return ejecutar_maniobra(info, ahora)
            continue
        if tam is not None:
            llego = tam >= px
        else:                                         # no lo veo: si ya estaba cerca, se salio de la imagen
            llego = mem.armado_tam[tag] >= TAG13_PERDIDA_RATIO * px
        if not llego:
            continue                                  # todavia lejos: sigue el carril normal
        iniciar_maniobra(tag, ahora)
        return ejecutar_maniobra(info, ahora)
    return False

# =====================================================================
#  Estaciones: baja la velocidad, reconoce el QR de destino, busca su faro, frena, manda pulsos, espera 9 pulsos
# =====================================================================
def _seguir_navegando(ahora, omitir, ir):
    """Vuelve a NAVEGANDO. Si omitir=True, la estacion que tenia delante se ignora hasta dejar de verla."""
    if comunicacion.faro_bloqueado() and not ir.liberar_freno():
        mem.estado = "DETENIDO: bloqueo IR no liberado"
        return
    if omitir:
        mem.estacion_omitida = mem.estacion_cercana
        mem.omitida_visto_en = ahora
    mem.estacion_cercana = None
    mem.intercambio_ir = None
    mem.aprox_hasta = 0.0
    mem.meta_armada = False
    mem.lat_f = mem.giro_f = 0.0
    mem.perdido_frames = 0
    mem.av_f = float(VELOCIDAD_APROXIMACION)
    mem.estado = "NAVEGANDO"


def revisar_estaciones(info, confirmados, ahora, ir):
    """Se llama en NAVEGANDO. Devuelve True si freno frente a la estacion.
    1) Al leer el tag de su estacion (mem.meta) activa la aproximacion: velocidad baja (VELOCIDAD_APROXIMACION).
    2) Sigue el carril y frena cuando detecta el faro de la base.
    El tag se reconoce con META_MIN_VISTAS veces en los ultimos META_VENTANA frames (no hace falta que sean seguidos)."""
    # La estacion que acaba de atender se ignora hasta dejar de verla (evita volver a frenar con el mismo faro)
    if mem.estacion_omitida is not None:
        if mem.estacion_omitida in info["tags"]:
            mem.omitida_visto_en = ahora
        elif ahora - mem.omitida_visto_en > IR_OMITIR_OLVIDAR_S:
            mem.estacion_omitida = None
    if mem.meta is None or not IR_ACTIVO or mem.estacion_omitida == mem.meta:
        return False

    tam = info["tags"].get(mem.meta)
    mem.hist_meta.append(tam)
    del mem.hist_meta[:-META_VENTANA]
    vistas = [t for t in mem.hist_meta if t is not None]
    reconocida = len(vistas) >= META_MIN_VISTAS or mem.meta in confirmados
    if tam is not None:
        mem.ultimo_tam_meta = tam
    instante = time.monotonic()
    if mem.aprox_hasta and instante >= mem.aprox_hasta:
        mem.aprox_hasta = 0.0
        mem.meta_armada = False              # no encontro el faro: se rearma al volver a ver el tag
        print("Faro no detectado en la ventana de aproximacion")
    if tam is not None and reconocida and not mem.aprox_hasta and not mem.meta_armada:
        mem.meta_armada = True
        print("QR de destino reconocido: la aproximacion lenta empieza al dejar de verlo")
    if tam is not None:
        mem.meta_visto_t = instante
        if mem.aprox_hasta:                  # ya aproximando y lo vuelve a ver: sigue la ventana
            mem.aprox_hasta = instante + APROX_MEMORIA_S
    if mem.meta_armada and not mem.aprox_hasta:
        # La aproximacion lenta empieza cuando DEJA de ver el tag (o apenas lo reconoce, si APROX_AL_PERDER_TAG = False)
        if not APROX_AL_PERDER_TAG or (tam is None and instante - mem.meta_visto_t >= APROX_PERDIDO_S):
            mem.aprox_hasta = instante + APROX_MEMORIA_S
            mem.meta_armada = False
            print("Tag dejado atras: aproximacion lenta, busco el faro")
    # El faro lo atiende exclusivamente el bloqueo prioritario, no esta rutina.
    return False


def prioridad_faro(info, confirmados, ir):
    """Cancela maniobras anteriores y atiende un STOP enclavado, en cualquier estado."""
    if not comunicacion.faro_bloqueado():
        return False
    mem.faro_freno = True
    mem.faro_visto = True
    if comunicacion.freno_faro_pendiente():
        comunicacion.parar_esp32()
        mem.ultima_accion = "IR prioritario: confirmando envio del STOP"
        return True
    if mem.freno_manual or mem.modo_manual or mem.estado.startswith("DETENIDO") or ir.error:
        movimiento.mantener_frenado()
        if not mem.estado.startswith("DETENIDO"):
            mem.estado = "DETENIDO: faro IR prioritario" if not ir.error else "DETENIDO: error IR"
        mem.ultima_accion = "bloqueo IR: robot detenido"
        return True
    ahora = time.time()
    if mem.estado == "ESTACION_IR":
        atender_estacion(ir, ahora)
        return True
    if mem.estado == "ESTACION_SALIDA":
        esperar_salida(ahora, ir)
        return True
    # No se reanuda un giro ni un desplazamiento pendiente despues de la parada.
    movimiento.frenar()
    mem.tag_giro_activo = mem.fase_tag = mem.tag_ini_cm = None
    mem.armado_tam.clear()
    mem.armado_t.clear()
    mem.avance_restante_s = 0.0
    mem.tag6_contando = False
    mem.tag6_rectas = 0
    mem.t13 = None
    mem.modo_curva = False
    mem.curva_frames = mem.recta_frames = 0
    mem.t_perdido_curva = None
    mem.lat_f = mem.giro_f = 0.0
    mem.aprox_hasta = 0.0
    mem.meta_armada = False
    destino, reconocida = ir.destino_faro
    if (destino is None or destino != mem.meta or mem.estacion_omitida == destino
            or not (reconocida or destino in confirmados)):
        mem.estado = "DETENIDO: faro IR sin estacion confirmada"
        mem.ultima_accion = "faro prioritario: no envio pulsos sin estacion confirmada"
        return True
    mem.estacion_cercana = destino
    mem.intercambio_ir = None
    mem.estado = "ESTACION_IR"
    mem.ultima_accion = "faro prioritario: maniobra cancelada, inicio protocolo"
    atender_estacion(ir, ahora)
    return True


def atender_estacion(ir, ahora):
    """Estado ESTACION_IR: parado frente a la base. Manda los pulsos de su estacion y espera los 9 pulsos
       que la base manda al terminar la carga/descarga (entonces sigue a ESTACION_SALIDA)."""
    movimiento.mantener_frenado()
    if mem.meta is None:
        mem.estado = "DETENIDO: estacion sin destino"
        return
    if ir.error:
        mem.estado = "DETENIDO: error IR"
        mem.ultima_accion = ir.error
        return
    intercambio = mem.intercambio_ir
    if intercambio is None:
        intercambio = ir.iniciar(
            mem.meta,
            lambda operacion: mem.intercambio_ir is operacion
            and mem.estado == "ESTACION_IR" and not mem.freno_manual and not mem.modo_manual,
        )
        mem.intercambio_ir = intercambio
        intercambio.continuar.set()
        mem.ultima_accion = "mando %d pulsos a mi estacion" % intercambio.pulsos
        print("Estacion IR: solicitud de %d pulsos" % intercambio.pulsos)
        return
    if intercambio.fase == "RECHAZADO":
        _seguir_navegando(ahora, omitir=True, ir=ir)
        mem.ultima_accion = "estacion rechazada: sigo la ruta"
        return
    if intercambio.fase == "ERROR":
        mem.estado = "DETENIDO: error IR"
        mem.ultima_accion = intercambio.detalle
        return
    if intercambio.fase != "COMPLETO":
        mem.ultima_accion = {
            "ESPERA_OSCURIDAD": "ID enviado: espero que se apague el faro",
            "ESPERA_ACEPTACION": "espero la respuesta de entrada",
            "ESPERA_FIN": "espero la confirmacion final",
        }.get(intercambio.fase, "enviando ID a la estacion")
        return

    # COMPLETO: llegaron los 9 pulsos. Falta la condicion del final de carrera para arrancar.
    mem.orden_consumida = next((tag for tag, destino in ORDEN_A_ESTACION.items() if destino == mem.meta), None)
    mem.estacion_salida = mem.meta
    mem.meta = None
    mem.hist_meta = []
    mem.ultimo_tam_meta = 0.0
    mem.intercambio_ir = None
    mem.descargado_desde = None
    mem.estado = "ESTACION_SALIDA"
    mem.ultima_accion = "recibi los 9 pulsos: espero el final de carrera"
    print(mem.ultima_accion)


def esperar_salida(ahora, ir):
    """Estado ESTACION_SALIDA: ya llegaron los 9 pulsos, pero solo arranca si el final de carrera lo confirma:
       estacion de CARGA    -> debe estar CARGADO
       estacion de DESCARGA -> debe estar DESCARGADO y mantenerse asi CARGA_ESPERA_DESCARGADO_S segundos mas."""
    movimiento.mantener_frenado()
    cargado = esta_cargado()
    es_carga = mem.estacion_salida in ESTACIONES_CARGA
    if cargado is None:
        mem.ultima_accion = "el final de carrera no responde: no puedo confirmar, sigo esperando"
        return
    if es_carga:
        if not cargado:
            mem.ultima_accion = "estacion de carga: espero a estar cargado"
            return
    else:
        if cargado:
            mem.descargado_desde = None
            mem.ultima_accion = "estacion de descarga: espero a quedar descargado"
            return
        if mem.descargado_desde is None:
            mem.descargado_desde = ahora
        falta = CARGA_ESPERA_DESCARGADO_S - (ahora - mem.descargado_desde)
        if falta > 0:
            mem.ultima_accion = "descargado: espero %.1f s de precaucion" % falta
            return
    print("Condicion de salida cumplida: sigo mi camino")
    mem.ultima_accion = "condicion cumplida: reanudo"
    mem.estacion_omitida = mem.estacion_cercana       # no vuelve a parar en esta misma estacion hasta dejar de verla
    mem.omitida_visto_en = ahora
    _seguir_navegando(ahora, omitir=False, ir=ir)


# =====================================================================
#  Obstaculos
# =====================================================================
def hay_obstaculo_ahora(ahora):
    """Si hay obstaculo: frena y pasa al estado OBSTACULO. Devuelve True si freno.
    Siempre frena, tambien cerca de la base: un obstaculo ahi es otro carro cargando o descargando."""
    if not mem.obstaculo:
        return False
    movimiento.frenar()
    mem.estado_previo = mem.estado
    mem.estado = "OBSTACULO"
    mem.t_libre = None
    mem.ultima_accion = "obstaculo: me detengo y espero"
    print("Obstaculo detectado: me detengo")
    return True


# =====================================================================
#  La maquina de estados
# =====================================================================
def _reanudar_tras_perdida_esp32():
    """La ESP32 volvio a contestar. Si estaba a mitad de una maniobra con encoders, se cancela (sus conteos
    pudieron reiniciarse) y se sigue por el carril. Lo demas continua donde estaba."""
    print("La ESP32 volvio a contestar: reanudo")
    mem.comm_perdida = False
    mem.lat_f = mem.giro_f = 0.0
    mem.perdido_frames = 0
    if mem.estado.startswith("MANIOBRA"):
        mem.tag_giro_activo = None
        mem.estado = "NAVEGANDO"
    mem.ultima_accion = "la ESP32 volvio: reanudo"


def decidir(info, confirmados, ir):
    """Se llama una vez por frame. Mira el estado actual y decide que hacer."""
    # Estado del enlace IR para mostrarlo en la web (se copia en cada ciclo, en cualquier estado)
    mem.ir_rx, mem.ir_tx = ir.luz(), ir.emisor()
    mem.ir_racha, mem.ir_ultima = ir.racha(), ir.ultima_racha()
    mem.faro_visto = ir.faro() or comunicacion.faro_bloqueado()
    # PRIORIDAD 1: antes de manual, obstaculos, curvas, tags y recuperacion I2C.
    if prioridad_faro(info, confirmados, ir):
        return
    # En manual manda la persona. Parado (DETENIDO / OBSTACULO) se repite el freno: si el primero se perdio, no sigue rodando.
    if mem.estado == "MANUAL":
        return
    if mem.estado.startswith("DETENIDO"):
        movimiento.mantener_frenado()
        return

    ahora = time.time()

    # ---- Esperando a ver el carril para arrancar ----
    if mem.estado == "ESPERANDO":
        leer_ordenes(confirmados)
        mem.frames_ok = mem.frames_ok + 1 if info["carril"] else 0
        if mem.frames_ok >= FRAMES_PARA_ARRANCAR:
            if mem.ref_suelo is None:
                mem.pedir_calibracion = True    # aprende el suelo con el camino libre
            mem.t_inicio_nav = ahora
            mem.perdido_frames = 0
            mem.lat_f = 0.0
            mem.giro_f = 0.0
            mem.av_f = float(VELOCIDAD_AUTO)
            mem.estado = "NAVEGANDO"
            mem.ultima_accion = "arranco"
            print("Carril estable: empiezo a navegar")
        return

    # ---- Seguridad comun: sin ESP32 frena y ESPERA; cuando vuelve, reanuda sola ----
    if mem.tele["fallos"] >= FALLOS_COMUNICACION:
        if not mem.comm_perdida:
            print("La ESP32 dejo de contestar: freno y espero")
            mem.comm_perdida = True
        movimiento.mantener_frenado()
        mem.ultima_accion = "sin respuesta de la ESP32: frenado, espero a que vuelva"
        return
    if mem.comm_perdida:
        _reanudar_tras_perdida_esp32()

    # ---- Frenado frente a una estacion: protocolo IR (pulsos, respuesta de la base, 9 pulsos) ----
    if mem.estado == "ESTACION_IR":
        atender_estacion(ir, ahora)
        return
    if mem.estado == "ESTACION_SALIDA":
        esperar_salida(ahora, ir)
        return

    if IR_ACTIVO and mem.meta is not None and ir.error:
        movimiento.frenar()
        mem.estado = "DETENIDO: error IR"
        mem.ultima_accion = ir.error
        return

    # ---- Tags 6 y 7: avanza unos cm, frena y gira 90 grados a la izquierda en el sitio ----
    if mem.estado.startswith("MANIOBRA"):
        if mem.fase_tag == "AVANCE" and hay_obstaculo_ahora(ahora):
            if mem.tag_giro_activo == TAG_INDICACION:
                mem.tag6_contando = False
                mem.tag6_rectas = 0
            else:
                mem.avance_restante_s -= time.monotonic() - mem.t_fase
            return                                   # un obstaculo en el avance: espera (al girar en el sitio no se vigila)
        ejecutar_maniobra(info, ahora)
        return

    # ---- Obstaculo: parado hasta que el camino quede libre ----
    if mem.estado == "OBSTACULO":
        movimiento.mantener_frenado()
        if mem.obstaculo:
            mem.t_libre = None
        elif mem.t_libre is None:
            mem.t_libre = ahora
        elif ahora - mem.t_libre >= ESPERA_LIBRE_S:
            mem.estado = mem.estado_previo
            mem.perdido_frames = 0
            mem.lat_f = 0.0
            mem.giro_f = 0.0
            mem.t_busqueda = ahora
            mem.ultima_accion = "obstaculo retirado: sigo"
            print("Obstaculo retirado: reanudo")
            if mem.estado.startswith("MANIOBRA") and mem.fase_tag == "AVANCE":
                mem.t_fase = time.monotonic()
                ejecutar_maniobra(info, ahora)
        return

    # ---- Buscando el carril: gira en el lugar ----
    if mem.estado == "BUSCANDO":
        if hay_obstaculo_ahora(ahora):
            return
        if revisar_tags_giro(info, ahora):
            return
        if info["carril"]:
            movimiento.frenar()
            mem.perdido_frames = 0
            mem.lat_f = 0.0
            mem.giro_f = 0.0
            mem.estado = "NAVEGANDO"
            mem.ultima_accion = "encontre el carril"
            return
        dt = ahora - mem.t_busqueda
        if dt > BUSQUEDA_MAX_S:
            movimiento.frenar()
            print("No encuentro el carril")
            mem.estado = "DETENIDO: no encuentro el carril"
            return
        # Pista de curvas a la izquierda: buscar siempre en ese sentido.
        # Solo una pista configurada con curvas en ambos sentidos puede invertir.
        sentido = movimiento.sentido_recuperacion()
        if not movimiento.SOLO_CURVAS_IZQUIERDA and dt > BUSQUEDA_FASE1_S:
            sentido = -sentido
        movimiento.enviar_continuo(0, 0, sentido * VELOCIDAD_BUSQUEDA, ahora)
        mem.ultima_accion = "busco el carril (" + ("derecha" if sentido > 0 else "izquierda") + ")"
        return

    # ---- Navegando: avanza sin parar y corrige sobre la marcha ----
    if mem.estado == "NAVEGANDO":
        leer_ordenes(confirmados)
        if hay_obstaculo_ahora(ahora):
            return
        if revisar_tags_giro(info, ahora):
            return
        if revisar_estaciones(info, confirmados, ahora, ir):
            return
        if info["carril"]:
            mem.perdido_frames = 0
            mem.t_perdido_curva = None
            av, lat, giro = movimiento.calcular_mando(info)
            en_curva = mem.modo_curva or mem.curva_frames > 0
            aproximando = mem.meta is not None and bool(mem.aprox_hasta)
            if not en_curva:
                progreso = min(1.0, max(0.0, (ahora - mem.t_inicio_nav) / RECTA_RAMPA_INICIAL_S))
                if not info.get("referencia_cercana", True):
                    progreso = 0.0
                av = min(av, round(RECTA_AVANCE_CAUTELA + progreso * (VELOCIDAD_AUTO - RECTA_AVANCE_CAUTELA)))
                # Conservar la correccion lateral hasta el margen disponible por rueda.
                k = min(1.0, max(0, av - 5) / max(1, abs(lat) + abs(giro)))
                lat, giro = round(lat * k), round(giro * k)
            lim = None                              # tope de velocidad (None = sin tope)
            # Aproximacion a PULSOS (recta y, si APROX_PULSOS_EN_CURVA, tambien curva): avanza a APROX_AV_PULSO (con fuerza suficiente para que las ruedas
            # respondan y pueda corregir) APROX_ON_S segundos y para APROX_OFF_S. La velocidad media baja mucho, sin perder control.
            pulsos = aproximando and APROX_PULSOS and (APROX_PULSOS_EN_CURVA or not en_curva)
            mem.aprox_modo = ("pulsos" if pulsos else ("continuo, en curva" if en_curva else "continuo")) if aproximando else ""
            if aproximando:
                lim = APROX_AV_PULSO if pulsos else VELOCIDAD_APROXIMACION
            if mem.armado_tam and (7 in mem.armado_tam or not en_curva):
                # El tag 6 no reduce el mando durante una curva normal.
                lim = VELOCIDAD_APROX_TAG if lim is None else min(lim, VELOCIDAD_APROX_TAG)
            if lim is not None and av > lim:
                k = lim / av
                av = lim
                lat = int(lat * k)
                giro = int(giro * k)
            if aproximando and not en_curva:
                # Dejar de corregir al volver al centro; exigir mas error para arrancar de nuevo.
                error_cerca = info.get("error_recta", info["error"]) - SESGO_LATERAL_PX   # con el mismo sesgo que el resto
                lateral_previo = mem.ultimo_cmd[1]
                umbral = 10 if lateral_previo * lat > 0 else 20
                if abs(error_cerca) < umbral or not info.get("referencia_cercana", True):
                    lat = 0
                else:
                    tope_lat = max(1, abs(av) // 4) if pulsos else min(1, abs(av) // 4)
                    lat = movimiento.limitar(round(lat * 0.5), tope_lat)
                giro = movimiento.limitar(giro, max(1, abs(av) // 3))
                if av > 0:
                    av = max(av, VELOCIDAD_APROXIMACION, 5 + abs(lat) + abs(giro))
            en_pulso = True
            if pulsos:
                en_pulso = (ahora % (APROX_ON_S + APROX_OFF_S)) < APROX_ON_S
                if not en_pulso:
                    av = lat = giro = 0               # pausa: parado, escuchando el faro (el latido se sigue mandando)
            movimiento.enviar_continuo(av, lat, giro, ahora)
            # Guardar el sentido confirmado, no un rumbo aislado de la imagen.
            if mem.modo_curva:
                mem.ultima_curva = movimiento.sentido_recuperacion()
            if abs(giro) >= 5:
                mem.ultima_accion = "sigo la curva a la " + ("derecha" if giro > 0 else "izquierda")
            elif lat > 0:
                mem.ultima_accion = "me desplazo a la derecha"
            elif lat < 0:
                mem.ultima_accion = "me desplazo a la izquierda"
            else:
                mem.ultima_accion = "recto"
            if pulsos:
                mem.ultima_accion = ("aproximo: avanzo" if en_pulso else "aproximo: pauso") + " y escucho el faro"
            if info["lineas"] != "ambas":
                mem.ultima_accion += " (" + info["lineas"] + ")"
            if mem.modo_curva:
                mem.ultima_accion += " [curva: ignoro azul]"
        else:
            if mem.modo_curva and CURVA_PERDIDA_S > 0:
                if mem.t_perdido_curva is None:
                    mem.t_perdido_curva = ahora
                if ahora - mem.t_perdido_curva <= CURVA_PERDIDA_S:
                    movimiento.recuperar_curva(ahora)
                    mem.ultima_accion = "curva sin lineas: giro de recuperacion"
                    return
                # Agotado el margen de recuperacion, pasar a busqueda acotada.
                mem.perdido_frames = FRAMES_PERDIDO
            mem.perdido_frames += 1
            limite_perdida = FRAMES_PERDIDO if mem.modo_curva else min(3, FRAMES_PERDIDO)
            if mem.perdido_frames > limite_perdida:
                movimiento.frenar()
                mem.estado = "BUSCANDO"
                mem.t_busqueda = ahora
                mem.ultima_accion = "perdi el carril: busco"
            else:
                # No repetir a ciegas una correccion a la derecha.
                if movimiento.SOLO_CURVAS_IZQUIERDA and mem.ultimo_cmd[2] > 0:
                    movimiento.enviar_continuo(0, 0, 0, ahora)
                else:
                    movimiento.enviar_continuo(*mem.ultimo_cmd, ahora)
        return