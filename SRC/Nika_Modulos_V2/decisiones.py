"""
decisiones.py  -  EL CEREBRO DE NIKA (que hacer en cada momento)
==================================================================
Es una "maquina de estados". Nika siempre esta en UN estado y en cada frame decidir() mira
lo que ve la camara y decide que hacer:

    ESPERANDO  -> espera ver el carril unos frames y arranca
    NAVEGANDO  -> sigue el carril, lee ordenes, vigila obstaculos y busca la meta
    BUSCANDO   -> perdio el carril: gira en el lugar para encontrarlo
    OBSTACULO  -> hay algo en el camino: frenada, espera a que se retire
    MANIOBRA   -> tag 6 o 7: avanza unos cm (encoders), frena y gira 90 grados a la izquierda en el sitio
    ESTACION_IR -> frenado frente a la estacion: espera el faro IR, manda los pulsos y espera la respuesta de la base
    LLEGANDO   -> reconocio la estacion: avanza DISTANCIA_EXTRA_CM mas, medidos con los encoders
    TERMINADO  -> llego a la estacion de destino
    DETENIDO   -> algo fallo (ESP32 sin respuesta, no encuentra el carril...) o se pulso PARAR
    MANUAL     -> manda la persona desde la web
"""
import time
from statistics import median

from config import (DISTANCIA_EXTRA_CM, VELOCIDAD_EXTRA, EXTRA_ANTICIPO_CM, EXTRA_TIMEOUT_S,
                    TAGS, ORDEN_A_ESTACION, ACEPTAR_NUEVAS_ORDENES, FRAMES_CONFIRMAR_TAG, FRAMES_PARA_ARRANCAR,
                    FALLOS_COMUNICACION, ESPERA_LIBRE_S, BUSQUEDA_MAX_S, BUSQUEDA_FASE1_S,
                    VELOCIDAD_BUSQUEDA, VELOCIDAD_AUTO, VELOCIDAD_APROXIMACION, FRAMES_PERDIDO,
                    CURVA_PERDIDA_S, TAG_PX_A_PARAR, FRAMES_TAG_PERDIDO, META_VENTANA, META_MIN_VISTAS,
                    META_PERDIDA_RATIO, TAG_INDICACION, TAG13_IZQUIERDA_ESTACIONES,
                    TAG13_PERDIDA_RATIO, TAG13_VENTANA, TAG13_MEMORIA_S,
                    TAG_GIRO_PX, TAG_GIRO_MEMORIA_S, VELOCIDAD_APROX_TAG, ORDEN_VENTANA, ORDEN_MIN_VISTAS,
                    TAG_AVANCE_CM, TAG_AVANCE_VEL, TAG_AVANCE_SEGUIR_CARRIL, TAG_AVANCE_ANTICIPO_CM, TAG_PAUSA_S,
                    GIRO_90_CM, GIRO_VEL, GIRO_ANTICIPO_CM, TAG_AVANCE_TIMEOUT_S, TAG_GIRO_TIMEOUT_S,
                    IR_ACTIVO, IR_FARO_PX_FRAC, IR_OMITIR_OLVIDAR_S)
from memoria import mem
from vision_tags import tag_a_cm
import movimiento
from estaciones_ir import PULSOS_ESTACION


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
                mem.frames_sin_meta = 0
                mem.hist_meta = []
                mem.ultima_accion = "orden: " + TAGS[id_tag][0]
                print("Orden recibida:", TAGS[id_tag][0])


# =====================================================================
#  Tags 6 y 7: avanzar unos cm (encoders) y girar 90 grados a la izquierda en el sitio
# =====================================================================
def _avance_cm(inicio):
    """Cuantos cm avanzo Nika desde la lectura 'inicio' de los encoders (mediana de las ruedas que leen).
    None si no hay lecturas validas."""
    if inicio is None or not mem.tele["ok"]:
        return None
    avances = [a - i for a, i in zip(mem.tele["cm"], inicio) if a is not None and i is not None]
    if len(avances) < 2:
        return None
    return float(median(avances))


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
    mem.tag_ini_cm = list(mem.tele["cm"])


def iniciar_maniobra(tag, ahora):
    """Empieza la maniobra del tag: primero AVANCE (si hay cm configurados) y luego PAUSA + GIRO."""
    mem.armado_tam.clear()
    mem.armado_t.clear()
    mem.tag_giro_activo = tag
    mem.ultimo_giro_tag[tag] = ahora
    mem.t13 = "girando"
    mem.t_ult_envio = 0.0
    mem.ultima_curva = -1
    mem.lat_f = mem.giro_f = 0.0
    mem.modo_curva = False
    cm = TAG_AVANCE_CM.get(tag, 0)
    print("Tag %d: avanzo %d cm y giro 90 grados a la izquierda" % (tag, cm))
    if cm > 0:
        _cambiar_fase("AVANCE", "MANIOBRA: avanzo %d cm (tag %d)" % (cm, tag), ahora)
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


def ejecutar_maniobra(info, ahora):
    """Estado MANIOBRA. Fases: AVANCE (N cm con encoders) -> PAUSA (frena un instante) -> GIRO (90 grados en el sitio)."""
    tag = mem.tag_giro_activo
    if mem.fase_tag == "AVANCE":
        objetivo = TAG_AVANCE_CM.get(tag, 0)
        dist = _avance_cm(mem.tag_ini_cm)
        if dist is None and ahora - mem.t_fase > 1.0:
            _abortar_maniobra("sin lectura de encoders en el avance del tag %s" % tag)
        elif dist is not None and dist >= objetivo - TAG_AVANCE_ANTICIPO_CM:
            movimiento.frenar()
            _cambiar_fase("PAUSA", "MANIOBRA: freno antes de girar (tag %d)" % tag, ahora)
        elif ahora - mem.t_fase >= TAG_AVANCE_TIMEOUT_S:
            _abortar_maniobra("no complete el avance del tag %s (llevaba %s cm)" % (tag, "?" if dist is None else "%.0f" % dist))
        else:
            av, lat, giro = TAG_AVANCE_VEL, 0, 0
            if TAG_AVANCE_SEGUIR_CARRIL and info["carril"]:
                av2, lat2, giro2 = movimiento.calcular_mando(info)      # corrige con el carril, pero a la velocidad del avance
                k = min(1.0, TAG_AVANCE_VEL / float(max(av2, 1)))
                av, lat, giro = int(av2 * k), int(lat2 * k), int(giro2 * k)
            movimiento.enviar_continuo(av, lat, giro, ahora)
            mem.ultima_accion = "avanzo %s de %d cm" % ("?" if dist is None else "%.0f" % dist, objetivo)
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
    """Tags 7 y 6 (giro obligatorio a la izquierda). El tag se 'arma' al verlo; cuando mide TAG_GIRO_PX px
    (o desaparece habiendo estado cerca) empieza la maniobra. El 6 solo cuenta si la orden es descarga 3 o 4.
    Devuelve True si en este frame empezo una maniobra (y ya mando el movimiento)."""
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
        if tam is not None:
            llego = tam >= px
        else:                                         # no lo veo: si ya estaba cerca, se salio de la imagen
            llego = mem.armado_tam[tag] >= TAG13_PERDIDA_RATIO * px
        if not llego:
            continue                                  # todavia lejos: sigue el carril normal
        iniciar_maniobra(tag, ahora)
        return ejecutar_maniobra(info, ahora)
    return False


def terminar_en_meta(motivo):
    """Frena los 4 motores y marca el recorrido como terminado (la interfaz lo muestra)."""
    movimiento.frenar()
    nombre = TAGS[mem.meta][0]
    print("Llegue a la estacion asignada:", nombre, "(" + motivo + ")")
    mem.estado = "TERMINADO: llegue a " + nombre
    mem.ultima_accion = "llegada (" + motivo + ")"


def llegar_a_meta(motivo):
    """Reconocio la estacion. Si DISTANCIA_EXTRA_CM > 0 NO frena todavia: pasa al estado LLEGANDO y
    avanza esa distancia mas (con los encoders). Si es 0, frena y termina como antes."""
    nombre = TAGS[mem.meta][0]
    print("Estacion reconocida:", nombre, "(" + motivo + ")")
    if DISTANCIA_EXTRA_CM <= 0:
        if IR_ACTIVO:
            parar_para_ir(time.time(), "frenado en la estacion: verificando faro IR", mem.meta)
        else:
            terminar_en_meta(motivo)
        return
    mem.extra_inicio_cm = list(mem.tele["cm"])      # desde aqui se cuentan los cm extra
    mem.t_extra = time.time()
    mem.t_ult_envio = 0.0                            # la primera orden sale de inmediato
    mem.lat_f = mem.giro_f = 0.0
    mem.estado = "LLEGANDO: avanzo %d cm mas" % int(DISTANCIA_EXTRA_CM)
    mem.ultima_accion = "estacion reconocida: avanzo %d cm mas" % int(DISTANCIA_EXTRA_CM)


def distancia_extra_cm():
    """Cuantos cm ha avanzado Nika desde que reconocio la estacion (mediana de los encoders que leen).
    Devuelve None si no hay lecturas validas."""
    inicio, ahora_cm = mem.extra_inicio_cm, mem.tele["cm"]
    if inicio is None or not mem.tele["ok"]:
        return None
    avances = [a - i for a, i in zip(ahora_cm, inicio) if a is not None and i is not None]
    if len(avances) < 2:
        return None
    return float(median(avances))


def avanzar_extra(ahora):
    """Estado LLEGANDO: recto, sin mirar la camara (la base no es pista), hasta completar los cm extra."""
    dist = distancia_extra_cm()
    if dist is None and ahora - mem.t_extra > 1.0:
        terminar_en_meta("sin lectura de encoders: paro por seguridad")
    elif dist is not None and dist >= DISTANCIA_EXTRA_CM - EXTRA_ANTICIPO_CM:
        print("Estacion: avance %.0f cm con los encoders" % dist)
        if IR_ACTIVO:
            parar_para_ir(ahora, "frenado en la estacion: verificando faro IR", mem.meta)   # ahora toca el intercambio IR
        else:
            terminar_en_meta("avance %.0f cm con los encoders" % dist)
    elif ahora - mem.t_extra >= EXTRA_TIMEOUT_S:
        terminar_en_meta("tiempo maximo del tramo extra (llevaba %s cm)" % ("?" if dist is None else "%.0f" % dist))
    else:
        movimiento.enviar_continuo(VELOCIDAD_EXTRA, 0, 0, ahora)
        mem.ultima_accion = "avanzando a la estacion (%s de %d cm)" % ("?" if dist is None else "%.0f" % dist, int(DISTANCIA_EXTRA_CM))


def meta_vista_recientemente():
    """True si el tag de la meta se vio en alguno de los ultimos 5 frames (aunque ahora parpadee)."""
    return any(t is not None for t in mem.hist_meta[-5:])


def parar_para_ir(ahora, texto, estacion):
    """Frena y pasa al estado ESTACION_IR (alli se espera el faro, se mandan los pulsos y se espera la respuesta)."""
    if not movimiento.frenar():
        mem.estado = "DETENIDO: no pude frenar para la estacion"
        return
    mem.estacion_cercana = estacion
    mem.estacion_parada_en = ahora
    mem.intercambio_ir = None
    mem.estado = "ESTACION_IR"
    mem.ultima_accion = texto


def parar_en_otra_estacion(info, confirmados, ahora, ir):
    """Estaciones que NO son la meta: si Nika queda frente a una (tag grande, o faro IR encendido) se detiene y la
    base le contesta con el protocolo IR (normalmente NO) y sigue hacia su meta."""
    vistos = info["tags"]
    if mem.estacion_omitida is not None:               # una estacion omitida se vuelve a considerar cuando se deja de ver un rato
        if mem.estacion_omitida in vistos:
            mem.omitida_visto_en = ahora
        elif ahora - mem.omitida_visto_en > IR_OMITIR_OLVIDAR_S:
            mem.estacion_omitida = None
    visibles = [(tam, tag) for tag, tam in vistos.items()
                if tag in PULSOS_ESTACION and tag != mem.meta and tag != mem.estacion_omitida
                and (tag in confirmados or tag == mem.estacion_cercana)
                and tam >= TAG_PX_A_PARAR * IR_FARO_PX_FRAC]
    tam = 0.0
    if visibles:
        tam, mem.estacion_cercana = max(visibles)
        mem.estacion_vista_en = ahora
    elif mem.estacion_cercana != mem.meta and ahora - mem.estacion_vista_en > 0.5:
        mem.estacion_cercana = None
    if mem.estacion_cercana is not None and mem.estacion_cercana != mem.meta and (ir.faro() or tam >= TAG_PX_A_PARAR):
        parar_para_ir(ahora, "frenado frente a la estacion %d: verificando faro IR" % mem.estacion_cercana, mem.estacion_cercana)
        return True
    return False


def atender_estacion(ir, ahora):
    """Estado ESTACION_IR: parado, espera el faro de la base, manda los pulsos de su destino y espera la respuesta.
       7 pulsos = SI (la base hace su ciclo y al terminar manda 9 = FIN)  |  8 pulsos = NO (sigue hacia su meta)."""
    movimiento.mantener_frenado()
    if mem.meta is None:                               # sin destino no hay nada que preguntar
        mem.estado = "NAVEGANDO"
        return
    if ir.error:
        mem.estado = "DETENIDO: error IR"
        mem.ultima_accion = ir.error
        return
    intercambio = mem.intercambio_ir
    if intercambio is None:
        if not ir.faro():                              # sin faro no esta alineada con la base: espera un momento
            if ahora - mem.estacion_parada_en >= 2.0:
                mem.estado = "DETENIDO: sin faro IR"
                mem.ultima_accion = "revisar alineacion y salida DO del receptor"
            return
        intercambio = ir.iniciar(
            mem.meta,
            lambda operacion: mem.intercambio_ir is operacion
            and mem.estado == "ESTACION_IR" and not mem.freno_manual and not mem.modo_manual,
        )
        mem.intercambio_ir = intercambio
        intercambio.continuar.set()
        print("Estacion IR: solicitud de %d pulsos" % intercambio.pulsos)
        return
    fase = intercambio.fase
    if fase == "ERROR":
        mem.estado = "DETENIDO: intercambio IR incompleto"
        mem.ultima_accion = intercambio.detalle
        print(mem.ultima_accion)
        return
    if fase == "RESPUESTA":
        mem.ultima_accion = "esperando identificacion de la estacion"
        return
    if fase == "FIN":
        mem.ultima_accion = "estacion confirmada: esperando fin de carga/descarga"
        return

    # La base ya contesto del todo: COMPLETO (ciclo terminado) o NO (rechazada)
    mem.estacion_omitida = mem.estacion_cercana
    mem.omitida_visto_en = ahora
    mem.estacion_cercana = None
    mem.intercambio_ir = None
    mem.lat_f = mem.giro_f = 0.0
    mem.perdido_frames = 0
    mem.av_f = float(VELOCIDAD_APROXIMACION)
    if fase == "COMPLETO":
        mem.orden_consumida = next((tag for tag, destino in ORDEN_A_ESTACION.items() if destino == mem.meta), None)
        mem.meta = None
        mem.ultimo_tam_meta = 0.0
        mem.hist_meta = []
        mem.ultima_accion = "ciclo de estacion terminado: reanudo"
    else:
        mem.ultima_accion = "estacion rechazada: continuo hacia la meta"
    print(mem.ultima_accion)
    mem.estado = "NAVEGANDO"


def revisar_estaciones(info, confirmados, ahora, ir):
    """La META se RECONOCE cuando se ve en META_MIN_VISTAS de los ultimos META_VENTANA frames (no hace falta que
    sean seguidos: con el robot en movimiento el tag parpadea). Llega cuando el tag mide TAG_PX_A_PARAR, o cuando
    con el faro IR encendido ya esta suficientemente cerca, o cuando el tag se sale de la imagen estando cerca.
    Con IR activo, las demas estaciones tambien se verifican por IR (parar_en_otra_estacion).
    Devuelve True si llego (y frena)."""
    if mem.meta is None:
        return False                      # sin orden: no se detiene en ninguna estacion
    tam = info["tags"].get(mem.meta)
    mem.hist_meta.append(tam)
    del mem.hist_meta[:-META_VENTANA]
    vistas = [t for t in mem.hist_meta if t is not None]
    reconocida = len(vistas) >= META_MIN_VISTAS or mem.meta in confirmados
    if vistas and reconocida:
        mem.ultimo_tam_meta = max(vistas[-3:])      # el mayor de los ultimos tamanos vistos (suaviza el parpadeo)
    rechazada = IR_ACTIVO and mem.estacion_omitida == mem.meta       # la base ya dijo NO: no volver a parar en ella
    if not rechazada:
        if tam is not None:               # veo el tag de la meta en este frame
            mem.frames_sin_meta = 0
            if reconocida and tam >= TAG_PX_A_PARAR:    # ya esta a PARAR_A_CM o menos
                llegar_a_meta("a ~" + str(int(tag_a_cm(tam))) + " cm")
                return True
            if IR_ACTIVO and reconocida and ir.faro() and tam >= TAG_PX_A_PARAR * IR_FARO_PX_FRAC:
                llegar_a_meta("faro IR visible, tag a ~" + str(int(tag_a_cm(tam))) + " cm")
                return True
        # No la veo en este frame. Si ya estaba cerca, el tag pudo salirse de la imagen o desenfocarse: cuenta como llegada
        elif reconocida and mem.ultimo_tam_meta >= META_PERDIDA_RATIO * TAG_PX_A_PARAR:
            mem.frames_sin_meta += 1
            if mem.frames_sin_meta >= FRAMES_TAG_PERDIDO:
                llegar_a_meta("tag fuera de la imagen estando cerca (llego a " + str(int(mem.ultimo_tam_meta)) + " px)")
                return True
    if IR_ACTIVO:
        return parar_en_otra_estacion(info, confirmados, ahora, ir)
    return False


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
def decidir(info, confirmados, ir):
    """Se llama una vez por frame. Mira el estado actual y decide que hacer."""
    # En manual manda la persona; tras PARAR o al terminar, no se hace nada
    if mem.estado == "MANUAL":
        return
    if mem.estado.startswith("TERMINADO"):
        movimiento.mantener_frenado()
        return
    if mem.estado.startswith("DETENIDO"):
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

    # ---- Seguridad comun a todo el recorrido ----
    if mem.tele["fallos"] >= FALLOS_COMUNICACION:
        movimiento.frenar()
        print("La ESP32 dejo de contestar: freno")
        mem.estado = "DETENIDO: perdi comunicacion con la ESP32"
        return

    # ---- Frenado frente a una estacion: protocolo IR (faro, pulsos, respuesta de la base) ----
    if mem.estado == "ESTACION_IR":
        atender_estacion(ir, ahora)
        return

    if IR_ACTIVO and mem.meta is not None and ir.error:
        movimiento.frenar()
        mem.estado = "DETENIDO: error IR"
        mem.ultima_accion = ir.error
        return

    # ---- Ultimo tramo: ya reconocio la estacion y avanza unos cm mas con los encoders ----
    if mem.estado.startswith("LLEGANDO"):
        avanzar_extra(ahora)
        return

    # ---- Tags 6 y 7: avanza unos cm, frena y gira 90 grados a la izquierda en el sitio ----
    if mem.estado.startswith("MANIOBRA"):
        if mem.fase_tag == "AVANCE" and hay_obstaculo_ahora(ahora):
            return                                   # un obstaculo en el avance: espera (al girar en el sitio no se vigila)
        ejecutar_maniobra(info, ahora)
        return

    # ---- Obstaculo: parado hasta que el camino quede libre ----
    if mem.estado == "OBSTACULO":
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
            if mem.estado.startswith("MANIOBRA"):
                mem.t_fase = ahora          # el obstaculo interrumpio el avance: el tiempo limite vuelve a contar
            mem.ultima_accion = "obstaculo retirado: sigo"
            print("Obstaculo retirado: reanudo")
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
        # +1 = girar a la derecha, -1 = a la izquierda. Primero hacia donde iba la curva.
        if mem.ultima_curva != 0:
            sentido = mem.ultima_curva
        else:
            sentido = -1 if mem.lado_estaciones == "izquierda" else 1
        if dt > BUSQUEDA_FASE1_S:
            sentido = -sentido      # ya miro hacia un lado: ahora el otro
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
            lim = None                              # tope de velocidad (None = sin tope)
            if mem.meta is not None and (meta_vista_recientemente() or mem.estacion_cercana is not None):
                lim = VELOCIDAD_APROXIMACION        # va lento cerca de la base para frenar a tiempo
            if mem.armado_tam:                      # ya vio un tag de giro (6 o 7): se acerca despacio
                lim = VELOCIDAD_APROX_TAG if lim is None else min(lim, VELOCIDAD_APROX_TAG)
            if lim is not None and av > lim:
                k = lim / av
                av = lim
                lat = int(lat * k)
                giro = int(giro * k)
            movimiento.enviar_continuo(av, lat, giro, ahora)
            if abs(info["rumbo"]) >= 15:
                mem.ultima_curva = 1 if info["rumbo"] > 0 else -1
            if abs(giro) >= 5:
                mem.ultima_accion = "sigo la curva a la " + ("derecha" if giro > 0 else "izquierda")
            elif lat > 0:
                mem.ultima_accion = "me desplazo a la derecha"
            elif lat < 0:
                mem.ultima_accion = "me desplazo a la izquierda"
            else:
                mem.ultima_accion = "recto"
            if info["lineas"] != "ambas":
                mem.ultima_accion += " (" + info["lineas"] + ")"
            if mem.modo_curva:
                mem.ultima_accion += " [curva: ignoro azul]"
        else:
            if mem.modo_curva and CURVA_PERDIDA_S > 0:
                if mem.t_perdido_curva is None:
                    mem.t_perdido_curva = ahora
                if ahora - mem.t_perdido_curva <= CURVA_PERDIDA_S:
                    movimiento.enviar_continuo(*mem.ultimo_cmd, ahora)      # sigue la curva aunque no vea las lineas
                    mem.ultima_accion = "curva sin ver lineas: sigo girando"
                    return
            mem.perdido_frames += 1
            if mem.perdido_frames > FRAMES_PERDIDO:
                movimiento.frenar()
                mem.estado = "BUSCANDO"
                mem.t_busqueda = ahora
                mem.ultima_accion = "perdi el carril: busco"
            else:
                movimiento.enviar_continuo(*mem.ultimo_cmd, ahora)   # sigue igual un instante
        return