"""
decisiones.py  -  EL CEREBRO DE NIKA (que hacer en cada momento)
==================================================================
Es una "maquina de estados". Nika siempre esta en UN estado y en cada frame decidir() mira
lo que ve la camara y decide que hacer:

    ESPERANDO   -> espera ver el carril unos frames y arranca
    NAVEGANDO   -> sigue el carril, lee ordenes, vigila obstaculos y busca su estacion
                   (al reconocer el QR de destino dentro del ROI cuenta el tiempo hasta frenar)
    BUSCANDO    -> perdio el carril: gira en el lugar para encontrarlo
    OBSTACULO   -> hay algo en el camino: frenada, espera a que se retire
    MANIOBRA    -> tag 6 o 7: avanza por tiempo, frena y gira 90 grados a la izquierda en el sitio
    ESTACION_IR -> después del freno, manda los pulsos de su estación
    ESTACION_SALIDA -> espera 2 s cargado en carga o 5 s descargado en descarga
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
                    IR_ACTIVO, IR_OMITIR_OLVIDAR_S, ESTACIONES_CARGA,
                    TAG_AVANCE_TRAS_PERDERLO, TAG_PERDIDO_S)
from config import RECTA_AVANCE_CAUTELA, RECTA_RAMPA_INICIAL_S
from config import APROX_PULSOS, APROX_AV_PULSO, APROX_ON_S, APROX_OFF_S
import config as _cfg
SESGO_LATERAL_PX = getattr(_cfg, "SESGO_LATERAL_PX", 12)   # igual que en movimiento.py
ESTACION_PARAR_TRAS_QR_S = getattr(_cfg, "ESTACION_PARAR_TRAS_QR_S", 6.0)
ESTACION_APROX_LENTA = getattr(_cfg, "ESTACION_APROX_LENTA", False)
APROX_PULSOS_EN_CURVA = getattr(_cfg, "APROX_PULSOS_EN_CURVA", True)   # True = los pasitos tambien en curva
from memoria import mem
import movimiento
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
    mem.tag6_contando = False
    mem.tag6_ausencia_s = 0.0
    mem.tag6_perdido = False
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


def _reforzar_tag6(av, lat, giro):
    """Refuerza la corrección sin superar el margen disponible por rueda."""
    correccion = abs(lat) + abs(giro)
    factor = min(1.25, max(0, av - 5) / max(1, correccion))
    return int(lat * factor), int(giro * factor)


def _avance_tag6(info, ahora):
    """Sigue el carril hasta completar el avance y pasar al giro del tag 6."""
    reloj = time.monotonic()
    dt = max(0.0, reloj - mem.t_fase)
    mem.t_fase = reloj
    visible = TAG_INDICACION in info["tags"]
    avanzando = info["carril"] and mem.tag6_contando
    if not mem.tag6_perdido:
        if visible:
            mem.tag6_ausencia_s = 0.0
        elif avanzando:
            mem.tag6_ausencia_s += dt
            if mem.tag6_ausencia_s >= TAG_PERDIDO_S:
                mem.tag6_perdido = True
                mem.avance_restante_s = max(0.0, mem.avance_restante_s - mem.tag6_ausencia_s)
    elif avanzando:
        mem.avance_restante_s = max(0.0, mem.avance_restante_s - dt)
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
    if mem.tag6_perdido and mem.avance_restante_s <= 0:
        movimiento.frenar()
        _cambiar_fase("PAUSA", "MANIOBRA: freno antes de girar (tag 6)", ahora)
        return True
    av, lat, giro = movimiento.calcular_mando(info)
    if mem.modo_curva and mem.salida_curva_s is not None:
        progreso = (reloj - mem.salida_curva_s) / _cfg.CURVA_SALIDA_S
        peso = min(1.0, max(0.0, 2.0 * (1.0 - progreso)))
        minimo = min(_cfg.GIRO_MAX, round(_cfg.CURVA_GIRO_SALIDA * 0.85 * peso))
        giro = mem.curva_dir * max(giro * mem.curva_dir, minimo)
    elif not (mem.modo_curva or mem.curva_frames > 0):
        # El límite de avance no debe reducir dos veces la corrección.
        av = min(av, TAG_AVANCE_VEL)
    lat, giro = _reforzar_tag6(av, lat, giro)
    movimiento.enviar_continuo(av, lat, giro, ahora)
    mem.tag6_contando = av > 0
    if mem.tag6_perdido:
        mem.ultima_accion = "tag 6: sigo carril, faltan %.1f s para girar" % mem.avance_restante_s
    else:
        mem.ultima_accion = "tag 6: sigo el carril, espero perder el tag"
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
            if tag == TAG_INDICACION:
                movimiento.enviar_continuo(0, 0, -GIRO_VEL, ahora)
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
        if tag == TAG_INDICACION:
            # Entrar al seguimiento reforzado desde que se detecta el tag válido.
            # Si el carril se perdió en ese frame, usar el tag armado al recuperarlo.
            if not info["carril"]:
                continue
            iniciar_maniobra(tag, ahora)
            return ejecutar_maniobra(info, ahora)
        px = TAG_GIRO_PX.get(tag, 0)
        if tag in TAG_AVANCE_TRAS_PERDERLO:
            ausencia = ahora - mem.armado_t[tag]
            if tam is None and mem.armado_tam[tag] >= px and ausencia >= 0.6:
                iniciar_maniobra(tag, ahora)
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
#  Estaciones: reconoce el QR de destino, frena por tiempo y realiza el intercambio IR
# =====================================================================
def revisar_estaciones(info, confirmados, ahora, ir):
    """Frena al vencer el tiempo iniciado por el QR de destino dentro del ROI."""
    if mem.estacion_omitida is not None:
        if mem.estacion_omitida in info["tags"]:
            mem.omitida_visto_en = ahora
        elif ahora - mem.omitida_visto_en > IR_OMITIR_OLVIDAR_S:
            mem.estacion_omitida = None
    if mem.meta is None or not IR_ACTIVO or mem.estacion_omitida == mem.meta:
        return False
    if mem.freno_manual or mem.modo_manual:
        return False

    instante = time.monotonic()
    if not mem.meta_armada:
        tam = info.get("tags_roi_estacion", {}).get(mem.meta)
        mem.hist_meta.append(tam)
        del mem.hist_meta[:-META_VENTANA]
        if tam is None:
            return False
        mem.ultimo_tam_meta = tam
        if mem.meta not in confirmados and sum(t is not None for t in mem.hist_meta) < META_MIN_VISTAS:
            return False
        mem.meta_armada = True
        mem.meta_visto_t = instante
        mem.aprox_hasta = instante + ESTACION_PARAR_TRAS_QR_S

    if instante < mem.aprox_hasta:
        return False

    mem.aprox_hasta = 0.0
    mem.meta_armada = False
    if not movimiento.frenar():
        mem.estado = "DETENIDO: no pude frenar para la estacion"
        mem.ultima_accion = "fallo el envio del STOP a la ESP32"
        return True
    mem.estacion_cercana = mem.meta
    mem.intercambio_ir = None
    mem.estado = "ESTACION_IR"
    atender_estacion(ir)
    return True


def atender_estacion(ir):
    """Envía una sola ráfaga antes de esperar el estado de carga de la estación."""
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
        return
    if intercambio.fase in ("ERROR", "CANCELADO"):
        mem.estado = "DETENIDO: envio IR incompleto"
        mem.ultima_accion = intercambio.detalle
        return
    if intercambio.fase == "COMPLETO":
        mem.intercambio_ir = None
        mem.estado_carga_desde = None
        mem.estado = "ESTACION_SALIDA"
        esperado = "cargado" if mem.meta in ESTACIONES_CARGA else "descargado"
        mem.ultima_accion = "enviados %d pulsos; espero a estar %s" % (intercambio.pulsos, esperado)
        print(mem.ultima_accion)


def esperar_salida_estacion(ahora):
    """Reanuda cuando el estado de carga esperado se mantiene el tiempo requerido."""
    movimiento.mantener_frenado()
    if mem.freno_manual or mem.modo_manual:
        mem.estado_carga_desde = None
        return

    es_carga = mem.meta in ESTACIONES_CARGA
    esperado = "cargado" if es_carga else "descargado"
    espera_s = 2.0 if es_carga else 5.0
    cargado = esta_cargado()
    if cargado is None or cargado != es_carga:
        mem.estado_carga_desde = None
        mem.ultima_accion = ("sin lectura del final de carrera; sigo frenado" if cargado is None
                             else "espero a estar " + esperado)
        return

    instante = time.monotonic()
    if mem.estado_carga_desde is None:
        mem.estado_carga_desde = instante
    falta = espera_s - (instante - mem.estado_carga_desde)
    if falta > 0:
        mem.ultima_accion = "%s: arranco en %.1f s" % (esperado, falta)
        return
    if mem.obstaculo:
        mem.ultima_accion = esperado + ": espero que se retire el obstaculo"
        return

    mem.orden_consumida = next((tag for tag, destino in ORDEN_A_ESTACION.items()
                                if destino == mem.meta), None)
    mem.estacion_omitida = mem.estacion_cercana
    mem.omitida_visto_en = ahora
    mem.estacion_cercana = mem.meta = None
    mem.hist_meta.clear()
    mem.ultimo_tam_meta = 0.0
    mem.estado_carga_desde = None
    mem.perdido_frames = 0
    mem.lat_f = mem.giro_f = 0.0
    mem.av_f = float(VELOCIDAD_APROXIMACION)
    mem.t_inicio_nav = ahora
    mem.t_ult_envio = 0.0
    mem.estado = "NAVEGANDO"
    mem.ultima_accion = "%s durante %.0f s: reanudo la marcha" % (esperado, espera_s)


# =====================================================================
#  Obstaculos
# =====================================================================
def hay_obstaculo_ahora(ahora):
    """Si hay obstaculo: frena y pasa al estado OBSTACULO. Devuelve True si freno.
    Siempre frena, tambien cerca de la base: un obstaculo ahi es otro carro cargando o descargando."""
    if not mem.obstaculo:
        return False
    mem.obstaculo_desde = time.monotonic()
    movimiento.frenar()
    mem.estado_previo = mem.estado
    mem.estado = "OBSTACULO"
    mem.t_libre = None
    mem.ultima_accion = "obstaculo: me detengo y espero"
    if mem.meta_armada and mem.aprox_hasta:
        faltan = max(0.0, mem.aprox_hasta - mem.obstaculo_desde)
        mem.ultima_accion = "obstaculo: cuenta de estacion pausada (%.1f s)" % faltan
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
    # Solo el emisor IR está activo durante la operación.
    mem.ir_tx = ir.emisor()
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
        if mem.estado == "ESTACION_SALIDA":
            mem.estado_carga_desde = None
        if not mem.comm_perdida:
            print("La ESP32 dejo de contestar: freno y espero")
            mem.comm_perdida = True
        movimiento.mantener_frenado()
        mem.ultima_accion = "sin respuesta de la ESP32: frenado, espero a que vuelva"
        return
    if mem.comm_perdida:
        _reanudar_tras_perdida_esp32()

    # ---- Frenado frente a una estación: envío de pulsos IR ----
    if mem.estado == "ESTACION_IR":
        atender_estacion(ir)
        return
    if mem.estado == "ESTACION_SALIDA":
        esperar_salida_estacion(ahora)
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
            if mem.meta_armada:
                mem.aprox_hasta += time.monotonic() - mem.obstaculo_desde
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
        if revisar_estaciones(info, confirmados, ahora, ir):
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
        if revisar_estaciones(info, confirmados, ahora, ir):
            return
        if revisar_tags_giro(info, ahora):
            return
        if info["carril"]:
            mem.perdido_frames = 0
            mem.t_perdido_curva = None
            av, lat, giro = movimiento.calcular_mando(info)
            en_curva = mem.modo_curva or mem.curva_frames > 0
            cuenta_estacion = mem.meta is not None and bool(mem.aprox_hasta)
            aproximando = cuenta_estacion and ESTACION_APROX_LENTA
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
                    av = lat = giro = 0               # pausa del avance intermitente (el latido se sigue mandando)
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
            if cuenta_estacion:
                faltan = max(0.0, mem.aprox_hasta - time.monotonic())
                mem.ultima_accion = "estacion de destino: freno en %.1f s" % faltan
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
