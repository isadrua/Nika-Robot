"""
decisiones.py  -  EL CEREBRO DE NIKA (que hacer en cada momento)
==================================================================
Es una "maquina de estados". Nika siempre esta en UN estado y en cada frame decidir() mira
lo que ve la camara y decide que hacer:

    ESPERANDO   -> espera ver el carril unos frames y arranca
    NAVEGANDO   -> sigue el carril, lee ordenes, vigila obstaculos y busca su estacion
                   (al leer el tag de su estacion baja la velocidad y escucha el faro IR)
    BUSCANDO    -> perdio el carril: gira en el lugar para encontrarlo
    OBSTACULO   -> hay algo en el camino: frenada, espera a que se retire
    MANIOBRA    -> tag 6 o 7: avanza unos cm (encoders), frena y gira 90 grados a la izquierda en el sitio
    ESTACION_IR -> vio el faro y freno: manda los pulsos de su estacion y espera los 9 pulsos de la base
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
                    TAG_AVANCE_CM, TAG_AVANCE_VEL, TAG_AVANCE_SEGUIR_CARRIL, TAG_AVANCE_ANTICIPO_CM, TAG_PAUSA_S,
                    GIRO_90_CM, GIRO_VEL, GIRO_ANTICIPO_CM, TAG_AVANCE_TIMEOUT_S, TAG_GIRO_TIMEOUT_S,
                    IR_ACTIVO, IR_OMITIR_OLVIDAR_S, APROX_MEMORIA_S,
                    ESTACIONES_CARGA, CARGA_ESPERA_DESCARGADO_S,
                    TAG_AVANCE_TRAS_PERDERLO, TAG_PERDIDO_S)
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


def iniciar_maniobra(tag, ahora, origen_cm=None):
    """Empieza la maniobra del tag: primero AVANCE (si hay cm configurados) y luego PAUSA + GIRO.
    origen_cm = lectura de los encoders desde la que se cuentan los cm del avance (None = desde ahora)."""
    mem.armado_tam.clear()
    mem.armado_t.clear()
    mem.armado_cm.clear()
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
        if origen_cm is not None:
            mem.tag_ini_cm = list(origen_cm)        # los cm cuentan desde la ultima vez que vio el tag
    else:
        movimiento.frenar()
        _cambiar_fase("PAUSA", "MANIOBRA: freno antes de girar (tag %d)" % tag, ahora)


def iniciar_giro_prueba():
    """Solo para calibrar GIRO_90_CM: gira 90 grados a la izquierda ahora mismo (ruta /probar_giro)."""
    ahora = time.time()
    mem.armado_tam.clear()
    mem.armado_t.clear()
    mem.armado_cm.clear()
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
    mem.armado_cm.clear()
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
    """Tags 7 y 6 (giro obligatorio a la izquierda). El tag se 'arma' al verlo. El 6 empieza la maniobra cuando mide
    TAG_GIRO_PX px (o desaparece habiendo estado cerca). El 7 (TAG_AVANCE_TRAS_PERDERLO) espera a DEJAR DE VERLO el tag
    y entonces cuenta los cm del avance. El 6 solo cuenta si la orden es descarga 3 o 4.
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
            mem.armado_cm.pop(tag, None)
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
            mem.armado_cm[tag] = list(mem.tele["cm"])     # donde estaba el robot la ultima vez que lo vio
            if mem.t13 is None:
                mem.t13 = "armado"
        if tag not in mem.armado_tam:
            continue
        px = TAG_GIRO_PX.get(tag, 0)
        if tag in TAG_AVANCE_TRAS_PERDERLO:
            # no empieza mientras lo vea: espera a que deje de verlo (habiendo estado cerca) un instante
            llego = (tam is None and mem.armado_tam[tag] >= TAG13_PERDIDA_RATIO * px
                     and ahora - mem.armado_t[tag] >= TAG_PERDIDO_S)
            if llego:
                iniciar_maniobra(tag, ahora, mem.armado_cm.get(tag))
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
#  Estaciones: baja la velocidad, ve el faro IR, frena, manda pulsos, espera 9 pulsos
# =====================================================================
def _seguir_navegando(ahora, omitir):
    """Vuelve a NAVEGANDO. Si omitir=True, la estacion que tenia delante se ignora hasta dejar de verla."""
    if omitir:
        mem.estacion_omitida = mem.estacion_cercana
        mem.omitida_visto_en = ahora
    mem.estacion_cercana = None
    mem.intercambio_ir = None
    mem.aprox_hasta = 0.0
    mem.lat_f = mem.giro_f = 0.0
    mem.perdido_frames = 0
    mem.av_f = float(VELOCIDAD_APROXIMACION)
    mem.estado = "NAVEGANDO"


def revisar_estaciones(info, confirmados, ahora, ir):
    """Se llama en NAVEGANDO. Devuelve True si freno frente a la estacion.
    1) Al leer el tag de su estacion (mem.meta) activa la aproximacion: velocidad baja (VELOCIDAD_APROXIMACION).
    2) Mientras esta en aproximacion escucha el receptor IR. En cuanto ve el faro, FRENA de inmediato.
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
    if tam is not None and reconocida:
        if ahora >= mem.aprox_hasta:
            mem.ultima_accion = "vi el tag de mi estacion: bajo la velocidad y busco el faro IR"
            print("Tag de la estacion reconocido: aproximacion lenta, escuchando el faro IR")
        mem.aprox_hasta = ahora + APROX_MEMORIA_S

    if ahora < mem.aprox_hasta and ir.faro():
        if not movimiento.frenar():
            mem.estado = "DETENIDO: no pude frenar para la estacion"
            return True
        mem.estacion_cercana = mem.meta
        mem.intercambio_ir = None
        mem.estado = "ESTACION_IR"
        mem.ultima_accion = "faro IR detectado: frenado, mando los pulsos"
        print("Faro IR detectado: me detengo")
        return True
    return False


def atender_estacion(ir, ahora):
    """Estado ESTACION_IR: parado frente a la base. Manda los pulsos de su estacion y espera los 9 pulsos
       que la base manda al terminar la carga/descarga (entonces sigue a ESTACION_SALIDA)."""
    movimiento.mantener_frenado()
    if mem.meta is None:                               # sin destino no hay nada que preguntar
        _seguir_navegando(ahora, omitir=False)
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
    if intercambio.fase != "COMPLETO":
        mem.ultima_accion = "pulsos enviados: espero los 9 pulsos (fin de carga/descarga)"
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


def esperar_salida(ahora):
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
    _seguir_navegando(ahora, omitir=False)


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
        esperar_salida(ahora)
        return

    if IR_ACTIVO and mem.meta is not None and ir.error:
        movimiento.frenar()
        mem.estado = "DETENIDO: error IR"
        mem.ultima_accion = ir.error
        return

    # ---- Tags 6 y 7: avanza unos cm, frena y gira 90 grados a la izquierda en el sitio ----
    if mem.estado.startswith("MANIOBRA"):
        if mem.fase_tag == "AVANCE" and hay_obstaculo_ahora(ahora):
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
        sentido = mem.ultima_curva if mem.ultima_curva != 0 else 1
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
            if mem.meta is not None and ahora < mem.aprox_hasta:
                lim = VELOCIDAD_APROXIMACION        # leyo el tag de su estacion: va lento buscando el faro IR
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