"""
decisiones.py  -  EL CEREBRO DE NIKA (que hacer en cada momento)
==================================================================
Es una "maquina de estados". Nika siempre esta en UN estado y en cada frame decidir() mira
lo que ve la camara y decide que hacer:

    ESPERANDO  -> espera ver el carril unos frames y arranca
    NAVEGANDO  -> sigue el carril, lee ordenes, vigila obstaculos y busca la meta
    BUSCANDO   -> perdio el carril: gira en el lugar para encontrarlo
    OBSTACULO  -> hay algo en el camino: frenada, espera a que se retire
    TERMINADO  -> llego a la estacion de destino
    DETENIDO   -> algo fallo (ESP32 sin respuesta, no encuentra el carril...) o se pulso PARAR
    MANUAL     -> manda la persona desde la web
"""
import time

from config import (TAGS, ORDEN_A_ESTACION, ACEPTAR_NUEVAS_ORDENES, FRAMES_CONFIRMAR_TAG, FRAMES_PARA_ARRANCAR,
                    FALLOS_COMUNICACION, ESPERA_LIBRE_S, BUSQUEDA_MAX_S, BUSQUEDA_FASE1_S,
                    VELOCIDAD_BUSQUEDA, VELOCIDAD_AUTO, VELOCIDAD_APROXIMACION, FRAMES_PERDIDO,
                    CURVA_PERDIDA_S, TAG_PX_A_PARAR, FRAMES_TAG_PERDIDO, META_VENTANA, META_MIN_VISTAS,
                    META_PERDIDA_RATIO, TAG_INDICACION, TAG13_IZQUIERDA_ESTACIONES, TAG13_PX_GIRAR,
                    TAG13_PERDIDA_RATIO, TAG13_AVANCE, TAG13_GIRO, TAG13_GIRO_MIN_S, TAG13_GIRO_MAX_S,
                    TAG13_FRAMES_OK, TAG13_ERROR_OK_PX, TAG13_VENTANA, TAG13_MEMORIA_S)
from memoria import mem
from vision_tags import tag_a_cm
import movimiento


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
    return [i for i, c in contador.items() if c >= FRAMES_CONFIRMAR_TAG]


def leer_ordenes(confirmados):
    """Los tags de ORDEN fijan la meta. (El tag 13 se trata aparte: ver indicacion_13)."""
    for id_tag in confirmados:
        if id_tag in ORDEN_A_ESTACION:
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


def indicacion_13(info, confirmados, ahora):
    """Tag 13 = indicacion OBLIGATORIA de como llegar.
       - orden a descarga 3 o 4 -> al detectarlo DEBE girar a la izquierda, aunque pierda el carril.
       - orden a descarga 1 o 2 (o carga) -> sigue derecho.
    Estados de mem.t13:  None (no visto) -> "armado" (sabe que debe girar, espera el momento) ->
    "girando" (giro a ciegas minimo, luego hasta ver un carril estable) -> "hecho".
    Devuelve True si en este frame se encarga de mover (entonces el carril no se sigue)."""
    tam = info["tags"].get(TAG_INDICACION)
    if mem.t13 == "hecho":
        return False
    reciente = (ahora - mem.visto13_t) <= TAG13_MEMORIA_S     # se vio hace poco (aunque fuera 1 solo frame)

    if mem.t13 is None:
        if not reciente and TAG_INDICACION not in confirmados:
            return False
        if mem.meta is None:                      # sin orden no sabe a donde ir: lo anota y no actua
            if not mem.aviso13:
                mem.aviso13 = True
                print("Vi el tag", TAG_INDICACION, "pero no tengo orden: sigo derecho")
            return False
        if mem.meta in TAG13_IZQUIERDA_ESTACIONES:
            mem.t13 = "armado"
            mem.tam13_max = 0.0
            mem.frames_sin13 = 0
            mem.lado_estaciones = "izquierda"
            mem.ultima_accion = "Tag " + str(TAG_INDICACION) + ": debo girar a la izquierda"
            print("Tag", TAG_INDICACION, ": mi orden es", TAGS[mem.meta][0], "-> giro a la izquierda")
        else:
            mem.t13 = "hecho"
            mem.ultima_accion = "Tag " + str(TAG_INDICACION) + ": sigo derecho"
            print("Tag", TAG_INDICACION, ": mi orden es", TAGS[mem.meta][0], "-> sigo derecho")
            return False

    if mem.t13 == "armado":
        if tam is not None:
            mem.tam13_max = max(mem.tam13_max, tam)
            mem.frames_sin13 = 0
        else:
            mem.frames_sin13 += 1
        ya = (TAG13_PX_GIRAR <= 0
              or (tam is not None and tam >= TAG13_PX_GIRAR)
              or (tam is None and mem.tam13_max >= TAG13_PERDIDA_RATIO * TAG13_PX_GIRAR
                  and mem.frames_sin13 >= FRAMES_TAG_PERDIDO))
        if not ya:
            return False                          # todavia lejos del punto de giro: sigue el carril normal
        mem.t13 = "girando"
        mem.t13_inicio = ahora
        mem.frames_ok13 = 0
        mem.ultima_curva = -1                     # si pierde el carril, lo busca primero hacia la izquierda
        print("Tag", TAG_INDICACION, ": empiezo el giro a la izquierda")

    if mem.t13 == "girando":
        dt = ahora - mem.t13_inicio
        centrado = info["carril"] and abs(info["error"]) < TAG13_ERROR_OK_PX
        mem.frames_ok13 = mem.frames_ok13 + 1 if centrado else 0
        if (dt >= TAG13_GIRO_MIN_S and mem.frames_ok13 >= TAG13_FRAMES_OK) or dt >= TAG13_GIRO_MAX_S:
            encontro = mem.frames_ok13 >= TAG13_FRAMES_OK
            mem.t13 = "hecho"
            mem.perdido_frames = 0
            mem.lat_f = 0.0
            mem.giro_f = 0.0
            mem.t_perdido_curva = None
            mem.ultima_accion = "Tag " + str(TAG_INDICACION) + ": giro terminado" + ("" if encontro else " (sin carril: busco a la izquierda)")
            print("Tag", TAG_INDICACION, ": giro terminado", "(carril encontrado)" if encontro else "(no vi carril: paso a buscarlo)")
            return False                          # este frame ya sigue el carril (o lo pierde y busca hacia la izquierda)
        movimiento.enviar_continuo(TAG13_AVANCE, 0, -TAG13_GIRO, ahora)
        mem.ultima_accion = "Tag " + str(TAG_INDICACION) + ": giro obligatorio a la izquierda (%.1f s)" % dt
        return True
    return False


def llegar_a_meta(motivo):
    """Frena los 4 motores y marca el recorrido como terminado (la interfaz lo muestra)."""
    movimiento.frenar()
    nombre = TAGS[mem.meta][0]
    print("Llegue a la meta:", nombre, "(" + motivo + ")")
    mem.estado = "TERMINADO: llegue a " + nombre
    mem.ultima_accion = "llegada (" + motivo + ")"


def meta_vista_recientemente():
    """True si el tag de la meta se vio en alguno de los ultimos 5 frames (aunque ahora parpadee)."""
    return any(t is not None for t in mem.hist_meta[-5:])


def revisar_estaciones(info, confirmados, ahora):
    """Solo le importa el tag de la META; todos los demas tags se ignoran.
    La meta se RECONOCE cuando se ve en META_MIN_VISTAS de los ultimos META_VENTANA frames
    (no hace falta que sean seguidos: con el robot en movimiento el tag parpadea).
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
    if tam is not None:                   # veo el tag de la meta en este frame
        mem.frames_sin_meta = 0
        if reconocida and tam >= TAG_PX_A_PARAR:    # ya esta a PARAR_A_CM o menos
            llegar_a_meta("a ~" + str(int(tag_a_cm(tam))) + " cm")
            return True
        return False
    # No la veo en este frame. Si ya estaba cerca, el tag pudo salirse de la imagen o desenfocarse: cuenta como llegada
    if reconocida and mem.ultimo_tam_meta >= META_PERDIDA_RATIO * TAG_PX_A_PARAR:
        mem.frames_sin_meta += 1
        if mem.frames_sin_meta >= FRAMES_TAG_PERDIDO:
            llegar_a_meta("tag fuera de la imagen estando cerca (llego a " + str(int(mem.ultimo_tam_meta)) + " px)")
            return True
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
def decidir(info, confirmados):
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
            if mem.t13 == "girando":
                mem.t13_inicio = ahora      # el obstaculo interrumpio el giro: vuelve a contar
                mem.frames_ok13 = 0
            mem.ultima_accion = "obstaculo retirado: sigo"
            print("Obstaculo retirado: reanudo")
        return

    # ---- Buscando el carril: gira en el lugar ----
    if mem.estado == "BUSCANDO":
        if hay_obstaculo_ahora(ahora):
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
        if revisar_estaciones(info, confirmados, ahora):
            return
        if indicacion_13(info, confirmados, ahora):
            return                      # giro obligatorio del tag 13 (no mira el carril)
        if info["carril"]:
            mem.perdido_frames = 0
            mem.t_perdido_curva = None
            av, lat, giro = movimiento.calcular_mando(info)
            if mem.meta is not None and meta_vista_recientemente() and av > VELOCIDAD_APROXIMACION:
                k = VELOCIDAD_APROXIMACION / av     # va lento cerca de la base para frenar a tiempo
                av = VELOCIDAD_APROXIMACION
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