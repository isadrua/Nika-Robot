# 💻 Software — Nika-Robot

<div align="center">

**Sistema de visión, navegación, comunicación y control del robot Nika**

</div>

---

## 📖 Descripción

La carpeta `SRC` contiene el software desarrollado para controlar el robot móvil Nika.

El sistema combina visión por computadora, seguimiento de carril, detección de obstáculos, reconocimiento de AprilTags, comunicación I2C con ESP32 y control de estaciones infrarrojas.

---

## 🚀 Versión principal

La implementación vigente se encuentra en **`Nika_Modulos_V2/`**.

Para iniciar el robot desde la Raspberry Pi:

```bash
cd SRC/Nika_Modulos_V2
python3 main.py
```

Después, abrir el panel web desde un navegador:

```text
http://IP_DE_LA_RASPBERRY:8000
```

> Los ajustes principales pueden modificarse en `Nika_Modulos_V2/config.py`.

---

## 🗂️ Estructura

```text
SRC/
├── 🧠 Nika_Modulos_V2/
│   ├── main.py
│   ├── config.py
│   ├── camara.py
│   ├── vision.py
│   ├── vision_carril.py
│   ├── vision_obstaculos.py
│   ├── vision_tags.py
│   ├── decisiones.py
│   ├── movimiento.py
│   ├── comunicacion.py
│   ├── estaciones_ir.py
│   ├── sensores.py
│   ├── memoria.py
│   ├── transmision.py
│   ├── servidor_web.py
│   ├── pagina.html
│   ├── panel_ir.py
│   └── registro.py
├── 🔧 Nika_Modulos/
├── 🔌 Codigos_ESP32/
├── 🧪 Pruebas/
└── 📦 Obsoletos/
```

---

## 🧠 Arquitectura del software

### `main.py`

Coordina los módulos del sistema y ejecuta el ciclo principal:

1. Captura una imagen.
2. Procesa el carril y los obstáculos.
3. Reconoce tags.
4. Evalúa decisiones y movimientos.
5. Envía órdenes a la ESP32.
6. Publica el video y la telemetría web.

### `camara.py`

Controla la cámara Raspberry Pi y prepara los frames para el procesamiento.

### `vision.py`

Integra el análisis de:

- Carril.
- Obstáculos.
- AprilTags.

### `vision_carril.py`

Detecta las líneas roja y azul de la pista, calcula el desvío y determina el rumbo.

### `vision_obstaculos.py`

Identifica superficies fuera del suelo y calcula una distancia aproximada al obstáculo.

### `vision_tags.py`

Reconoce markers AprilTag 36h11 utilizados como identificadores, órdenes e indicaciones.

### `decisiones.py`

Define el comportamiento automático y las maniobras asociadas a tags y estaciones.

### `movimiento.py`

Convierte decisiones y correcciones de navegación en movimiento continuo de avance, lateral y giro.

### `comunicacion.py`

Se comunica con la ESP32 mediante I2C y obtiene datos de encoders y telemetría.

### `estaciones_ir.py`

Administra el enlace infrarrojo para intercambiar pulsos con las estaciones de carga y descarga.

### `servidor_web.py`

Implementa el servidor Flask, el estado del robot, la transmisión de video y los controles web.

### `pagina.html`

Contiene la interfaz web para visualizar el robot y operar acciones manuales o automáticas.

### `memoria.py`

Mantiene el estado compartido entre los hilos de visión, navegación, comunicación y servidor web.

### `sensores.py`

Lee el sensor de final de carrera utilizado para identificar el estado de carga.

### `registro.py`

Permite registrar datos de curvas y movimientos para posterior análisis.

---

## 🔄 Flujo principal

```text
Cámara
  ↓
Procesamiento de visión
  ↓
Carril + Obstáculos + Tags
  ↓
Decisiones de navegación
  ↓
Órdenes I2C
  ↓
ESP32 controla motores y encoders
```

---

## 🌐 Panel web

El servidor web ofrece:

- Video en vivo.
- Estado de navegación.
- Información de carril y obstáculos.
- Estado de carga.
- Telemetría de encoders.
- Control manual.
- Calibración del suelo.
- Reinicio del sistema.
- Prueba de giro de 90 grados.

---

## 🔌 Comunicación entre sistemas

| Sistema | Función |
|---|---|
| Raspberry Pi | Visión, decisiones, servidor web y navegación |
| ESP32 | Control directo de motores y lectura de encoders |
| I2C | Comunicación Raspberry Pi ↔ ESP32 |
| GPIO infrarrojo | Enlace con estaciones de carga y descarga |

Configuración I2C principal:

- Bus: `/dev/i2c-1`
- Dirección de la ESP32: `0x08`
- Comando de movimiento: avance, lateral y giro

---

## 📡 Navegación

El comportamiento de navegación incluye:

- Seguimiento automático de líneas.
- Corrección lateral.
- Compensación en curvas.
- Frenado ante obstáculos.
- Búsqueda del carril si se pierde.
- Reconocimiento de estaciones.
- Aproximación a objetivos.
- Maniobras asociadas a tags especiales.

Los parámetros pueden ajustarse en `config.py`, incluyendo velocidad, sensibilidad de visión, distancias, franjas de análisis y tiempos de maniobra.

---

## 🧪 Pruebas y versiones

### `Nika_Modulos/`

Versión modular anterior utilizada como base de desarrollo.

### `Codigos_ESP32/`

Firmwares desarrollados para el control de motores, movimiento y telemetría.

### `Pruebas/`

Programas destinados a validar componentes, I2C y movimientos específicos.

### `Obsoletos/`

Versiones antiguas conservadas únicamente como referencia o respaldo histórico. No forman parte de la ejecución principal actual.

---

## 🛠️ Dependencias principales

- Python 3.
- OpenCV.
- NumPy.
- Flask.
- Picamera2.
- libcamera.
- GPIO Zero.
- smbus.

---

## ⚠️ Recomendaciones

- Ejecutar el sistema en la Raspberry Pi con la cámara y los buses habilitados.
- Revisar `config.py` antes de cambiar velocidades o distancias.
- Mantener activa la parada de emergencia durante las pruebas.
- Ejecutar primero pruebas de motores y comunicación I2C.
- Verificar que la versión utilizada sea `Nika_Modulos_V2`.
- No modificar archivos dentro de `Obsoletos/` como parte del sistema vigente.

---

<div align="center">

**Nika-Robot · Área de Software**

</div>
