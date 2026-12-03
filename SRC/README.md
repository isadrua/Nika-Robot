# 💻 Software — Nika-Robot

<div align="center">

**Sistema de visión, navegación, comunicación y control del robot Nika**

</div>

---

## 📖 Descripción

La carpeta `SRC` contiene el software desarrollado para controlar el robot móvil Nika.

El sistema combina visión por computadora, seguimiento de carril, detección de obstáculos, reconocimiento de AprilTags, comunicación I2C con ESP32 y control de estaciones infrarrojas.

---

## 📥 Instalación antes del primer arranque

### 1. Descargar y ubicar el proyecto

En GitHub, abra el repositorio [Nika-Robot](https://github.com/isadrua/Nika-Robot), seleccione **Code → Download ZIP** y extraiga el archivo. En la Raspberry Pi, coloque la carpeta extraída en `~/Documents/Integrador` y asegúrese de que se llame `Nika-Robot`.

La carpeta debe quedar con esta estructura, sin una segunda carpeta `Nika-Robot` anidada:

```text
~/Documents/Integrador/Nika-Robot/
├── SRC/
├── Mecánica/
├── Electrónica/
└── ...
```

### 2. Identificar el programa de la Raspberry Pi

La carpeta de ejecución utilizada en NIKA es:

```text
~/Documents/Integrador/Nika-Robot/SRC/Nika_Modulos_V2
```

Mantenga juntos `main.py`, los demás módulos Python (`.py`) y `pagina.html`. `main.py` inicia el control del vehículo; los módulos atienden la cámara, la navegación, los sensores y la comunicación con la ESP32; `pagina.html` contiene la interfaz web. Si la distribución descargada tiene otra estructura, localice la carpeta que contiene `main.py` y `pagina.html` y úsela como directorio de ejecución.

### 3. Identificar y cargar el programa de la ESP32

En el computador de programación, abra una copia del proyecto y busque el archivo `Nika_Control_V3.ino` dentro de la carpeta extraída:

```text
SRC/Codigos_ESP32/Nika_Control_ESP32_V3/Nika_Control_V3.ino
```

Este programa controla los motores y lee los encoders. Para programar una ESP32 nueva:

1. Abra `Nika_Control_V3.ino` en el IDE de Arduino. Si el IDE solicita crear la carpeta `Nika_Control_V3` para el sketch, acepte.
2. Conecte la ESP32 por USB.
3. Seleccione la placa **ESP32 DevKit V1** y el puerto correspondiente.
4. Pulse **Subir**.

Una vez cargado, el programa permanece en la placa para los siguientes arranques.

## 🚀 Iniciar el software

La implementación vigente de la Raspberry Pi se encuentra en `SRC/Nika_Modulos_V2/`. Desde una terminal de la Raspberry Pi, ejecute:

```bash
cd ~/Documents/Integrador/Nika-Robot/SRC/Nika_Modulos_V2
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
│   ├── lectura_ir.py
│   ├── lectura_ir_V12.py
│   ├── sensores.py
│   ├── memoria.py
│   ├── transmision.py
│   ├── servidor_web.py
│   ├── pagina.html
│   ├── panel_ir.py
│   ├── registro.py
│   ├── registro_curvas.csv
│   ├── prueba_ir.py
│   └── Prueba_faro1.py
├── 🔧 Nika_Modulos/
│   ├── Infrarrojos.py
│   ├── camara.py
│   ├── comunicacion.py
│   ├── config.py
│   ├── decisiones.py
│   ├── estaciones_ir.py
│   ├── main.py
│   ├── memoria.py
│   ├── movimiento.py
│   ├── pagina.html
│   ├── sensores.py
│   ├── servidor_web.py
│   ├── transmision.py
│   ├── vision.py
│   ├── vision_carril.py
│   ├── vision_obstaculos.py
│   └── vision_tags.py
├── 🔌 Codigos_ESP32/
│   ├── Nika_Control_ESP32_V2/Nika_Control_V2.ino
│   └── Nika_Control_ESP32_V3/Nika_Control_V3.ino
├── 🧪 Pruebas/
│   └── Nika_Control_I2C/Nika_Control_I2C.ino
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

## 📜 Licencia

El software de esta carpeta se distribuye bajo la [Licencia MIT](../LICENSE).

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
