# 🤖 Nika-Robot

<div align="center">

**Robot móvil autónomo desarrollado para el Semestre Integrador**

**Universidad Tecnológica de Pereira · Grupo de trabajo #3**

![Python](https://img.shields.io/badge/Python-3776AB?style=for-the-badge&logo=python&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-5C3EE8?style=for-the-badge&logo=opencv&logoColor=white)
![Raspberry Pi](https://img.shields.io/badge/Raspberry%20Pi-A22846?style=for-the-badge&logo=raspberrypi&logoColor=white)
![ESP32](https://img.shields.io/badge/ESP32-E7352C?style=for-the-badge&logo=espressif&logoColor=white)
![Licencias](https://img.shields.io/badge/Licencias-MIT%20%7C%20CC--BY--4.0%20%7C%20CERN--OHL--S--2.0-blue?style=for-the-badge)

</div>

---

## 📖 Acerca del proyecto

**Nika-Robot** es un prototipo de robot móvil autónomo diseñado para seguir una trayectoria, detectar obstáculos y reconocer estaciones mediante visión artificial.

El sistema integra:

- Navegación basada en visión por computadora.
- Reconocimiento de marcadores visuales.
- Comunicación entre Raspberry Pi y ESP32.
- Control de motores y sensores.
- Diseño mecánico y fabricación de piezas impresas en 3D.
- Interfaz web para supervisar y controlar el robot.
- Documentación técnica del desarrollo.

---

## ✨ Características principales

- 🛣️ Seguimiento automático de carriles.
- 🚧 Detección y evasión de obstáculos.
- 🏷️ Reconocimiento de tags y estaciones.
- 🔄 Comunicación I2C con la etapa de control.
- 📷 Transmisión de video y telemetría.
- 🧠 Módulos de navegación, visión y decisiones independientes.
- 🖨️ Diseño mecánico adaptable y piezas fabricables en 3D.
- 🌐 Panel web para operación y seguimiento.

---

## 🗂️ Estructura del repositorio

```text
Nika-Robot/
├── 📂 SRC/                 Código de visión, navegación y control
├── 📂 Mecánica/            CAD, STEP, STL y bocetos
├── 📂 Electrónica/         PCB, esquemas y validación electrónica
├── 📂 Documentación/       Actas, propuestas y bitácoras
├── 📄 LICENSE              Licencia MIT
└── 📄 README.md            Descripción general del proyecto
```

---

## 📂 Áreas del proyecto

| Área | Contenido |
|---|---|
| [**Software**](./SRC/) | Código Python para visión, navegación, telemetría, comunicación I2C y servidor web |
| [**Mecánica**](./Mecánica/) | Ensamble CAD, bocetos y modelos STL para impresión 3D |
| [**Electrónica**](./Electrónica/) | Diagramas, PCB, esquemáticos y evidencias de pruebas |
| [**Documentación**](./Documentación/) | Actas, propuestas formales y bitácoras del semestre integrador |

---

## 🧰 Tecnologías utilizadas

- **Python** para el software principal.
- **OpenCV** y NumPy para procesamiento de imágenes.
- **PiCamera2** y libcamera para adquisición de video.
- **Flask** para el panel web y transmisión.
- **I2C** para comunicar la Raspberry Pi con el ESP32.
- **GPIO Zero** para sensores y final de carrera.
- **C++ / Arduino** para el firmware de control.
- **Fusion 360**, STEP, STL y PDF para la documentación mecánica.

---

## ⚙️ Ejecución del sistema principal

El programa principal se encuentra en [SRC/Nika_Modulos_V2/main.py](./SRC/Nika_Modulos_V2/main.py).

Desde la carpeta del proyecto en la Raspberry Pi, ingresar a la carpeta de la versión principal y ejecutar:

```bash
cd SRC/Nika_Modulos_V2
python3 main.py
```

Después, abrir desde un navegador:

```text
http://IP_DE_LA_RASPBERRY:8000
```

> Los ajustes principales de cámara, navegación, velocidad, visión y comunicación pueden configurarse en [SRC/Nika_Modulos_V2/config.py](./SRC/Nika_Modulos_V2/config.py).

---

## 🔧 Hardware utilizado

- Raspberry Pi 5.
- ESP32 DevKit V1.
- Cámara Raspberry Pi.
- Drivers TB6612FNG.
- Motorreductores con encoders.
- Sensores infrarrojos.
- Sensores de final de carrera.
- Batería LiPo 2S.
- Reguladores XL4016 y XL4005.

---

## 🚀 Estado del proyecto

El repositorio reúne avances funcionales, diseños, pruebas y versiones evolutivas del desarrollo de Nika-Robot.

Las distintas carpetas contienen archivos editables y finales asociados a las fases de:

1. Diseño mecánico.
2. Integración electrónica.
3. Desarrollo de control y navegación.
4. Validación del sistema completo.

---

## 👥 Equipo de trabajo

| Integrante | Rol |
|---|---|
| **Isabella Delgado Rúa** | Mecánica y documentación |
| **Alejandra Corrales Sanchez** | Electrónica |
| **Juan José Ospina Otálvaro** | Programación y líder de equipo |

---

## 📜 Licencia

El proyecto utiliza licencias según el área:

| Área | Licencia |
|---|---|
| [**SRC/**](./SRC/) | [MIT](./LICENSE) |
| [**Mecánica/**](./Mecánica/) y [**Electrónica/**](./Electrónica/) | CERN-OHL-S-2.0 y CC-BY-4.0 |
| [**Documentación/**](./Documentación/) | CC-BY-4.0 |

El archivo [LICENSE](./LICENSE) describe estos alcances y contiene el texto MIT. Los textos oficiales de CERN-OHL-S-2.0 y CC-BY-4.0 están enlazados allí.

---

<div align="center">

**Nika-Robot · Universidad Tecnológica de Pereira**

</div>