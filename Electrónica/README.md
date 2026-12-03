# ⚡ Electrónica — Robot Nika

<div align="center">

**Diseño, integración y validación del sistema electrónico de Nika-Robot**

</div>

---

## 📖 Descripción

Esta carpeta contiene la documentación eléctrica, esquemáticos, asignación de pines, diseño de PCB y evidencias de validación del sistema electrónico del robot móvil autónomo **Nika**.

---

## 🗂️ Estructura

```text
Electrónica/
├── 📘 Bitácora de Desarrollo Electrónico.pdf
├── 🖼️ Diagrama Electrónico/
│   ├── Connections.png
│   └── Power.png
├── 🧪 Fase 1 (Validación Electrónica)/
│   ├── Evidencia funcionamiento de motores (avance y retroceso).mp4
│   └── Evidencia funcionamiento de motores (giros).mp4
└── 🔌 PCB NIKA/
    ├── Nika_schematic.pdf
    ├── Nika_Electronica_Editable.f3z
    ├── NIKA.zip
    └── README.md
```

---

## 🧩 Componentes principales

- Raspberry Pi 5.
- ESP32 DevKit V1.
- Dos drivers TB6612FNG.
- Cuatro encoders.
- Sensores infrarrojos.
- Cámara Raspberry Pi.
- Interruptor general de alimentación.
- Pulsador de parada de emergencia.
- Reguladores de tensión XL4016E1 y XL4005.
- Batería LiPo 2S.

---

## 📄 Contenido de la carpeta

| Carpeta o archivo | Descripción |
|---|---|
| [**PCB NIKA/**](./PCB%20NIKA/) | Archivos editables, esquemático PDF y paquete Gerber de fabricación |
| [**Diagrama Electrónico/**](./Diagrama%20Electrónico/) | Diagramas de alimentación (`Power.png`) y conexiones (`Connections.png`) |
| [**Fase 1 (Validación Electrónica)**](./Fase%201%20(Validación%20Electrónica)/) | Evidencias de avance, retroceso y giros |
| **Bitácora de Desarrollo Electrónico.pdf** | Inventario, pines, criterios de diseño y resultados de integración |

---

## 🔋 Alimentación y reguladores

| Parámetro / módulo | Configuración | Observación técnica |
|---|---|---|
| **Batería principal** | LiPo 2S, 7,4 V, 5000 mAh | Alimenta los reguladores y la etapa de potencia de los motores mediante VMOT |
| **XL4016E1 — lógica principal** | 5,0 V DC, hasta 5,02 V | Alimenta Raspberry Pi 5, ESP32 y la etapa lógica VCC de los drivers |
| **XL4005 — encoders y habilitación** | 3,3 V DC | Alimenta los cuatro encoders y los pines STBY de ambos drivers |

---

## 🛑 Encendido y parada

### Interruptor general — POWER

El interruptor energiza todo el sistema.

**Antes de desconectar la alimentación:**

1. Apagar la Raspberry Pi por software desde el computador.
2. Esperar a que termine el apagado.
3. Abrir el interruptor **POWER**.

### Parada de emergencia — STOP

El botón de retención debe mantenerse **accionado** para habilitar el movimiento.

Al liberarlo:

- Se corta la salida de 3,3 V.
- Los encoders quedan sin alimentación.
- Los pines STBY de los drivers quedan deshabilitados.

---

## 📡 Sistema infrarrojo

| Componente | Configuración |
|---|---|
| Emisor KY-005 | Resistencia serie de **220 Ω** |
| LED receptor infrarrojo | Conexión directa, sin resistencia externa |

Esta configuración permite proteger el emisor y garantizar la lectura correcta de las tramas infrarrojas.

---

## 🧪 Validación electrónica

Las pruebas iniciales incluyen:

- Funcionamiento de motores hacia adelante.
- Funcionamiento de motores hacia atrás.
- Giros a izquierda y derecha.
- Comprobación de alimentación y habilitación.
- Integración con Raspberry Pi y ESP32.
- Revisión térmica y de estabilidad.

---

## 🛠️ Uso de los archivos

- Abrir `Power.png` y `Connections.png` para consultar la alimentación y las conexiones del sistema.
- Consultar `Nika_schematic.pdf` para revisar el esquemático.
- Usar `Nika_Electronica_Editable.f3z` para modificar el diseño en Autodesk Fusion.
- Utilizar `NIKA.zip` como paquete de fabricación para la PCB.
- Revisar la bitácora antes de realizar cambios en pines o fuentes.

---

## ⚠️ Recomendaciones

- Verificar polaridad antes de conectar la batería.
- No energizar los motores sin revisar la salida de los reguladores.
- Confirmar tensión y tierra común entre todos los módulos.
- Mantener habilitada la parada de emergencia durante pruebas.
- Apagar primero la Raspberry Pi y luego desconectar la alimentación general.
- Documentar cualquier modificación de cables, pines o componentes.

---

## 📜 Licencia

Los archivos de esta área se distribuyen bajo CERN-OHL-S-2.0 y CC-BY-4.0. Consulte el archivo [LICENSE](../LICENSE) para los alcances y los enlaces a los textos oficiales.

---

<div align="center">

**Nika-Robot · Área Electrónica**

</div>
