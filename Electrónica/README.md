# Electrónica - Robot Nika

Documentación eléctrica, esquemáticos, diseño de circuito impreso, asignación de pines y pruebas de validación del sistema electrónico del robot móvil autónomo **Nika**.

## Estructura de la carpeta

* **Bitácora de Desarrollo Electrónico — Proyecto NIKA.pdf**: Diario técnico completo con el inventario de componentes, tablas de asignación de pines (Raspberry Pi 5, ESP32 DevKit V1, drivers TB6612FNG y sensores), criterios de diseño y resultados de pruebas térmicas y de integración.
* **PCB NIKA**: Archivos definitivos de la tarjeta de doble cara (Nika_schematic.pdf, editable de Fusion 360 Nika_Electronica_Editable.f3z y paquete Gerber de fabricación NIKA.zip).
* **Diagrama Electrónico**: Diagramas de bloques y conexionado general del sistema.
* **Fase 1 (Validación Electrónica)**: Evidencias en video de las pruebas iniciales de tracción y giro de los motorreductores.

## Especificaciones de calibración y operación

| Parámetro / Módulo | Valor / Configuración | Observación técnica |
| :--- | :--- | :--- |
| **Batería principal** | LiPo 2S (7,4 V, 5000 mAh) | Alojada en el compartimento inferior extraíble; alimenta los reguladores y la etapa de potencia de motores (VMOT en drivers). |
| **Regulador XL4016E1 (Lógica principal)** | **5,0 V DC** (tolerancia máx. 0,02 V / hasta 5,02 V) | Regulador externo con disipación libre; alimenta Raspberry Pi 5, ESP32 DevKit V1 y etapa lógica (VCC) de los drivers TB6612FNG. |
| **Regulador XL4005 (Lógica de encoders y habilitación)** | **3,3 V DC exactos** | Soldado directamente en la PCB; alimenta la parte lógica (VCC/GND) de los 4 encoders y los pines STBY de ambos drivers (la potencia de los motores proviene directamente de los drivers). |
| **Sistema infrarrojo (KY-005 + Receptor IR)** | Resistencia serie de **220 Ω** en emisor; LED receptor negro directo | El emisor KY-005 incorpora una resistencia de 220 Ω para protección; el LED receptor infrarrojo va conectado de forma directa (sin resistencia externa) para garantizar la lectura correcta de tramas. |
| **Interruptor general (POWER)** | Encendido general del sistema | Energiza todo el robot. **Protocolo de apagado:** apagar primero la Raspberry Pi 5 por software desde el computador antes de abrir el interruptor POWER. |
| **Parada de emergencia (STOP)** | Botón de retención en línea de 3,3 V | Debe mantenerse **accionado (enclavado)** para habilitar el movimiento; al liberarlo o desaccionarlo, corta la salida del regulador de 3,3 V dejando sin alimentación los encoders y los pines STBY de los drivers. |
