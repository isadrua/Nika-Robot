# 🤖 Mecánica — Nika-Robot

<div align="center">

**Diseño, fabricación y evolución del chasis del robot Nika**

</div>

---

## 📦 Contenido

Esta carpeta reúne los recursos mecánicos utilizados para diseñar, fabricar y ensamblar el robot:

- **Archivos CAD** del diseño completo.
- **Archivos STEP** para edición e intercambio entre plataformas.
- **Modelos STL** preparados para impresión 3D.
- **Bocetos y planos** en PDF y DXF.
- **Versiones inicial y definitiva** del chasis.

---

## 🗂️ Estructura

```text
Mecánica/
├── 📐 Bocetos/
│   ├── Chasis Nika (drawing).pdf
│   ├── BOM (with magnetic body).pdf
│   ├── BOM (without magnetic body).pdf
│   └── Main base.dxf
├── 🧩 Diseño Nika/
│   ├── Nika design.step
│   └── Nika design.f3z
└── 🖨️ STL/
    ├── STL diseño inicial/
    └── STL diseño definitivo/
        └── Main base.dxf
```

---

## 🧩 Diseño principal

Dentro de **`Diseño Nika/`** se encuentran los archivos de referencia del ensamble completo:

| Archivo | Uso |
|---|---|
| `Nika design.step` | Modelo tridimensional interoperable del diseño completo |
| `Nika design.f3z` | Archivo editable creado en Autodesk Fusion |

> Se recomienda utilizar el diseño STEP para visualizar el modelo en diferentes programas CAD o para importarlo en otro entorno de diseño.

---

## 🖨️ Modelos para impresión 3D

Los archivos STL están organizados en dos etapas:

### STL definitivos

La carpeta **`STL/STL diseño definitivo/`** contiene las piezas finales del chasis y sus soportes. Incluye componentes estructurales y soportes para la batería, cámara, placa electrónica, Raspberry Pi, regulador, motores y ruedas.

### STL iniciales

La carpeta **`STL/STL diseño inicial/`** conserva los prototipos y primeras piezas utilizadas durante la validación temprana del diseño.

Cada archivo STL representa una pieza individual. Antes de imprimir:

1. Abrir el archivo en el laminador de preferencia.
2. Verificar orientación, escala y soportes.
3. Confirmar el tamaño del nozzle y la altura de capa.
4. Ajustar el relleno según la carga y función de la pieza.

---

## ✏️ Bocetos

La carpeta **`Bocetos/`** contiene los documentos de referencia del diseño mecánico:

| Archivo | Uso |
|---|---|
| `Chasis Nika (drawing).pdf` | Boceto general del chasis y distribución de componentes |
| `BOM (with magnetic body).pdf` | Lista de materiales del diseño con cuerpo magnético |
| `BOM (without magnetic body).pdf` | Lista de materiales del diseño sin cuerpo magnético |
| `Main base.dxf` | Archivo CAD de la base principal |

---

## 🛠️ Recomendaciones de fabricación

- Utilizar configuraciones de impresión apropiadas para piezas estructurales y componentes sometidos a cargas.
- Revisar el ajuste de acoples, soportes y orificios antes de imprimir piezas completas.
- Mantener el mismo sistema de unidades y verificar la escala al importar archivos STEP o STL.
- Comparar piezas nuevas con la versión definitiva antes de reemplazar componentes utilizados en el ensamble.
- Conservar los archivos originales sin modificar y exportar versiones nuevas con nombres descriptivos.

---

## 📄 Convenciones de archivos

- `.step`: ensamble o modelo tridimensional para intercambio y edición.
- `.f3z`: proyecto editable de Autodesk Fusion.
- `.dxf`: dibujo CAD intercambiable de piezas.
- `.stl`: geometría preparada para impresión 3D.
- `.pdf`: planos, bocetos y documentación visual.

---

## 📜 Licencia

Los archivos de esta área se distribuyen bajo CERN-OHL-S-2.0 y CC-BY-4.0. Consulte el archivo [LICENSE](../LICENSE) para los alcances y los enlaces a los textos oficiales.

---

<div align="center">

**Nika-Robot · Área Mecánica**

</div>