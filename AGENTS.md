# AGENTS.md — ADSM (Tobillo Protésico Activo · MoPI ULSA)

## 1. Contexto del proyecto

- **Proyecto (`ADSM`):** *Prototipo Escalado (1:2) de Tobillo Protésico Activo de 1 Grado de Libertad (GDL) sagital* para ajuste angular automático en amputaciones transtibiales.
- **Origen y estado:** Nació como **proyecto de clase** (*Análisis y Diseño de Sistemas Mecatrónicos*) y los docentes orientaron evolucionarlo a **MoPI — Proyecto de Investigación**. El contenido actual de `01_`–`05_` es la **línea base v1 (prototipo de curso)** y **no un diseño congelado**.
- **Institución y carrera:** Universidad Tecnológica La Salle (**ULSA**), León, Nicaragua — **Ingeniería en Mecatrónica y Sistemas de Control (IMS)**.
- **Modalidad objetivo:** **MoPI — Proyecto de Investigación** (obligatorio para ingenierías; *Reglamento `ULSAMoPI2025` V05*, reforma del 10/11/2025).
- **Actores y contactos:** Autor registrado en el repositorio: **Carlos Espinoza**; revisor académico previo: **MSc. Kevin Josué Flores Carvajal**; Jefatura IMS: **Ing. Edward Chavarría** (`jefatura.ims-iel@ulsa.edu.ni`, Oficina E103).

## 2. Fuente de documentación en Notion

- **Documento principal:** *Tobillo Protésico Activo - Documento Preliminar ULSA 2026*
  - URL: `https://app.notion.com/p/Tobillo-Prot-sico-Activo-Documento-Preliminar-ULSA-2026-3aeec3aa4b57810284e6cb2ef790d45c`
  - Page ID: `3aeec3aa-4b57-8102-84e6-cb2ef790d45c`
  - Referenciada en `@04_Sistema_Control/Simulaciones/simular_campana_150_corridas.m` como `Tabla 10`.
- Cuando las herramientas MCP de **Notion** estén activas, ejecutar primero el skill `adsm-notion-sync` antes de modificar decisiones académicas, objetivos o métricas del protocolo.

## 3. Estructura del repositorio

Ver `@README.md` *(nota: actualmente solo documenta 3 subsistemas y omite `04_Sistema_Control/` y `05_Referencia/`)*.

- `01_Sistema_Mecanico/` — Cálculos, BOM (`Lista de materiales.xlsx`), modelos CAD (`.f3d`, `.step`, `.stl`, SolidWorks ref.), planos PDF (`P-01`..`P-07`, `P-ASM-01`), simulaciones y evidencias.
- `02_Sistema_Electronico/` — Arquitectura, esquemáticos, cableado, alimentación, BOM/datasheets, control/GPIO y carpeta `07_Pruebas/`.
- `03_Sistema_Computacional/` — Firmware canónico ESP32 (`Firmware/codigo_final/codigo_final.ino`), configuración NVS/MQTT (`Configuracion/mapa_topicos_mqtt.md`), interfaz Node-RED (`Interfaz/flujo_nodered_tobillo.json`) y evidencias de depuración.
- `04_Sistema_Control/` — Algoritmos C++ (`ClasificadorTerreno.*`, `ControladorPosicion.*`), modelo linealizado MATLAB, campaña de 150 corridas (`.m` + `.csv`), modelo Simulink `.slx`, diagramas FSM y memorias/reportes de validación.
- `05_Referencia/` — Bibliografía técnica base (incluye `au-weber-herr-2007-IEEE-biomech-design-of-PAFP.pdf` restaurado desde el commit `295b4aa`).

## 4. Invariantes obligatorios

1. **Integridad científica (ULSA MoPI Art. 59e–f):** Jamás fabricar datos, capturas FEA, mediciones experimentales ni métricas estadísticas. Todo valor publicado en `.md`/`.pdf` debe derivarse reproduciblemente de scripts, CSV o logs reales del repositorio.
2. **Fuente única de verdad:** Al actualizar parámetros o especificaciones, mantener consistencia entre planos, BOM, firmware, modelos de control, contrato MQTT/Node-RED y reportes.
3. **Lista blanca en `@.gitignore`:** La raíz ignora todo (`/*`). Cualquier archivo o carpeta nueva en raíz requiere excepción explícita (`!/...`) en `.gitignore`.
4. **Entorno cloud (`@.agents/environment.json`):** Python 3.12 con `numpy`, `scipy`, `matplotlib`, `pandas`, `openpyxl`, `control`, `scikit-fuzzy` (`skfuzzy`), `pypdf`, `reportlab` y `poppler-utils` (`pdfinfo`, `pdftotext`, `pdftoppm`).

## 5. Evolución hacia MoPI y brechas conocidas (backlog a validar con Notion)

1. **Evolución de diseño v1 → MoPI:** Rediseñar el **modelo 3D** (geometría, tolerancias, manufactura/materiales y montaje coaxial real de sensores), mejorar la **interacción física y biomecánica** (interfaz de carga, contacto con terreno, transmisión y banco de ensayos) y fortalecer electrónica, control y validación experimental.
2. **Requisitos reglamentarios MoPI (Art. 30–33):** Confirmar equipo de **3 a 4 estudiantes** y encuadre formal como *Proyecto de Investigación* (no *Proyecto Fin de Curso* ni *Monografía*).
3. **Control y validación (`04_Sistema_Control/`):** Reconciliar los 4 modelos/controladores divergentes (`modelo_linealizado_planta.m` con `K=4.145` y `ts=653 ms`, `Tobillo_Protesico_Control_v6.slx` con `K=15`, `ControladorPosicion.cpp` a `100 Hz` y `codigo_final.ino` a `50 Hz` sin enlazar los `.cpp`). Corregir sesgo metodológico en `simular_campana_150_corridas.m` (fallos fijos solo en histéresis e histéresis sin estado) y la triple contradicción CSV vs `Reporte_Validacion_Control.md` vs `.pdf` (`97.33%` vs `94.67%`).
4. **Hardware, firmware y documentación:** Unificar husillo (`M8 paso 1.25 mm` vs `T8 paso 2 mm`), motor GA25-370 (`130`/`400`/`500 RPM`), rango (`±15°` vs `±30°`) y rodamientos (`606RS` vs `686ZZ`); documentar o corregir `AS5600` (actualmente lee magnitud `REG_MAGNITUDE_H`, no ángulo de 12 bits) y giroscopio `MPU-6050` (descartado); poblar `02_Sistema_Electronico/07_Pruebas/{Procedimientos,Resultados}`; aportar capturas reales de malla/contornos FEA en `01_Sistema_Mecanico/Simulaciones/`; eliminar duplicación de sketches entre `02_` y `03_`; corregir `[object Object]` en el `Heartbeat` de Node-RED y desalineación en `mapa_topicos_mqtt.md`.
