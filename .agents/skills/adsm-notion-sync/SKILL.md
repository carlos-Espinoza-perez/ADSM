---
name: adsm-notion-sync
description: Reads and cross-checks the ADSM preliminary MoPI document in Notion (page 3aeec3aa-4b57-8102-84e6-cb2ef790d45c) against the local repository subsystems and ULSA MoPI rules. Use when Notion MCP tools are active to ingest objectives, Tabla 10, rubrics, or notes, or to plan updates between Notion and Git. Do not use when Notion MCP is unavailable or for pure local Python/PDF verification.
---

# Sincronización ADSM ↔ Notion

Procedimiento estándar para alinear la documentación de Notion con el repositorio `ADSM` y las exigencias MoPI de ULSA Nicaragua.

## 1. Verificar disponibilidad de Notion MCP

- Confirma que las herramientas MCP de **Notion** están cargadas en la sesión actual.
- Si **no** están disponibles, informa al usuario que conecte el plugin oficial de Notion y abra una nueva conversación en este proyecto (o configure un secreto HTTP `NOTION_API_KEY` para `api.notion.com`). No inventes contenido de Notion.

## 2. Leer página raíz y subpáginas

- Lee la página principal **`3aeec3aa-4b57-8102-84e6-cb2ef790d45c`** (*Tobillo Protésico Activo - Documento Preliminar ULSA 2026*).
- Enumera y lee todas las subpáginas y bases de datos hijas relevantes, buscando especialmente:
  - Título oficial, planteamiento, justificación, hipótesis y **objetivos** (general y específicos).
  - **Tabla 10** (referenciada en `04_Sistema_Control/Simulaciones/simular_campana_150_corridas.m`).
  - Integrantes del equipo (validar regla MoPI de 3–4 estudiantes), tutor, cronograma y presupuesto.
  - Rúbricas cuantitativas, plantillas o guías de **SIGA-Estudiante** si fueron copiadas en Notion.

## 3. Contrastar Notion contra el repositorio local

Compara los hallazgos de Notion frente a `01_Sistema_Mecanico/`–`05_Referencia/` y la lista de brechas de `AGENTS.md`:
- Especificaciones de hardware (husillo, motor, rodamientos, rango angular, sensores reales `AS5600`/`MPU-6050`).
- Estrategia de control y parámetros de simulación (`Tabla 10` vs scripts `.m`/`.csv` y `codigo_final.ino`).
- Datos faltantes para MoPI (pruebas experimentales en banco, FEA, bibliografía APA 7).

## 4. Proponer plan de sincronización (antes de sobrescribir)

- Presenta una tabla clara de **divergencias** (`Tema` | `Dice Notion` | `Dice Repo` | `Acción recomendada`).
- **Pide confirmación explícita del usuario** antes de editar/sobrescribir páginas en Notion o reescribir memorias y código técnico en Git.
