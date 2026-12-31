---
name: mopi-auditoria-ulsa
description: Audits ADSM academic documents, protocols, technical reports, and defense slides against ULSA Nicaragua MoPI 2025 (V05) Articles 57-60, APA 7th edition, and Biblioteca RB-2026 requirements. Use when reviewing or preparing MoPI deliverables for Ingenieria en Mecatronica y Sistemas de Control. Do not use for firmware compilation or Notion syncing.
---

# Auditoría de Entregables MoPI — ULSA Nicaragua (IMS)

Sigue este procedimiento al revisar cualquier propuesta, protocolo, informe técnico, manuscrito o presentación de defensa de `ADSM`.

## 1. Cargar contexto normativo

Lee `.agents/rules/ulsa-mopi-ims.md` para verificar artículos, pesos, plazos y criterios vigentes (`ULSAMoPI2025` V05, `NA-25`, `RB-2026`).

## 2. Identificar el tipo de entregable y auditar

Evalúa según corresponda:

1. **Propuesta de Tema (Art. 57 — 4 criterios):**
   - Pertinencia con Línea `4.1.4` / Sublínea `4.3` (o `5.2`), originalidad, coherencia científica y factibilidad de recursos.
   - Confirmar requisito de equipo (**3 a 4 estudiantes**, Art. 33) y *Carta Aval* si hay empresa/institución externa (Art. 35).
2. **Protocolo de Investigación (Art. 58 — 11 criterios + Art. 63):**
   - Revisar formato APA 7, planteamiento, antecedentes certificados, justificación (4 ejes), variables, coherencia objetivo–problema–metodología, materiales y métodos, cronograma, presupuesto (costos directos/indirectos), y requerimientos de laboratorios/equipos ULSA.
3. **Informe Preliminar / Final (Art. 59 V05 — 14 criterios `a–n`):**
   - Contrastar explícitamente estructura de **Proyecto de Investigación** (incluye *Antecedentes*, *Marco de Referencia*, *Descripción del Proyecto*, *Resultados y Discusión*).
   - Verificar **criterio (e) y (f)** cruzando cifras del documento contra CSV, scripts y código real (usar `adsm-verificacion` si hay tablas/métricas).
   - Comprobar referencias verificables con DOI/URL (`l`), formato APA 7 (`m`: Calibri 11 pt, doble espacio, márgenes 2.54 cm, sangría 1.27 cm) y anexos completos (`n`: planos, esquemáticos, pruebas de software/hardware, cartas aval).
4. **Defensa Oral (Arts. 45 y 60):**
   - Comprobar límites estrictos: **≤ 26 diapositivas** (excl. portada y cierre), exposición de **40 min**, videos/simulaciones **≤ 2 min 30 s** y cobertura de los 16 criterios (medios, exposición y preparación para preguntas).
5. **Entrega a Biblioteca (`RB-2026` Arts. 62–65):**
   - Verificar presencia/espacio para *Constancia de Registro MoPI*, código CINE `07_002_...`, versión digital e impresa empastada y cumplimiento APA 7.

## 3. Formato de salida requerido

Entrega siempre:
1. **Tabla de cumplimiento** con columnas: `Criterio (Art. / inciso)` | `Estado (Cumple / Parcial / Falta)` | `Evidencia exacta (archivo:línea o sección)` | `Observación`.
2. **Lista priorizada de brechas bloqueantes** (especialmente integridad científica, contradicciones numéricas o falta de requisitos reglamentarios).
3. **Aviso de documentos internos faltantes** (`GMCE-24`, instructivo numérico CICG Art. 61, *Instructivo de Empastado* de Biblioteca) si el usuario aún no los ha aportado.
