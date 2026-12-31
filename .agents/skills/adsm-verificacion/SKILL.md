---
name: adsm-verificacion
description: Runs reproducible local verification checks on ADSM control CSVs, Python/control simulations, Node-RED/NVS JSON files, and PDF integrity using the preinstalled Python scientific stack and poppler-utils. Use when validating quantitative metrics, regenerating figures/PDFs, or checking repo artifacts. Do not use for ULSA regulatory audits or Notion operations.
---

# Verificación Reproducible Local (`ADSM`)

Usa este skill para validar artefactos cuantitativos, JSON y PDFs usando el entorno definido en `.agents/environment.json` (`python3` científico + `poppler-utils`).

## 1. Verificar integridad de todos los PDFs (`01_`–`05_`)

```bash
python3 - <<'PY'
from pathlib import Path
from pypdf import PdfReader

for pdf in sorted(Path(".").rglob("*.pdf")):
    size = pdf.stat().st_size
    try:
        pages = len(PdfReader(str(pdf)).pages)
        print(f"OK   {pages:3d} pp  {size:10d} B  {pdf}")
    except Exception as exc:
        print(f"FAIL  -- pp  {size:10d} B  {pdf}  ({exc})")
PY
```

## 2. Validar archivos JSON (Node-RED y calibración NVS)

```bash
python3 - <<'PY'
import json
from pathlib import Path

for path in [
    "03_Sistema_Computacional/Configuracion/calibracion_angular_nvs.json",
    "03_Sistema_Computacional/Interfaz/flujo_nodered_tobillo.json",
]:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    print(f"JSON OK: {path} (items={len(data)})")
PY
```

## 3. Recalcular métricas desde `resultados_150_corridas.csv`

```bash
python3 - <<'PY'
import pandas as pd

df = pd.read_csv("04_Sistema_Control/Simulaciones/resultados_150_corridas.csv")
print("Columnas:", list(df.columns))
print("Filas:", len(df))
print(df.head(3).to_string(index=False))
for col in ["Estrategia", "Acierto", "Tiempo_Respuesta_ms", "Error_Angular_deg"]:
    if col in df.columns:
        print(f"--- Resumen {col} ---")
print(df.describe(include="all").T[["count", "mean", "std", "min", "max"]])
PY
```

Compara los valores calculados directamente contra `04_Sistema_Control/Evidencias/Reporte_Validacion_Control.md` y el texto extraído de `Reporte_Validacion_Control.pdf` (`pdftotext`) para detectar cualquier deriva.

## 4. Verificación analítica de planta y clasificadores

Usa `numpy`, `scipy`, `control` y `skfuzzy` (import de `scikit-fuzzy`) para:
- Verificar `step_info` de cualquier función de transferencia (ej. `G(s) = 4.145 / (s(0.1s+1))` con `Kp=4.0` vs `G(s) = 15.0 / (s(0.1s+1))`).
- Simular la planta discreta a `50 Hz` con zona muerta, saturación PWM y perturbaciones compartidas antes de generar nuevas figuras (`matplotlib`) o reportes PDF (`reportlab`).
