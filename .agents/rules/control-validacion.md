---
trigger: glob
globs: "*.m, *.csv, *.py"
---

# Regla: Simulaciones, Control y Validación Estadística (`ADSM`)

## 1. Reproducibilidad (ULSA MoPI Art. 59e)

- Fijar semilla aleatoria explícita (`rng(seed)` en MATLAB/Octave o `np.random.default_rng(seed)` en Python) en toda simulación o campaña Monte Carlo.
- Registrar versiones exactas de software y paquetes utilizados (`python`, `numpy`, `scipy`, `control`, `skfuzzy`, o versión MATLAB/Simulink) en encabezados de scripts y reportes.
- Ningún resultado publicado en `.md`/`.pdf` debe introducirse manualmente sin un script reproducible que lo regenere a partir de un `.csv` versionado.

## 2. Comparación justa de clasificadores de terreno

- Evaluar **Histéresis** (implementada **con estado/memoria real** de la clase previa) y **Lógica Difusa** (con las mismas funciones de pertenencia y umbrales que el firmware) bajo **exactamente las mismas secuencias de terreno, ruido, rampas e impulsos**.
- **Prohibido** inyectar perturbaciones, fallos o retardos exclusivos a una sola estrategia.
- Mantener coherencia entre el modelo linealizado, el diagrama `.slx` de Simulink, las clases C++ y el lazo digital real a `50 Hz` en `codigo_final.ino` (documentando explícitamente diferencias de planta, zona muerta, fricción, saturación y frenado activo).

## 3. Métricas honestas y consistencia documental (Art. 59f)

- En corridas mal clasificadas, calcular el **error angular respecto al ángulo objetivo real del terreno**, nunca respecto a la clase errónea emitida.
- Reportar siempre: matriz de confusión completa, tasa de acierto con intervalo de confianza (p. ej. Wilson), latencia y RMSE/error máximo, pruebas estadísticas apropiadas (p. ej. McNemar, Mann-Whitney U o Wilcoxon pareado) y **conteo de conmutaciones (chattering)**.
- Regenerar tablas, figuras y reportes `.md`/`.pdf` desde una **única fuente de verdad `.csv`** para evitar discrepancias entre archivos.
