---
trigger: glob
globs: "*.ino, *.cpp, *.h"
---

# Regla: Firmware ESP32 y Código Embebido (`ADSM`)

## 1. Plataforma y dependencias objetivo

- **MCU:** `ESP32-WROOM-32D` (DevKit V1, 30 pines).
- **Framework obligatorio:** **ESP32 Arduino Core v3.x** (requerido por `ledcAttach(PIN_PWM, PWM_FREQ, PWM_RES)` en `codigo_final.ino`; **no compila en Core v2.x**).
- **Librerías principales:** `WiFiManager`, `PubSubClient`, `ArduinoJson`, `Preferences` (NVS) y `Wire` (I2C).

## 2. Pinout real verificado (hardware montado y `codigo_final.ino`)

| Subsistema | Señal / Componente | GPIO ESP32 | Notas |
| :--- | :--- | :---: | :--- |
| Actuación (`TB6612FNG` A+B en paralelo) | `AIN1` / `AIN2` | `25` / `26` | Dirección |
| Actuación (`TB6612FNG`) | `PWM` / `STBY` | `27` / `14` | Frenado activo `40 ms` |
| Encoder Hall cuadratura | Canal A / B | `34` / `35` | Solo entrada; pull-ups externos `10 kΩ` |
| Bus I2C compartido | `SDA` / `SCL` | `21` / `22` | `MPU-6050` (`0x68`), `AS5600` (`0x36`) |
| Fines de carrera / contacto | Talón / Punta | `32` / `33` | Microswitches NO, pull-up interno |

- **Advertencia:** No copiar el pinout invertido de los sketches históricos de prueba unitaria (`prueba_motor.ino`, `prueba_velocidad_motor.ino`: `PWM=25, IN1=26, IN2=27`).

## 3. Reglas de mantenimiento y sincronización

1. **Firmware canónico único:** `03_Sistema_Computacional/Firmware/codigo_final/codigo_final.ino` es la fuente de verdad operativa. Evitar divergir con las copias en `02_Sistema_Electronico/06_Control/Codigo/` y alinear explícitamente `04_Sistema_Control/Algoritmos/{ClasificadorTerreno,ControladorPosicion}.{h,cpp}` si se modulariza.
2. **Contrato MQTT / Node-RED:** Cualquier cambio en tópicos (`estado`, `comando`, `terreno`, `telemetria`, `ciclo`, `paso`, `log`), claves JSON (`angulo`, `setpoint`, `contactoTalon`, etc.) o comandos (`difuso`, `cal:<ang>`, `sim:<deg>`, `serie:...`, `paso`, `caminar`) debe sincronizarse con `@03_Sistema_Computacional/Configuracion/mapa_topicos_mqtt.md` y `@03_Sistema_Computacional/Interfaz/flujo_nodered_tobillo.json`.
3. **Fidelidad documental de sensores y control:** Nunca documentar en comentarios o reportes capacidades no implementadas en código. Indicar con transparencia:
   - El estado real de `AS5600` (actualmente lee magnitud magnética `REG_MAGNITUDE_H`, no `REG_RAW_ANGLE_H` de 12 bits).
   - El estado real de `MPU-6050` (actualmente usa `atan2(az, ax)` estático sin fusionar giroscopio).
   - Los parámetros reales del lazo cerrado (`50 Hz` / `20 ms`, `kpControl`, `pwmMin`, `PWM_MAX`, `ZONA_MUERTA_CFG`, `PWM_KICK`).
