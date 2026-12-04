**04/12/2026:** FW300 AXREV2 experimental, ver [REVISION_AXREV2.md](REVISION_AXREV2.md). Requiere APK R0.9.2.3 para AXPAIR; no altera DASH ni AXES de 20/50.

# V3.0 MultiRate — revisión 1 (AXREV1)

03/12/2026: se integra el candidato corregido por Astra sobre FW300 en feat/firmware-v300-multirate, sin cambiar main ni FW231. Ver [REVISION_V300.md](REVISION_V300.md). Los sketches coinciden exactamente con el candidato auditado y las diez pruebas de intercalado se reejecutaron con éxito en host. FW300 informa 300, AXREV informa 1, LCD VERSION 3.0. APK DASH y RUNNER pendientes de compatibilidad; no flashear para jugar hasta comprobarlas. Pruebas físicas pendientes.

---

# V3.0 MultiRate experimental — FW300

Rama feat/firmware-v300-multirate, basada en FW231. [Revisión 3.0, contrato AXCAP/AXRATE/AXFILTER/AXREF/AXSTREAM y relevo Unity](REVISION_V300.md). AXES 20/50/100 Hz; IIR causal experimental y referencia 20 Hz opcional. UP, LIFT, NVS, calibración, BMD y ODR conservados. LCD VERSION 3.0. DASH requiere actualización de compatibilidad de versión; Runner aún pendiente de integrar. No se promueve main. Validación física pendiente.

---

# V2.3.1 experimental — BMD 1.1 / GFA

Rama feat/diagnostics-v231. [Contrato de bloques, PSRAM, GFA, instalación y verificación](REVISION_V231.md). No cambia detección ni calibración. Firmware común para DASH y futuros juegos; locomoción validada pendiente. Main permanece V2.2.9.

---

# V2.3.0 experimental — RCA

Rama `feat/diagnostics-v230`, 26/11/2026. V2.2.9 sigue estable en main. Nuevo firmware: [protocolo y revisión](REVISION_V230_DIAGNOSTICO.md), perfiles RAM 0/1/2/4/8 combinables, trace de 1024 muestras; Unity aún sin interfaz de control. CI y ensayo físico pendientes al publicar. No se cambia el detector de Unity ni las físicas. Mantener evidencia y distinguir pruebas host de hardware.

---

# BIOFIT GAME — Firmware V2.2.9 / relevo técnico

26/11/2026. V2.2.9 es la versión de referencia aprobada por el usuario para main. Código original: `274625f605ea92189abfb16275012f34ee14371f`; V2.2.5 obsoleta para uso activo, conservada en historial. Ver [consolidación y validación](CONSOLIDACION_V229.md), [revisión técnica](REVISION_V229_CICLO.md) y [README](../README.md).

Dos trackers Waveshare ESP32-S3-LCD-1.47B / QMI8658. BLE BILATERAL LEGACY, UP tipo 3, control corporal primario en BIOFIT DASH V6.5; LIFT_ONSET tipo 4 es experimental y separado. No cambiar detector, parámetros ni NVS sin diagnóstico y autorización. Verificar los valores efectivos de ambos trackers y no asumir que defaults equivalen a configuración instalada.

CI del código V2.2.9: 3/3 (run 44444687178). No prueba física independiente. Pendiente prioritario: pérdida progresiva de saltos y recuperación tras reposo; verificar contadores UP/AR y exportar CSV antes de modificar código. Hipótesis abiertas: rearme, gravedad, BLE/reloj/emparejamiento, condición de apoyo y otras causas. No atribuir causa a AutoRest solo por correlación.

RCA: registrar decisiones, pruebas, errores, versiones, cambios y límites de validación en GitHub durante el trabajo. Conservar los recursos y configuraciones existentes. La siguiente intervención la define el usuario.


## 27/11/2026 — BMD físico, GFA y locomoción universal
Ver [registro RCA y hoja de ruta](RCA_20261127_BMD_GFA_LOCOMOCION.md): perfiles remotos y adquisición/exportación verificados por usuario, transferencia lenta, ensayos CSV pendientes, próxima revisión BMD/GFA y futuro motor común STEP/WALK/RUN/JUMP. Solo documentación, sin cambio de código ni promoción.
