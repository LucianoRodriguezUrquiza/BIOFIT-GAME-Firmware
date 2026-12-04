**04/12/2026 — AXREV2 experimental:** [REVISION_AXREV2.md](REVISION_AXREV2.md) añade AXPAIR opt-in a 100 Hz. AXREV1 permanece en historial; detector y protocolo base intactos.

# BIOFIT GAME — Firmware 3.0 (FW300) MultiRate

## Actualización 03/12/2026 — FW300 AXREV1 (auditoría independiente Astra)

Se integra el candidato exacto de la auditoría `BIOFIT_GAME_FW300_AUDITORIA_Y_OPTIMIZACION.zip`, basado en 27900470546c6b1085c840c23e7401b22e212b96. Los hashes Git de los .ino coinciden con el candidato entregado: izquierdo 20edf713d32593f4fa244e327993701122adbea9, derecho 0fdadbb964959bf1c1c536416355def588a303c0. Cuatro headers sin modificaciones; mismo código excepto TRACKER_ID. LCD **VERSION 3.0**, versión BLE 300. Se conserva FW231 y el FW300 original en historial.

### Correcciones
- Se etiqueta el origen de EVENT antes de leer IMU, se comprueba época al transmitir; descarta eventos offline/anteriores. Una notificación admitida por el stack todavía puede llegar después de cambiar enlace: Unity debe invalidar callbacks anteriores.
- Se marca generación de cada instantánea anatómica; se rechazan datos anteriores, duplicados, obsoletos o procedentes de CAL sin cálculo XYZ nuevo. AXES20 y AXREF requieren CCCD. AXES alta tasa calcula edad bajo lock tras seleccionar mailbox.
- Al cambiar enlace se apaga RAW además de AXES/AXREF, se recuperan anuncios, se evita texto CONFIG truncado y se cuentan comandos rechazados. Se asocia descarga D,B y respuesta CONFIG a época. No se promete atomicidad de una orden ya en ejecución al desconectar.
- Se recupera planificador tras pausas prolongadas; se verifica creación de tarea IMU; se posponen notificaciones secundarias ante EVENT pendiente. No es garantía de prioridad en el aire.
- `AXREV` devuelve `AXREV,300,1`. `AXERR` devuelve `XE,cccc,eeee` (hex U16 modular desde arranque: comandos rechazados, eventos de época inválida/offline).
- Se mantienen los coeficientes elípticos, ODR nominal, escala, calibración, NVS, BMD, UP/LIFT y formatos EVENT/STATUS/RAW. Sólo se añade metadato interno de época a pushEvent y marca de frescura a processSample. Verificar por código y pruebas.

### Evidencia y límites
Astra reportó compilación de ambos sketches para ESP32-S3 con configuración 16 MB/OPI y equivalencia de 33.510 muestras sintéticas por perfil: BMD7 160 UP/160 LIFT y BMD15 160 UP/0 LIFT, con huellas iguales a FW231. Reejecutamos localmente sus diez intercalados con GATT/reloj simulados, todos correctos; se añade la regresión al CI del repositorio. No se afirma validación radio, consumo ni precisión biomecánica física. Para uso real comprobar ambos AXREV,300,1, tasa medida y frescura; adaptar APK antes de juego. DASH BMD15/AXES OFF, Runner BMD7/20 Hz inicialmente, 50/100 y antialias/AXREF como experimentos. No cambiar detector ni rangos del chip hasta tener trazas físicas. Ver [PROTOCOLO de la revisión](REVISION_V300.md). 

Las secciones siguientes describen el contrato base FW300; la revisión anterior prevalece en los puntos corregidos.

---


**Estado:** candidato experimental basado exactamente en FW231 (58372c5927c75792395a68606ff9f40fd061fc5b). Los dos sketches son completos; sólo difieren en TRACKER_ID. No se modifica main ni se fusiona la rama experimental. No se ha cargado en dispositivos. La validación física sigue pendiente.

## Decisión técnica y alcance

Investigación Astra R0.9.2 del 03/12/2026: conservar UP y LIFT_ONSET, medir fases de gesto, estudiar 20/50/100 Hz y antialiasing causal antes de decimar. Mantener KH original como control a 20 Hz. El firmware no genera JUMP/SLIDE/LEFT/RIGHT/WALK/RUN: esos comandos requieren ambos tobillos y se resuelven en la futura actualización de Unity. No se modificaron ODR nominal 224,2 Hz, escala IMU, vertical, calibración, NVS, perfiles BMD, detector UP, LIFT, rearme, ni paquetes EVENT/STATUS/RAW y páginas diagnósticas existentes. El código de processSample conserva exactamente FW231 aparte de las dos llamadas observacionales a publishFastAxes. El LCD muestra VERSION 3.0 y AX configurado/activado; no es un medidor de tasa recibida.

## Negociación CONFIG (UTF-8, respuestas <=20 bytes)

| Escritura | Respuesta | Semántica |
|---|---|---|
| AXCAP | AXCAP,300,20,50,100 | Capacidad de esta revisión |
| AXSTREAM,0 | OK,AXSTREAM,0 | Detiene AXES y referencia; invalida mailbox y época de stream |
| AXRATE,20 / AXRATE,50 / AXRATE,100 | OK,AXRATE,n | Selección sólo con AXSTREAM desactivado |
| AXRATE | AXRATE,n | Consulta de frecuencia configurada |
| AXFILTER,0 / AXFILTER,1 | OK,AXFILTER,n | Sólo con stream parado. 1=IIR antialias experimental a 50/100 Hz; 0=instantánea sin ese IIR |
| AXFILTER | AXFILTER,n | Consulta (en 20 Hz siempre se usa rama legacy) |
| AXREF,0 / AXREF,1 | OK,AXREF,n | Sólo con stream parado; 1 requiere 50/100 Hz |
| AXREF | AXREF,n | Consulta referencia opcional |
| AXSTREAM,1 | OK,AXSTREAM,1 | Habilita stream a tasa seleccionada |
| AXSTREAM | AXSTREAM,n | Consulta |
| valor inválido | ERR,AX,VALUE | No cambia estado |
| intentar cambiar configuración con stream activo | ERR,AX,STOP | No cambia estado |
| AXREF,1 a 20 Hz | ERR,AXREF,RATE | No cambia estado |

Cada nueva conexión y desconexión restaura AXES OFF, tasa 20, filtro ON, referencia OFF; configuración volátil (no NVS). La cola CONFIG etiqueta la conexión; el control AX no acepta escrituras de una época antigua. Los comandos idempotentes no reinician la época del stream salvo transición efectiva. Las respuestas confirman configuración, no entrega de muestras. Puede existir una notificación BLE en vuelo al detener/desconectar: Unity debe cerrar gate, descartar callbacks anteriores y reiniciar alineador/contadores/historial al iniciar la nueva época, y verificar ambos ACK antes de habilitar juego.

### UUID y formatos

Servicio y UUID anteriores conservados. AXES ...0006 se mantiene con 20 bytes, little endian: [0] versión paquete=2, [1] ID, [2:4] seq u16, [4:8] reloj muestra ms u32, [8:20] 6 i16 (Ax,Ay,Az en mg; Gx,Gy,Gz en décimas de grados/s). El timestamp es de la muestra de entrada, no tiempo corregido por retardo de grupo. A 20 Hz se conserva la selección periódica de instantánea original. A 50/100 Hz se selecciona a partir del reloj de adquisición: primera muestra disponible en/tras cada plazo, no se sintetiza ninguna. El mailbox conserva la última muestra pendiente; ante congestión se descarta la anterior; no se envía dato >30 ms ni sin ejes calibrados. La secuencia puede saltar cuando se pierde un plazo o una muestra pendiente. Reinicia al activar un stream nuevo de alta tasa. A 20 Hz secuencia legacy. No deducir tasa efectiva sólo de la secuencia: contar timestamps distintos recibidos por pie y duración.

AXREF UUID completo f9710000-6d68-4b7d-a742-6fae7b5f0008, NOTIFY/READ, misma estructura de 20 bytes, secuencia independiente. Sólo al activar explícitamente AXREF,1 con alta tasa; suscribirse a CCCD si se usa. Referencia legacy 20 Hz sin IIR adicional, simultánea y aproximada, no bit-idéntica a la ejecución histórica por planificación y BLE. No unir ambas secuencias ni alimentar dos veces un motor.

TRANSPORT ...0007 añade página v4 sólo durante alta tasa, 20 B:
- offset 0 u8 = 4, 1 u8 tracker, 2 u8 tasa, 3 u8 flags (bit0 stream, bit1 IIR, bit2 referencia)
- 4 u32 millis de publicación de telemetría
- 8 u16 plazos seleccionados (incluye plazos omitidos por gaps)
- 10 u16 muestras tomadas para intento de notificación (no confirmación Android)
- 12 u16 descartes de plazos/mailbox/edad
- 14 u16 edad máxima en ms al preparar paquete
- 16 u16 tasa IMU observada
- 18 u16 muestras IMU con proximidad al rango de escala en canales del chip (>=7,95g o >=510 grados/s; indicador, no certifica saturación).
Contadores modulo 65536, reiniciados al cambiar configuración/stream/época. Las páginas anteriores conservan significado y la página 3 del diagnóstico informa FW300. EVENT tipo 3 UP y tipo 4 LIFT conservados. BMD7 permite LIFT; BMD15 aísla su transmisión. No confundir EVENT con AXES.

## DSP experimental

BiofitAxesRate.h idéntico en ambos sketches. IIR causal elíptico de orden 3 (dos secciones, estado por canal, inicialización DC), fs nominal 224,2 Hz. 50 Hz: paso 0–12 Hz, rizado 1 dB, rechazo objetivo >=35 dB desde 25 Hz. 100 Hz: paso 0–25 Hz, rechazo objetivo >=35 dB desde 50 Hz. Diseñados en frecuencia nominal; jitter del reloj de adquisición y selección no uniforme limitan la interpretación ideal. Se ensayan filtrado ON/OFF independientemente de la tasa. Retardo de grupo variable: teórico a 10 Hz ~50 ms (50 Hz) y ~12 ms (100 Hz); no es una mejora garantizada de latencia. No aplicar a UP/LIFT ni usar interpolación futura. Reiniciar estados tras cambio de época, pérdida de calibración, gap de adquisición >20 ms y reanclaje de reposo. Validar contra trazas reales, incluidos picos, amplitud, fase y rango. El filtro añade coste; medir en hardware. No cambiar rangos ni ODR sin evidencia.

## Relevo para Unity RUNNER

1. En ambos tobillos: validar FW300 y capacidades, suscribir AXES/TRANSPORT/EVENT y opcional AXREF, cerrar gate; confirmar BMD7; AXSTREAM,0; AXRATE,n; AXFILTER,1 (o 0 según experimento); AXREF,0/1; AXSTREAM,1. Si una placa no confirma, no habilitar control bilateral ni mostrar tasa confirmada. Al cambiar tasa durante sesión, parar registro/juego, nueva época, resetear todos los núcleos, medir tasa real.
2. Integrar KH original + S_guard, L_paso, AX_dir y LIFT_C como cinco motores independientes. Primera prueba a 20 Hz; KH original activo. A alta tasa, KH/C86 de referencia conservan ventana/grilla 20 Hz a través de AXREF o derivación causal identificada, no la misma cantidad de ticks a 100 Hz. Las variantes de alta tasa definen ventanas en tiempo y requieren replay con datos físicos nuevos. Conservar gate, primera conexión manual, reconexión condicionada, persistencia 2,5 s, retorno físico, dos velocidades y un único controlador activo.
3. LIFT_ONSET tipado y separado de UP, sin cambiar el contexto C86 original. Registrar clocks sensor, callback, CORE, propuesta, aceptación nativa y primer frame visible. Registrar config de ambos trackers, número de stream, muestras únicas, pérdidas y edad. No afirmar que se adelantó salto sin referencia física (video sincronizado/contacto).
4. Prueba con FW300 + Unity R0.9.2: 20 Hz primero, luego 50 y 100 en orden contrabalanceado con mismas tareas; AXREF sólo cuando se necesita comparación simultánea. Para C86 congelado usar 20 Hz. Para diagnóstico de 224 Hz usar D,T o D,S/descarga existentes de FW231 con juego pausado/stream OFF; no descargar durante partida. Registrar cambios de orientación y estado de calibración; no sobreescribir trazas pendientes.

## DASH

La APK V6.7/6.7.x existente comprueba FW230/231 explícitamente. FW300 informa 300: requiere actualización de compatibilidad antes de usarla; no se ha modificado DASH. Mantener BMD15, UP, detector BILATERAL LEGACY, cooldown y físicas. Después del parche DASH debe pedir AXSTREAM,0 y verificar BMD15 en ambos. Revisar comprobaciones de versión del protocolo diagnóstico/trace. No prometer igualdad de latencia hasta ensayo físico.

## Carga y pruebas

Arduino IDE: ESP32 core 3.3.5, GFX Library for Arduino 1.6.9, ESP32S3 Dev Module, 240 MHz, 16 MB QIO 80 MHz, OPI PSRAM, partición 16M (3 MB APP/9.9 MB FATFS), USB CDC On Boot enabled, USB Hardware CDC/JTAG, Erase All Flash Disabled, 921600. Abrir carpeta de sketch correspondiente (con TODOS sus headers), comprobar ID, compilar, cargar cada placa, reiniciar, verificar pantalla y protocolo. Si hay problemas, volver a FW231 de la rama de respaldo sin borrar NVS; comprobar calibración individual y ejes tras cada carga. No flashear a ciegas si la compilación falla.

CI conserva pruebas host anteriores, agrega identidad del detector FW231, simetría, prueba de respuesta DSP/planificador, compilación real para ambos sketches. Pruebas físicas: reposo, marcha, lateral y retorno, estocadas, salto, transiciones, gate, desconexión/reconexión; registrar tasa efectiva, P95/P99 de edad, jitter, huecos, eventos, consumo y FPS. La tasa de notificación no está garantizada por el ancho de banda teórico. No se certifica rendimiento biomecánico ni radio a 100 Hz antes de nuevos ensayos.

Referencias: entregables Astra BIOFIT_RUNNER_R092_Informe.md, RELEVO_IMPLEMENTACION_R092.md; código FW231 fijado arriba. El informe y CSV privados no se publican.
