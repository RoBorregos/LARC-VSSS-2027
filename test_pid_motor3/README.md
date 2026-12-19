# test_pid_motor: el PID de velocidad con motores reales (ESP32-S3, 3 ruedas)

Firmware y scripts para probar las ruedas del robot VSS fuera del firmware del partido.
Sirve para dos cosas:

1. **Una rueda** (`escalon`, `zona`, `pid`, `vueltas`): medir el motor y sintonizar el PID.
   Es lo mismo que antes, ahora en la ESP32-S3.
2. **Las tres ruedas** (`rueda`, `omni`, `secuencia`): mover el robot con la cinemática de
   `robot.py` y ver si de verdad va a donde se le pide.

El PID, el encoder y el PWM hacen lo mismo que `robots_firmware/robot_camion`, con los
mismos errores. Cada corrección es opcional y se prende con un comando. En vez de
WiFi/UDP, recibe comandos de texto por el puerto serial y manda un renglón CSV en cada
ciclo de control.

Antes de empezar, lee [REPORTE_FIRMWARE.md](REPORTE_FIRMWARE.md) y la sección
[Discrepancias](#13-discrepancias-que-siguen-abiertas). La cinemática está explicada en
[CINEMATICA.md](CINEMATICA.md).

## 1. Estructura

```
test_pid_motor/
├── platformio.ini            esp32s3 (la placa), esp32 (ESP32 clásico, banco), mega (Arduino Mega 2560),
│                             native (pruebas en la compu), sim (simulador)
├── compat_avr/               cabeceras <cstdint>, <cmath>... solo para la Mega (avr-gcc no las trae)
├── src/                      el firmware de la placa. Los marcados con * también se
│   │                         compilan en la compu para el simulador (sin cambiarles nada)
│   ├── config.h *            TODOS los datos que no sabemos seguro (// TODO: CONFIRMAR)
│   ├── main.cpp              crea 3 ruedas y arranca los núcleos; nada de hardware
│   ├── nucleos.h/.cpp        tarea de control (núcleo 1) y tarea serial (núcleo 0)
│   ├── nucleos_avr.cpp       lo mismo en la Mega: un solo bucle, tick de 5 ms con micros()
│   ├── planificador.h/.cpp * qué toca en cada tick de 5 ms (encoder, comandos, control)
│   ├── pruebas.h/.cpp *      qué hace cada prueba en cada ciclo, seguridad global
│   ├── comandos.h/.cpp *     interpreta los comandos de texto
│   ├── telemetria.h/.cpp     la cola de salida hacia el núcleo 0
│   ├── telemetria_avr.cpp    la salida en la Mega: buffer circular de 256 B + 3 renglones, sin FreeRTOS
│   ├── registro.h *          formato compacto del registro de la EEPROM (enteros escalados) y cuánto cabe
│   ├── autonomo.h/.cpp *     modo autónomo: arma, registra, `volcar`, la espera de 5 s (sobre un almacén abstracto)
│   ├── autonomo_placa.h      la interfaz de cada placa (`autorun::begin/poll`)
│   ├── autonomo_avr.cpp      Mega: la EEPROM real, el LED y la detección de computadora (reset externo)
│   ├── autonomo_esp.cpp      ESP32: el archivo en LittleFS, el LED y la detección de computadora (bytes / USB abierto)
│   ├── imu_avr.h/.cpp        el comando `imu` (MPU-6050 por I2C)
│   ├── telemetria_formato.cpp *  renglones CSV y mensajes '#' (el texto exacto)
│   ├── hw_encoder.h/.cpp     PCNT de la S3 (x1/x2/x4)
│   ├── hw_encoder_avr.h/.cpp interrupciones externas de la Mega (x1/x2/x2d)
│   ├── hw_puente.h/.cpp      TB6612: IN1, IN2, PWM (LEDC; analogWrite en la Mega) y STBY
│   └── bateria_adc.h/.cpp    lectura del ADC (si un día la placa trae divisor)
├── lib/control/src/control/  lo que NO toca hardware: compila en la placa Y en la compu
│   ├── pid.h/.cpp            el PID (= PID.cpp) + fixclamp, fixreset, fixunadir
│   ├── encoder.h/.cpp        pulsos → RPS, signo, filtro (= Encoder.hpp)
│   ├── cuadratura.h          qué suma un flanco del canal A según el modo (lo usa la ISR de la Mega)
│   ├── motor_driver.h/.cpp   tabla de verdad del TB6612, freno/libre, inversión
│   ├── rueda.h/.cpp          Encoder + MotorDriver + PID + seguridad de una rueda
│   ├── cinematica.h/.cpp     robot.py (inversa, saturación) + cinemática directa
│   ├── bateria.h/.cpp        voltaje y factor de compensación
│   └── seguridad.h/.cpp      rueda trabada, encoder al revés, watchdog
├── lib/sim/src/sim/          la placa SIMULADA (solo en la compu)
│   ├── motor.h/.cpp          motor N20 + TB6612: voltaje, zona muerta, fricción, inercia
│   ├── placa_simulada.h/.cpp encoders y puentes falsos + el planificador de verdad
│   ├── telemetria_sim.cpp    la cola de salida, sin FreeRTOS
│   └── main_sim.cpp          el programa "sim": el firmware por stdin/stdout
├── test/                     pruebas en la compu (pio test -e native)
│   ├── test_pid/  test_cinematica/  test_medicion/  test_rueda/  test_mega/  test_autonomo/
│   └── test_firmware/        el firmware COMPLETO contra la placa simulada
├── tools/
│   ├── prueba_pid.py         pruebas de UNA rueda desde la compu (--sim: sin placa)
│   ├── prueba_omni.py        pruebas de TRES ruedas desde la compu (--sim: sin placa)
│   ├── placa_simulada.py     lo que usa --sim: compila y maneja el programa "sim"
│   ├── analisis.py           ajuste del modelo, sintonía, métricas, gráficas
│   ├── verificar_cinematica.py   firmware contra robot.py (en la compu o en la placa)
│   ├── cine_cli.cpp          la cinemática del firmware como programa de compu
│   ├── generar_ejemplo.py    CSV de ejemplo de una rueda con tu simulador
│   ├── referencia/robot.py   copia exacta de robot.py (contra eso se compara)
│   └── ejemplos/             CSV y gráficas de ejemplo
└── datos/                    tus pruebas (se crea solo); las de --sim van a datos/sim/
```

### Arquitectura

```
                 ┌──────────────── NÚCLEO 0 ───────────────┐
  USB nativo ────┤ tarea serial (prioridad 5)              │
   921600 baud   │  · junta caracteres hasta '\n'          │
                 │  · manda cada línea a la COLA DE ENTRADA ├──┐
                 │  · saca de la COLA DE SALIDA, formatea   │  │
                 │    y escribe en Serial                   │  │
                 └──────────────────────▲───────────────────┘  │
                                        │ Output (texto o fila) │ Línea de comando
                 ┌──────────────── NÚCLEO 1 ───────────────┐   │
 esp_timer 5 ms ─► tarea de control (prioridad 10)         ◄───┘
  (xTaskNotify)  │  cada 5 ms: despierta                    │
                 │  cada 10 ms: lee los 3 encoders (dt real)│
                 │  entre ciclos: procesa comandos           │
                 │  cada 10 o 25 ms: TestRunner → 3 × Wheel  │
                 │     Wheel = Encoder + PID + MotorDriver   │
                 │             + trabado + signo + reversa   │
                 │  manda una fila a la COLA DE SALIDA       │
                 └──────┬───────────────┬────────────────────┘
                        │               │
                   hw_encoder       hw_puente
                   (3 × PCNT)    (3 × LEDC + IN1/IN2, STBY)
```

**Cómo se comparten los datos entre núcleos (sin mutex).** Todo el estado (ruedas,
PID, ajustes, batería) tiene un solo dueño: la tarea de control. La tarea serial nunca
lo toca. Las dos solo se pasan mensajes por dos colas de FreeRTOS:

- **Entrada** (núcleo 0 → 1): líneas de comando de 96 caracteres, 16 lugares.
  El núcleo 1 las procesa *entre* ciclos de control, así que un comando nunca cambia
  una ganancia a la mitad de un cálculo.
- **Salida** (núcleo 1 → 0): un `Output` por renglón (texto ya armado, o una fila con
  los números). El núcleo 1 nunca espera a la cola: si está llena, tira el renglón y
  cuenta cuántos tiró (`# AVISO se perdieron N renglones`). Formatear con `printf` y
  escribir al UART se hace en el núcleo 0, así que no le roban tiempo al control.

Una cola de FreeRTOS copia el mensaje completo y ya trae su propio candado, por eso
no hace falta un mutex. Un mutex sí haría falta si las dos tareas leyeran y
escribieran las mismas variables. Aquí eso no pasa.

**dt.** El `esp_timer` despierta a la tarea cada 5 ms, pero el `dt` que usan el encoder
y el PID se mide con `esp_timer_get_time()` (microsegundos). Si un ciclo llega tarde,
la velocidad y la integral siguen saliendo bien.

## 2. Qué hay que confirmar antes

Todo está en `src/config.h`, marcado con `// TODO: CONFIRMAR`:

| Dato | Valor que puse | De dónde salió |
|---|---|---|
| Placa | ESP32-S3 (`esp32-s3-devkitc-1`, 4 MB) | La placa nueva (ESP32-S3 SuperMini, USB nativo). Antes decía C6. |
| Variante del módulo | sin PSRAM octal | Con PSRAM octal, GPIO33–37 no se pueden usar: se pierden IN1/IN2 de la rueda C (33/34) y el I2C (35/36). |
| Pines de las ruedas | ver [tabla](#5-conexiones-de-la-placa) | Tabla de cableado de la placa nueva; **verificados contra el esquemático** `SCH_Schematic1` (2026-12-03). |
| Qué motor es cuál | motor 1 = izquierda, 2 = atrás, 3 = derecha | Confirmado por el equipo. |
| STBY | GPIO8, compartido por los dos drivers | La tabla de cableado. El firmware lo prende al empezar cada prueba y lo apaga en `alto`. |
| Pulsos por vuelta | 294 (x1) | 7 PPR × 42 de la hoja. **El robot usa 826.** Ver Paso 2. |
| Batería | 7.4 V (LiPo 2S, 800 mAh) | Esquemático. La placa **no** tiene divisor para medirla: usa `bateria <V>`. |
| Sentido de cada motor | ninguno invertido | Hay que verlo con `rueda <i>` (Paso 7). |
| A/B de cada encoder | ninguno invertido | Solo importa en x4. Ver Paso 6. |
| RPM del motor | 530 (hoja) | `robot.py` usa 440. Ver [Discrepancias](#13-discrepancias-que-siguen-abiertas). |

## 3. Instalar

**PlatformIO.** Si `pio` no está en tu terminal, usa la ruta completa
`~/.platformio/penv/bin/pio`. La primera compilación descarga la plataforma y el
core de Arduino (varios cientos de MB).

**Python** (desde `test_pid_motor/tools`):

```bash
python3 -m venv .venv
```

```bash
source .venv/bin/activate
```

```bash
pip install -r requirements.txt
```

Para probar que todo funciona **sin placa**:

```bash
python prueba_omni.py ejemplo
```

Simula la secuencia completa con tu simulador (tres `MotorPlant`, a propósito con
ganancias un poco distintas, como tres N20 reales) y la analiza igual que una prueba de
verdad. Para una rueda: `python prueba_pid.py ejemplo`.

`ejemplo` solo usa tu simulador de Python. Para correr **el firmware de verdad** sin
placa, cualquier prueba acepta `--sim` (ver
[El firmware completo en la compu](#el-firmware-completo-en-la-compu---sim)):

```bash
python prueba_omni.py secuencia --sim
```

## 4. Compilar, subir y correr las pruebas de la compu

Desde `test_pid_motor/`:

```bash
~/.platformio/penv/bin/pio run -e esp32s3
```

```bash
~/.platformio/penv/bin/pio run -e esp32s3 -t upload
```

```bash
~/.platformio/penv/bin/pio device monitor
```

Con el ESP32 clásico del banco (sección 5b) usa `-e esp32` en lugar de `-e esp32s3`. Con la
Arduino Mega (sección 5c), `-e mega`:

```bash
~/.platformio/penv/bin/pio run -e mega -t upload
```

```bash
~/.platformio/penv/bin/pio device monitor -e mega
```

El ESP32 clásico:

```bash
~/.platformio/penv/bin/pio run -e esp32 -t upload
```

Al prender sale `# LISTO test_pid_motor (placa esp32s3, 3 ruedas)` (o `esp32`), un `# CONFIG` y un
`# AJUSTES placa=...`, que dice en qué placa corre. Escribe `ayuda` para ver los comandos. `Ctrl+C` cierra el monitor.

> **El watchdog y el monitor a mano.** Si no llega ningún comando en 2 s durante una
> prueba, todo se apaga. Los scripts mandan `ping` solos; a mano escribe primero
> `watchdog 10000`.

**Pruebas unitarias** (en la compu, sin placa). Prueban el PID con todas sus banderas,
la cinemática contra números sacados de `robot.py`, la saturación, pulsos → RPS, la
tabla del TB6612, la batería y una rueda completa con encoder y puente falsos:

```bash
~/.platformio/penv/bin/pio test -e native
```

Una sola: `pio test -e native -f test_pid` (o `test_cinematica`, `test_medicion`,
`test_rueda`, `test_firmware`).

`test_firmware` es distinta: corre el firmware completo (comandos, pruebas, CSV,
seguridad) contra la placa simulada y revisa lo que contesta, como si alguien escribiera
en el monitor serie. Prueba, entre otras cosas, que cada comando contesta `# OK`, que el
watchdog apaga todo a los ~2 s sin `ping`, que una rueda trabada para las tres, que en
x4 con A/B al revés se detecta y `encinvertir` lo arregla, que la secuencia completa
corre sus 8 pasos y que `vueltas 2` da ~588 pulsos con 294 reales y ~0.71 vueltas con 826.

**Cinemática del firmware contra `robot.py`** (20 casos, en la compu):

```bash
python tools/verificar_cinematica.py
```

Contra la placa (usa el comando `cine`, no mueve nada):

```bash
python tools/verificar_cinematica.py --puerto /dev/cu.usbserial-0001
```

Si cambia `robot.py`, regenera los casos de la prueba unitaria:

```bash
python tools/verificar_cinematica.py --robot-py <ruta>/robot.py --generar-header
```

### El firmware completo en la compu (`--sim`)

El mismo código que va a la placa (`pruebas`, `comandos`, `planificador`, el formato del
CSV y todo `lib/control`) compilado para la compu, con motores simulados en vez de los
pines. Se usa igual que la placa:

```bash
python tools/prueba_pid.py pid --t1 6 --t2 3 --sim
```

```bash
python tools/prueba_omni.py secuencia --sim
```

La primera vez compila (`pio run -e sim`); después solo recompila lo que cambió. Lo que
sale va a `datos/sim/` con `_sim` en el nombre, las gráficas dicen **[PLACA SIMULADA]** y
las tablas dicen "Firmware sim" en vez de "Real". Un escalón simulado guarda su modelo en
`datos/sim/modelo_sim.json`, así **nunca pisa** el `modelo_ultimo.json` del motor de verdad.

Para simular hardware mal armado:

| Opción | Qué simula |
|---|---|
| `--sim-vbat 6.2` | la batería real (la que el firmware no sabe; por defecto 7.4) |
| `--sim-ganancias 1,0.9,1.08` | tres motores un poco distintos |
| `--sim-al-reves 1` | el motor de la rueda 1 montado al revés (se puede repetir) |
| `--sim-ab-al-reves 0` | el encoder de la rueda 0 con A y B cruzados |
| `--sim-ppr-real 826` | que los motores den 826 pulsos por vuelta y no 294 |
| `--sim-trabar 0:800:5000` | la rueda 0 se atora de 800 a 5000 ms después de `# INICIO` |
| `--sim-sin-canal-b` | sin canal B (x4 se rechaza) |

También se puede escribir a mano: `.pio/build/sim/program` lee comandos como el monitor
serie, más `@correr <ms>` (corre hasta `# FIN`, mandando `ping`), `@esperar <ms>` y
`@salir`. Cada respuesta termina en `@listo`.

**Qué sí detecta:** comandos que no contestan o contestan mal, pruebas que no terminan,
columnas del CSV, la seguridad (watchdog, trabado, encoder al revés), la cinemática, la
lógica del PID con todas sus banderas, el análisis de Python de punta a punta.

**Qué no:** los números del motor de verdad (el modelo usa la hoja: 530 RPM a 6 V,
τ = 0.25 s; la zona muerta, la fricción y cuánto tarda en pararse suelto son
supuestos), el ruido real del encoder, la corriente, el enlace serial a 921600 y los
pines de la placa. Eso sigue necesitando la placa.

Dos cosas que el simulador ya enseñó:

- **Un motor al revés no se ve en x1.** El signo sale del PWM, así que el CSV se ve
  perfecto aunque la rueda gire al revés (`test_reversed_motor_invisible_in_x1`). Por eso
  el Paso 7 revisa cada rueda a ojo con `rueda <i>`.
- **En x1, al soltar una rueda que iba hacia atrás, la medida brinca a "+".** Con PWM 0
  el signo es "+" (como el robot), y la rueda sigue girando hacia atrás mientras se
  frena. En `secuencia` se ve como un pico positivo después de cada tramo negativo.
  `--signocero` (`signocero 1`) conserva el último signo y el pico desaparece.

## 5. Conexiones de la placa

Placa ESP32-S3 SuperMini. Las ruedas van en el orden de `robot.py`:

| Rueda | Motor / driver | Lugar (ángulo) | IN1 | IN2 | PWM | Encoder A | Encoder B |
|---|---|---|---|---|---|---|---|
| 0 = A | Motor 1, driver 1 canal A | izquierda (90°) | GPIO12 | GPIO13 | GPIO11 | GPIO2 | GPIO4 |
| 1 = B | Motor 2, driver 1 canal B | atrás (180°) | GPIO17 | GPIO18 | GPIO14 | GPIO5 | GPIO6 |
| 2 = C | Motor 3, driver 2 canal A | derecha (270°) | GPIO33 | GPIO34 | GPIO21 | GPIO7 | GPIO10 |

- Confirmado: motor 1 = izquierda, motor 2 = atrás, motor 3 = derecha.
- STBY de los dos drivers: **GPIO8**. Con un TB6612 (pull-down interno en STBY), mientras
  la ESP32 arranca los motores quedan apagados. Uno de los dos drivers deja su canal B sin usar.
- I2C (MPU-6050, a 3V3): SDA GPIO35, SCL GPIO36. Esta prueba no lo usa.
- Pines libres en el conector JST (3V3, GND, Extra1, Extra2): **GPIO37** y **GPIO38**.
- Alimentación (esquemático): batería LiPo 2S 800 mAh → switch → MC7805 (5 V, a VBUS de la placa) y
  regulador 3V3 "Mini 560" (drivers VCC, encoders, IMU). Los drivers toman VM directo de la batería.
  El driver 2 solo usa el canal A.
- **USB nativo:** la SuperMini no tiene puente CP2102; `platformio.ini` define
  `-DARDUINO_USB_MODE=1` y `-DARDUINO_USB_CDC_ON_BOOT=1` para que `Serial` sea USB-CDC.
  El puerto aparece como `usbmodem`; para cargar firmware puede hacer falta entrar en modo
  bootloader (mantener BOOT y pulsar RESET).
- GPIO33–37 no existen si el módulo tiene PSRAM octal; confirma el módulo y que todos los
  pines estén sacados en el header.
- Los dos canales de cada encoder están cableados: **x4 es posible** sin soldar nada.

## 5b. Cableado en banco con un ESP32 clásico

Para probar sin la SuperMini hay un ambiente `esp32` (placa `esp32dev`, misma plataforma
pioarduino, 921600 baudios, **sin** los flags de USB-CDC: `Serial` sale por el puente
CP2102/CH340 de la placa de desarrollo). `src/config.h` elige los pines con la macro
`BOARD_ESP32` (ambiente `esp32`) o `BOARD_ESP32S3` (ambiente `esp32s3`); `native` y `sim`
usan los de la S3. `# AJUSTES placa=esp32` dice cuál es.

| Rueda | Motor | IN1 | IN2 | PWM | Encoder A | Encoder B |
|---|---|---|---|---|---|---|
| 0 = A | Motor 1 (izquierda), driver 1 canal A | GPIO5 (AIN1) | GPIO13 (AIN2) | GPIO4 (PWMA) | GPIO32 (C1) | GPIO33 (C2) |
| 1 = B | Motor 2 (atrás), driver 1 canal B | GPIO16 (BIN1) | GPIO17 (BIN2) | GPIO14 (PWMB) | GPIO34 (C1) | GPIO35 (C2) |
| 2 = C | Motor 3 (derecha), driver 2 canal A | GPIO19 (AIN1) | GPIO15 (AIN2) | GPIO18 (PWMA) | GPIO25 (C1) | GPIO26 (C2) |

(Del documento `conexiones_esp32.pdf`. En el driver 2, PWMB, BIN1 y BIN2 van a GND y BO1/BO2 sin conexión.)

- STBY de **los dos drivers**: **GPIO23**. I2C: SDA **GPIO21**, SCL **GPIO22**. Sin divisor de batería.
  `config.h` comprueba en compilación que ningún GPIO se repita.
- GPIO5 y GPIO15 son pines de arranque (strapping, suben a 1 al resetear): AIN2 del motor 3 está en GPIO15. No pongas
  un pull-down externo en ellos. Es inofensivo porque STBY (GPIO23) tiene pull-down interna del driver.
- **Los pines 34 a 39 no tienen pull-up ni pull-down interna** (y son solo de entrada).
  Aquí son los encoders de la rueda 1 (GPIO34, 35); los de las ruedas 0 y 2
  (GPIO32, 33, 25, 26) sí pueden tener pull-up interna. Con encoders de salida push-pull a 3.3 V
  no hace falta nada; si un encoder fuera de colector abierto, ponle un pull-up externo
  (10 kΩ a 3.3 V).
- GPIO16 y GPIO17 los usa la PSRAM en los módulos WROVER; en un WROOM (`esp32dev`) están libres.
- Lo que usa el firmware funciona igual en el ESP32 clásico: el PCNT nuevo (`driver/pulse_cnt.h`,
  8 unidades; usamos 3, y el filtro de 5 µs cabe en su máximo de ~12.8 µs), el LEDC
  (`ledcAttach`, 20 kHz a 8 bits), `esp_timer` y las dos tareas en los núcleos 0 y 1.
  El ESP32 clásico es de doble núcleo, como la S3.
- Los encoders se alimentan a 3.3 V, nunca a 5 V.

## 5c. Arduino Mega 2560

El ambiente `mega` (`platform = atmelavr`, `board = megaatmega2560`, `-DBOARD_MEGA`) corre el
mismo firmware de prueba en una Arduino Mega. No hereda nada del ambiente de las ESP32:
sin pioarduino, sin particiones, sin USB-CDC. Los pines salen de `src/config.h`.

**Driver 1 (TB6612FNG, motores 1 y 2)** y **driver 2 (TB6612FNG, motor 3)**:

| Rueda | Motor | Driver | IN1 | IN2 | PWM | Encoder A (C1) | Encoder B (C2) |
|---|---|---|---|---|---|---|---|
| 0 = A | Motor 1 (izquierda) | 1, canal A | 22 | 23 | 5 (Timer3) | 2 (INT4) | 30 |
| 1 = B | Motor 2 (atrás) | 1, canal B | 24 | 25 | 6 (Timer4) | 3 (INT5) | 31 |
| 2 = C | Motor 3 (derecha) | 2, canal A | 26 | 27 | 7 (Timer4) | 18 (INT3) | 32 |

- **STBY: pin 28**, compartido por los dos drivers. El canal B del driver 2 no se usa (sus entradas a GND).
- **Alimentación:** VM del driver 1 a 7.4 V y VM del driver 2 a 6 V; VCC de los dos a 5 V. El
  **GND tiene que ser común** (Mega, drivers, baterías y fuentes).
- **I2C (MPU-6050):** SDA 20, SCL 21, AD0 a GND (dirección 0x68), INT sin conectar. El firmware de
  prueba no usa el IMU: los pines solo están definidos en `config.h`, así que no hay nada que
  pueda fallar si el módulo no está.
- El pin 18 es TX1, así que **no se puede usar `Serial1`**.
- El canal A de los encoders tiene que ir **exactamente** a los pines 2, 3 y 18 (cada uno tiene su
  vector de interrupción). `config.h` lo comprueba al compilar (`static_assert`).

**Qué cambia respecto a las ESP32** (todo detrás de las mismas interfaces; `lib/control`, los
comandos, el planificador y el CSV son el mismo código):

| Tema | ESP32 / S3 | Mega |
|---|---|---|
| Tareas | 2 tareas FreeRTOS en 2 núcleos, `esp_timer` de 5 ms | Un solo bucle: `loop()` llama a `cores::poll()`, que mide los 5 ms con `micros()` extendido a 64 bits |
| Encoder | PCNT (hardware) | Interrupción externa en el canal A (`CHANGE`); B se lee del registro del puerto (`PINC`), no con `digitalRead` |
| Contadores | 16 bits en hardware | `volatile int32_t`, leídos con interrupciones apagadas |
| PWM | LEDC a 20 kHz | `analogWrite` de 8 bits (el duty ya es 0..255: no hay conversión). Timer3 y Timer4 con prescaler 1 → **31.37 kHz** (el valor por defecto de Arduino es 490 Hz y los motores chillan). El Timer0 (`millis`) no se toca |
| Salida | cola FreeRTOS de 48 elementos | buffer circular de 256 B + 3 renglones sin formatear; el `printf` de floats corre en `loop()`, entre ticks |
| Strings | en flash | en flash con `PSTR` (macro `TELEMETRY_TEXT`): ~10 KB de mensajes no caben en 8 KB de RAM |
| Filtro de glitches | 5 µs en hardware | no hay |
| Baudios | 921600 | **500000** |

**Modos del encoder.** La Mega no tiene PCNT y solo el canal A tiene interrupción, así que no hay
x4. Hay tres modos:

| Modo | Cuentas por vuelta | Dirección |
|---|---|---|
| x1 (el robot) | 294 | del PWM |
| x2 | 588 | del PWM |
| **x2d** (nuevo, solo Mega) | **588** | **del encoder** (se lee B en la misma interrupción) |

`pulsos_por_vuelta` sigue siendo el valor de x1 (294): el firmware multiplica por 1, 2 o 2
(`modeFactor`). x2d cuenta como x2 pero con signo, así que se comporta como x4 (detecta
`encoder_al_reves`, no necesita "pasar por cero") con la mitad de resolución. En la Mega,
`encoder x4` contesta `# ERROR`. Para probar con la compu: `encoder x2d` también funciona en el
simulador (`--sim`).

**Baudios.** 921600 no funciona bien a 16 MHz (error de UBRR). 500000 con U2X tiene error 0 %.
Está en `monitor_speed` del ambiente `mega`, en `BAUD_RATE` de `config.h` (solo `BOARD_MEGA`) y en
los scripts: `python prueba_pid.py pid --placa mega ...` usa 500000 solo (`--baudios` lo cambia).
Un renglón de tres ruedas mide ~160 caracteres (máximo ~190): a 10 ms son ~16 kB/s de los ~50 kB/s
del enlace. Si algún día aparece `# AVISO se perdieron N renglones`, usa `decimar <n>` (el firmware avisa cuál), `periodo 25` o baja los decimales.

**Abrir el puerto reinicia la Mega** (DTR). Los scripts de `tools/` con `--placa mega` esperan 2 s
antes de mandar nada y luego reintentan `config` hasta 8 s. Con el monitor a mano, espera el
`# LISTO` antes de escribir.

**Memoria** (`pio run -e mega`): RAM ~3.8 KB de 8 KB (46 %) y flash ~55 KB de 248 KB (22 %). Quedan
~4 KB para la pila. Si agregas mensajes, usa siempre `TELEMETRY_TEXT("...")` (nunca
`telemetry::text` con un literal), y compila una vez con
`PLATFORMIO_BUILD_FLAGS=-DTELEMETRY_CHECK_FORMATS pio run -e mega` y lee solo los warnings
`-Wformat`: ahí un `int` mide 16 bits y un `%d` con un `long` sale mal.

**Qué no pude probar sin la placa.** Compila sin warnings y pasan las pruebas de la compu
(`test_mega`: lógica de flancos, x2d, que el duty cabe en 8 bits y que un renglón cabe en el buffer),
pero la ISR, los timers y el tiempo real de la Mega solo se verifican con el robot. Lo que más
puede sorprender es el tiempo de formatear un renglón de tres ruedas (estimo 2–3 ms): el PID usa el
`dt` medido, así que sigue bien, pero el periodo del control oscila. Revísalo en la primera prueba
(columna `tiempo_ms`).

### Lista antes de la primera prueba (Mega)

- [ ] **GND común** entre la Mega, los dos drivers, las baterías y las fuentes. Sin eso nada funciona o se quema algo.
- [ ] **STBY (pin 28) en alto** durante las pruebas. El firmware lo sube al empezar y lo baja en `alto`. Con la Mega
      sin programa los pines flotan: pon una resistencia de 10 kΩ de STBY a GND para que los motores no arranquen solos.
- [ ] **VM:** driver 1 a 7.4 V, driver 2 a 6 V (solo está documentado; el firmware no distingue, y la compensación de
      batería, `compensar`, usa un único voltaje: déjala apagada).
- [ ] **Alimentación de los encoders:** a 3.3 V su salida alta (3.3 V) apenas pasa el umbral de la Mega (~3 V, 0.6 × 5 V), y puede
      leer mal a velocidad alta. A 5 V la señal es limpia, pero revisa en la hoja del motor que el encoder acepte 5 V.
- [ ] **Sentido de giro de cada motor** con `rueda <i> 1` (en el aire): si gira al revés de lo esperado, `invertir <i> 1`.
- [ ] **Signo del encoder en cada motor:** en x2d, `rueda <i> 1` debe medir positivo. Si sale negativo con el motor
      girando bien, `encinvertir <i> 1` (o cambia A/B). Si se dispara `encoder_al_reves`, es eso.
- [ ] **Cuentas por vuelta:** con `vueltas 10` revisa que sean ~294 por vuelta en x1 (588 en x2/x2d).
- [ ] **MPU-6050 a 3.3 V con una Mega a 5 V:** el módulo suele aceptar 5 V en VCC por su regulador, pero sus pines
      SDA/SCL aguantan 3.3 V (máximo ~3.8 V). La librería `Wire` activa pull-ups internas a 5 V. Para la prueba de
      ruedas **no conectes el IMU**; cuando lo uses, pon un convertidor de nivel I2C (o desactiva los pull-ups internos y
      usa los del módulo a 3.3 V). Confirma en tu módulo si SDA/SCL tienen pull-ups propios.

### Secuencia de prueba paso a paso (Mega)

Siempre con las ruedas **en el aire**, `pwm_max` en 180 o menos, y sabiendo parar (`s` + Enter).

1. **Sin motores:** sube el firmware (`pio run -e mega -t upload`) y abre el monitor a 500000. Espera `# LISTO ... placa mega`.
   `config` debe contestar `# CONFIG ...` y `# AJUSTES placa=mega encoder=x1`.
2. **Un motor en lazo abierto:** `ruedaprueba 0`, luego `escalon 80 2000`. Debe girar sin chillar (el PWM va a 31 kHz) y
   parar solo. Si no se mueve, sube el PWM: `zona` busca el mínimo de arranque.
3. **Leer el encoder:** en el mismo `escalon` mira `pulsos` y `rps_medida`: deben ser positivos y estables. `vueltas 10`
   cuenta la cuenta real por vuelta (~294 en x1).
4. **Modo con dirección:** `encoder x2d`, luego `rueda 0 3`. Mide ~3 RPS positivos; con `rueda 0 -3` mide negativo.
5. **PID de una rueda:** `pid 6 3`. Con el control a 25 ms y a 10 ms (`periodo 10`, usa x2 o x2d).
6. **Las tres ruedas:** repite el paso 4 con las ruedas 1 y 2, luego `omni 0.2 0 0 2000`, `secuencia` y por último en el piso.

## 5d. Modo autónomo (sin computadora)

**Para qué.** En la Mega nunca están el USB y las baterías conectados a la vez, y hoy toda prueba
la arranca la compu y el watchdog la apaga si no recibe `ping`: con solo baterías no corre nada.
Con este modo la Mega guarda en su EEPROM *qué* prueba correr y *con qué ajustes*; la siguiente
vez que enciende sin computadora, la corre sola **una vez**, anota los datos en la EEPROM y se
apaga. Después los bajas con `volcar`. Existe en la Mega y en las dos ESP32 (con el registro en
LittleFS, ver 5d-bis); `imu` sigue siendo solo de la Mega.

### Procedimiento

1. **Configura con USB**, como siempre (la rueda en el aire): `ganancias 10 360 0`, `encoder x2d`,
   `pwmmax 150`, `ruedaprueba 0`... Los ajustes que valen son los que tengas en ese momento.
2. **Arma la prueba:** `auto <prueba> [parámetros]`, por ejemplo

   ```
   auto escalon 150 1500
   auto pid 6 3 1500 1500
   auto zona
   auto secuencia
   auto omni 0.3 0 0 2000
   ```

   La línea se valida primero (sin mover nada) con las mismas reglas que si la escribieras
   sola: si un argumento está mal, lo dice y no arma nada. Contesta `# OK auto armada`
   y cuánto cabe en el registro. `auto estado` muestra lo guardado y `auto off` lo desarma.
3. **Desconecta el USB.** Pon el robot donde va a correr (en el aire la primera vez).
4. **Enciende con las baterías.** El LED (pin 13) parpadea lento 5 s; luego queda **encendido**
   mientras corre la prueba. Al terminar, o si algo falla, parpadea **rápido**.
5. **Espera** a que parpadee rápido y **apaga**.
6. **Conecta el USB** y manda `python tools/prueba_pid.py leer-eeprom --placa mega` (o
   `prueba_omni.py leer-eeprom --placa mega` si la prueba fue de tres ruedas; cualquiera de los
   dos detecta el tipo). Baja el registro, lo guarda en `datos/` y lo analiza igual que una prueba
   normal. Con el monitor serie basta mandar `volcar`: sale el CSV de siempre.

### Qué hace al encender

| Situación | Qué pasa |
|---|---|
| Encendida con baterías y la prueba armada | Espera 5 s (`AUTO_WAIT_MS`, LED lento) y corre la prueba **una sola vez**. Se desarma *antes* de moverse: si se corta la energía a la mitad, o la apagas y la prendes de nuevo, no la repite. |
| Llega **cualquier byte** por el puerto serie durante la espera | Se cancela (hay computadora). La prueba sigue armada: `auto off` la quita. |
| El arranque fue por **reset externo** (abrir el puerto desde la compu hace un reset por DTR; el botón RESET también) | No corre. Dice `# AUTO hay una prueba armada ... reset externo`. Para correrla, apaga y enciende con las baterías. |
| Durante la prueba | **Sin watchdog de `ping`** (nadie lo manda). Sigue activa la **protección de rueda trabada** (`motivo=trabado`, y `encoder_al_reves`) y hay un **tiempo máximo total de 60 s** (`AUTO_MAX_MS`, `motivo=tiempo_maximo`). `alto` por serie también la detiene. |
| Al terminar | Los motores quedan apagados (STBY bajo), el registro se cierra y el LED parpadea rápido. |

Mientras corre en modo autónomo el firmware **no imprime nada** por serie (nadie lee, y formatear
texto cuesta tiempo); el motivo del final queda en el registro.

**Límite de la detección de computadora.** El reset externo y los bytes recibidos son indicios,
no una prueba. No hay forma de saber si hay un cable USB solo de energía, o la Mega alimentada por
USB sin que ningún programa abra el puerto. La regla es la tuya: *USB y baterías nunca juntos*. Además,
algunos bootloaders borran la bandera de reset antes de que el firmware la lea; en ese caso solo
cuenta la espera de 5 s con la cancelación por bytes. **No abras el monitor serie** cuando quieras
que corra sola: abrirlo reinicia la Mega y la prueba no arranca.

### 5d-bis. En las ESP32 (`esp32` y `esp32s3`): LittleFS en vez de EEPROM

Es el mismo modo, con los mismos comandos (`auto`, `auto estado`, `auto off`, `volcar`) y el mismo formato
de registro. Cambia dónde se guarda, cuánto cabe y cómo detecta la computadora.

| | Mega | ESP32 / ESP32-S3 |
|---|---|---|
| Dónde | EEPROM (4096 B) | **un archivo** `/littlefs/auto.bin` en LittleFS (misma disposición: config 0..127, copia 128..255, encabezado 256..287, renglones desde 288) |
| Tamaño del registro | 3808 B: 224 renglones (1 rueda) o 76 (3 ruedas) | **320 KB** (`AUTO_LOG_BYTES`): 19 252 renglones (1 rueda) o 6 547 (3 ruedas) |
| Qué renglones guarda | 1 de cada 3 u 8 a 25 ms, y se va espaciando | **todos los ciclos** (25 ms, o el `periodo` actual) |
| Cobertura mínima | ~38 a 42 s | **al menos 30 s** a cualquier periodo (`AUTO_MIN_LOG_MS`) |
| Escritura | un byte cada ~4 ms | trozos de 4 KB desde un anillo de 16 KB en RAM |
| LED | pin 13 | **GPIO2** en la `esp32` (LED de la placa); **GPIO48** en la `esp32s3` (el LED RGB de la SuperMini, en verde tenue) |
| Detecta computadora por | reset externo + cualquier byte en los 5 s | cualquier byte en los 5 s (y, en la S3, que el USB tenga el puerto abierto) |

- **Cuánto cabe a cada periodo (todos los ciclos).** Tres ruedas: hasta 6547 renglones, es decir 32.7 s a 5 ms, 65 s a 10 ms
  (el tiempo de 16 bits llega a 65 s), 164 s a 25 ms. Una rueda: 38 s a 2 ms. Si el archivo no alcanza a cubrir 30 s al
  periodo elegido (tres ruedas a 2, 3 o 4 ms) guarda 1 de cada N, el N más chico que sí cubre 30 s: `auto` lo dice
  (`guarda 1 de cada N ... cubre ~X s`). Si LittleFS tiene menos espacio libre, el archivo se achica solo.
- **La partición.** La `esp32s3` ya tiene `spiffs` (1.4 MB) en `default.csv`. La `esp32` (2 MB) usaba toda la flash para el
  programa: `particiones_2mb.csv` ahora da 1 MB al programa y 960 KB a LittleFS. **Hay que volver a grabar la tabla de
  particiones** (`pio run -e esp32 -t upload` lo hace). La primera vez que se usa `auto`, LittleFS se formatea sola.
- **Sin bloquear el lazo.** El control (núcleo 1, prioridad 10) solo copia el renglón al anillo de RAM. Quien escribe en
  flash es `loop()` (prioridad 1), cada vez que junta 4 KB. Cuando la flash borra un bloque (~20 a 50 ms) el caché de
  instrucciones se apaga y **el control puede perder uno o dos ciclos** en ese instante (a 25 ms se nota en `tiempos` como
  un `overrun`; el `dt` real se mide, así que el PID no se desordena). El anillo aguanta 16 KB (8 s a 25 ms con tres ruedas, 1.6 s a 5 ms)
  mientras la flash está ocupada; si se llenara pierde renglones (no la prueba).
- **Quién hace qué.** Todo lo que toca el `TestRunner` corre en la tarea de control: `loop()` no lo toca, le manda los comandos
  internos `_auto_arrancar` y `_auto_fin` por la cola (si los escribes tú no hacen nada).
- **Corte de energía.** Cada trozo se guarda con `fsync`. Si se corta a la mitad, `volcar` lee del largo del archivo cuántos renglones
  llegaron y avisa `# AVISO la prueba no termino`. Pierdes como mucho lo que había en el anillo (< 4 KB).
- **`volcar` y `leer-eeprom`.** Igual que en la Mega (`python tools/prueba_pid.py leer-eeprom --placa esp32s3`; con tres
  ruedas puede ser ~1.3 MB de texto: ~15 s a 921600 baudios, el script espera hasta 120 s). `volcar` espera a que la cola serie tenga lugar
  para no perder renglones.
- **Detectar la computadora, y el límite.** En la `esp32` (puente UART) abrir el monitor **reinicia** la placa (DTR) y empieza
  la espera de 5 s: la prueba se cancela solo si escribes algo en esos 5 s; si no, corre con el USB puesto. En la `esp32s3`
  (USB nativo) el puerto abierto desde la compu la cancela al arrancar, y cualquier byte también. La regla sigue siendo
  *USB y baterías nunca juntos*. El motivo `reset externo` de la Mega no existe aquí: en la ESP32 clásica un reset por EN se
  suele reportar como encendido normal (no lo verifiqué), así que no sirve para distinguir.
- **LED de la S3: confírmalo.** El LED de la SuperMini es un WS2812 en GPIO48 (`STATUS_LED_RGB`); si el tuyo está en otro pin, cambia
  `PIN_STATUS_LED` en `config.h`.
- **Qué NO probé:** LittleFS real, el tiempo que pierde el control cuando la flash borra, la tarea de `loop()` en la placa. Las pruebas
  de la compu (`test_autonomo_esp`) usan un archivo simulado en RAM con el mismo comportamiento (trozos, largo) y revisan: todos los ciclos
  a 5, 10 y 25 ms, 30 s con tres ruedas a 10 ms sin perder ninguno, la cobertura mínima de 30 s a cada periodo de 2 a 50 ms, que
  `volcar` imprime las mismas líneas que en la Mega, el corte de energía, la espera de 5 s, el LED, la cancelación por un byte o el USB abierto,
  y el arranque en dos fases. Para medirlo en la placa: arma `auto secuencia` con `periodo 10`, enciende con baterías,
  y al volver mira `tiempos` y `volcar`.

### LED de estado (pin 13 en la Mega)

| LED | Significa |
|---|---|
| Parpadeo lento (1 s) | Prueba armada, esperando los 5 s |
| Encendido fijo | Hay una prueba corriendo (también en las pruebas normales con USB) |
| Parpadeo rápido (0.2 s) | Terminó, o falló (no arrancó, trabada, tiempo máximo). Se queda así hasta apagar |
| Apagado | Nada armado y nada corriendo |

### El registro en la EEPROM: cuánto cabe

La EEPROM de la Mega tiene 4096 bytes. Los datos se guardan como **enteros escalados de 16 bits,
sin texto**; `volcar` los convierte de vuelta al CSV de siempre (mismas columnas y mismo orden).

| | Una rueda (`escalon`, `zona`, `pid`, `vueltas`) | Tres ruedas (`rueda`, `omni`, `secuencia`) |
|---|---|---|
| Bytes por renglón | 17 | 50 |
| Renglones que caben (3808 B) | 224 | 76 |
| **Si se guardara cada renglón a 25 ms** | **5.6 s** | **1.9 s** |
| Lo que la EEPROM aguanta (escribe ~3.4 ms por byte) | un renglón cada 75 ms (1 de cada 3) | uno cada 200 ms (1 de cada 8) |
| Cobertura real con eso | **~42 s** | **~38 s** |

Respuesta a "cuántos segundos caben a 25 ms por renglón": **5.6 s (una rueda) y 1.9 s (tres ruedas)**,
y escribir tan rápido no es posible: 17 bytes tardan unos 60 ms en la EEPROM. Por eso el registro **baja la
frecuencia**: guarda 1 renglón de cada 3 (una rueda) o de cada 8 (tres ruedas) y, conforme se llena, va
espaciando más (al llegar a 1/2, 3/4 y 7/8 de la memoria guarda la mitad de seguido otra vez), así una prueba larga
como `zona` o `secuencia` cabe entera en vez de cortarse a media prueba. Con `periodo 10` son 1 de cada 7 y 1 de cada 20.
Si aun así se llena, deja de guardar (no sobreescribe nada); el tope de 60 s de la prueba coincide con lo que el tiempo
de 16 bits puede anotar (65 s).

Lo que se pierde por ser compacto (la columna `modo` y `vbat` se recuperan del encabezado):

| Dato | Resolución guardada |
|---|---|
| `target`, `medida`, `vx/vy/w` (ref y medidas) | 0.001 (RPS, m/s o rad/s) |
| `p`, `i`, `d` | 0.1 de PWM (saturan en ±3276) |
| `factor_sat` | 0.0001 |
| `tiempo_ms` | 1 ms, hasta 65 535 |
| `vbat` | una vez por prueba (0.01 V), no en cada renglón |
| `d` y `pulsos` en tres ruedas | no están en ese CSV, no se guardan |

**Ojo con el análisis.** Los renglones del volcado no están separados 10 o 25 ms: están separados 75 ms, 200 ms o más
(el `# EEPROM` lo dice). `tiempo_ms` es el real, y las métricas que integran (IAE) usan ese tiempo, pero **TV PWM** y los
ajustes de modelo suponen el periodo de control y salen distintos con menos renglones. Para medir con precisión, usa las
pruebas con USB; el registro autónomo sirve para ver el comportamiento sin cable (si la rueda llegó, si se trabó, qué forma tiene).

**Desgaste.** Cada celda aguanta ~100 000 escrituras. Cada prueba escribe una vez cada byte de datos, y el contador de
renglones del encabezado cambia ~30 veces (una de cada 8 renglones, para poder leer una prueba cortada por falta de batería).
Son miles de pruebas antes de preocuparse. Un byte que no cambia no se vuelve a escribir.

### `volcar` y qué guarda `auto`

- `auto` guarda: la prueba, `ganancias` (kp, ki, kd de **cada** rueda), `maxout`/`minout`/`umbral` y las banderas del PID,
  `pwmmax`, `ppr`, `alpha`, `encoder`, `ruedaprueba`, `periodo`, `despues`, `omnimax`, `freno`, `signocero`, `pasocero` e
  `invertir`/`encinvertir`, y la trabada (`trabado`, `trabadoaccion`, `trabadopwm`; `auto estado` los muestra). Lo demás (el watchdog, la batería) se queda en los valores de `config.h`. El registro `auto` cambió de tamaño otra vez: un `auto` guardado antes se ignora, hay que volver a armarlo.
- Al correr, parte de **los valores de fábrica** (`defecto`) y aplica esos ajustes: no depende de lo que haya quedado en la RAM.
- `volcar` imprime `# EEPROM ...` (cuántos renglones y si la prueba terminó), el `# CONFIG` / `# AJUSTES` **de esa prueba**,
  `# INICIO`, el encabezado, los renglones y `# FIN` con el motivo. Si la energía se cortó antes del final avisa
  `# AVISO la prueba no termino` y solo entrega los renglones confirmados.
  Deja esos ajustes cargados en la RAM hasta el siguiente reinicio (`defecto` los regresa).
- El registro de la prueba anterior **se borra cuando corre la siguiente**, no al armar; si te importa, `volcar` antes. `auto`
  te avisa si hay uno guardado.

### `imu`: la MPU-6050 (opcional)

`imu` escanea el bus I2C (SDA = 20, SCL = 21) y lista las direcciones que contestan. Si hay una MPU-6050 en `0x68`, muestra su
aceleración (g) y su giro (°/s) 5 veces por segundo durante unos 4 s, y la deja dormida. Si no la encuentra, **solo lo avisa**
(y si hay algo en `0x69`, dice que AD0 está en alto): nada más del firmware usa la IMU, así que no puede hacer fallar una prueba.
Solo funciona con los motores parados. Antes de conectarla, lee la lista de la sección anterior (3.3 V contra los 5 V de la Mega).

### Qué no pude probar sin la placa

Compila sin warnings y las pruebas de la compu cubren el formato, la capacidad, el registrador (decimación, EEPROM llena, anillo
que se desborda, conteo en el encabezado, escritura byte a byte con la EEPROM "ocupada"), `auto`/`volcar` y una prueba autónoma completa contra la
placa simulada (sin `ping`, con trabada y con tiempo máximo). **No he corrido nada de esto en la Mega:** la EEPROM real, los
5 s y el LED, la bandera de reset (¿la deja el bootloader?), el tiempo que tarda en enviar `volcar` y la MPU-6050 solo se
verifican con la placa. Los scripts de Python los probé con una placa simulada a mano; el análisis de un volcado real no.

## 6. Lista de seguridad

Revisa esto **cada vez**, antes de conectar la batería:

- [ ] `config.h` coincide con tu placa (pines, variante del módulo).
- [ ] La batería está entre 7.4 y 8.4 V (2S). Mídela y díselo a la placa: `bateria 8.1`.
- [ ] El monitor o el script ya está abierto y sabes parar: `s` + Enter, o `Ctrl+C`
      en el script. En los dos casos se apagan los tres motores.
- [ ] Tienes a la mano cómo desconectar la batería rápido.
- [ ] `pwm_max` en 180 o menos. Con 8.4 V, 180/255 equivale a ~5.9 V promedio, el
      nominal del motor.

**El orden de las pruebas, sin saltarte pasos:**

1. **Una rueda en el aire.** Las demás desconectadas o sin batería. Pasos 1 a 6.
2. **Corriente de bloqueo, antes de cualquier prueba de choque o de `trabado`.**
   Con una fuente de banco limitada a ~1.5 A y un multímetro en serie, traba la
   rueda con la mano y da `trabado 1000` (para que la protección no lo corte a los
   300 ms), `escalon 180 800` (menos de 1 s) y luego `trabado 300` otra vez. La hoja
   dice ≤ 0.65 A a 6 V. Eso da ~0.91 A a 8.4 V, debajo de los 1.2 A continuos del
   TB6612. Si mides más de 1.2 A, baja `pwmmax` o `trabado` antes de seguir.
3. **Sin canal B, no hay reversas directas.** En x1/x2 el encoder no sabe para dónde
   gira. El firmware pasa por 0 solo (`pasocero 1`, por defecto) y avisa. No lo apagues
   en el robot.
4. **Las tres ruedas en el aire** (robot sobre una caja). Antes de cualquier `omni`,
   **confirma el sentido de cada rueda** con `rueda 0 2`, `rueda 1 2`, `rueda 2 2`:
   positivo empuja al robot en sentido **antihorario** visto desde arriba. Si alguna gira al
   revés: `invertir <i> 1`. Luego, en x4, revisa que `medida` salga positiva; si no:
   `encinvertir <i> 1`. Pásalo a `MOTOR_INVERTED` / `ENCODER_INVERTED` en `config.h`.
5. **`omni` y `secuencia` en el aire.** Revisa en `_robot.png` que vx, vy, w
   reconstruidos sigan a los pedidos.
6. **En el piso**, área despejada, pruebas cortas (`--ms 1000`), velocidades bajas
   (`omni 0.2 0 0`), una mano lista para levantarlo.

Al conectar la batería **con la placa ya prendida**, ningún motor debe moverse. Si
alguno se mueve sin que mandes nada, desconecta y revisa pines y STBY.

## 7. Las pruebas, en orden

Todas empiezan con 300 ms en reposo y terminan con `despues` ms en reposo (500 por
defecto). Cada una se guarda en `datos/` con fecha y hora, junto a sus gráficas.
Corre los comandos desde `test_pid_motor/tools` con el `.venv` activado.

### Paso 0: ¿la placa contesta?

En el monitor: `config`. Deben salir `# CONFIG ...` y `# AJUSTES placa=esp32s3 ...`.

### Paso 1: zona muerta (una rueda, en el aire)

```bash
python prueba_pid.py zona
```

Sube el PWM de 2 en 2 hasta que la rueda gira y luego lo baja hasta que se para. Te da
**arranca con** (PWM mínimo desde quieta) y **se sostiene hasta**. La rueda que se usa
es `ruedaprueba` (0 por defecto; `ruedaprueba 1` para la B).

### Paso 2: pulsos por vuelta (en el aire)

Resuelve 294 contra 826. Marca la rueda con cinta y usa un PWM ~30 arriba del "arranca con":

```bash
python prueba_pid.py vueltas --n 10 --pwm 80
```

- **10 vueltas** → 294 está bien.
- **~3.6 vueltas** → el bueno es 826 (el motor no sería 1:42).
- Otra cosa → ppr = pulsos / vueltas (`analizar <csv> --vueltas-reales N`).

El conteo de `vueltas` siempre es x1 (aunque el encoder esté en x2/x4, lo convierte), así
que el número se compara directo con 294 y 826.

### Paso 3: escalón en lazo abierto

```bash
python prueba_pid.py escalon --pwm 150
```

Ajusta K, τ, θ y te da la tabla de sintonía (tu fórmula y SIMC), simulada con tu
simulador. Repite con `--pwm 100` y `--pwm 180`.

### Paso 4: PID en lazo cerrado

```bash
python prueba_pid.py pid --kp 28.9 --ki 115.5 --t1 6 --t2 3
```

Sobrepaso, subida, establecimiento, error final, IAE y TV del PWM, contra lo que
predice tu simulador. Las correcciones de los errores del PID original:

| Prueba | Qué ves |
|---|---|
| `pid --t1 6 --t2 3` | El original: con `max_output` > 0, el primer ciclo sale PWM 0 (error 1). |
| `pid --t1 6 --t2 3 --fix-clamp` | Error 1 corregido. |
| `pid --t1 6 --t2 3 --reset --umbral 0.1` | Error 2: resets dentro del umbral ("serruchos"), `resets_pid` > 0. |
| `pid --t1 6 --t2 3 --reset --umbral 0.1 --fix-reset` | Error 2 corregido: solo deja de integrar. |

**`fixunadir` (nuevo).** Con `one_direction_only`, si la rueda va más rápido que el
target la salida se corta a 0, pero la integral sigue bajando ("cava un hoyo") y tarda
en salir. Para verlo, baja de 6 a 0.5 RPS (en el monitor):

```
defecto
pid 6 0.5
fixunadir 1
pid 6 0.5
```

Compara la columna `i` y cuánto tarda en volver a empujar después del cambio. La
bandera 4 (`ONE_DIR_CLIP`) marca los ciclos cortados.

**Lo que corre hoy en el robot** (Kp 10, Ki por rueda, sin `max_output`):

```bash
python prueba_pid.py pid --robot --ppr 826 --pwm-max 255 --t1 2 --t2 1
```

### Paso 5: batería

La placa no puede medir la batería (no hay divisor en la placa). Mídela con el
multímetro antes de cada sesión y díselo: `bateria 8.1`. Va en la columna `vbat` de
cada renglón, así puedes comparar pruebas de días distintos. La simulación da: las
mismas ganancias se establecen en 1.02 s a 6 V y en 0.70 s a 8.4 V.

**Compensación** (apagada por defecto): `compensar 1` multiplica el PWM por
`vnom / max(vbat, vpiso)` = 6.0 / 8.1 = 0.74. Así el PID ve el mismo motor que
cuando se sintonizó (a 6 V), con la batería llena o vacía. `vpiso` (6 V) evita que
una lectura mala, o una batería muerta, suba el PWM: el factor nunca pasa de 1. Marca
la bandera 16 (`COMPENSATED`).

### Paso 6: encoder x2/x4 (x2d en la Mega) y periodo de 10 ms

```
encoder x4
pid 6 3
```

| Modo | Cuentas por vuelta | 1 cuenta en 10 ms | Dirección |
|---|---|---|---|
| x1 (el robot) | 294 | 0.340 RPS | del PWM |
| x2 | 588 | 0.170 RPS | del PWM |
| x4 (ESP32) | 1176 | 0.085 RPS | **del encoder** |
| x2d (Mega) | 588 | 0.170 RPS | **del encoder** |

La columna `dir` de `# AJUSTES` dice de dónde sale el signo (`pwm` o `encoder`). En x4,
si A/B están al revés, el PID empuja, la rueda "va para atrás" y el PID empuja más: el
firmware lo detecta en 150 ms y para (`motivo=encoder_al_reves`, bandera 64). Arréglalo
con `encinvertir <i> 1`.

`periodo 10` corre el control cada 10 ms (por defecto 25; cualquier valor de 2 a 50, ver sección 8b). Con x1 avisa: en la
simulación el ruido de cuantización (0.34 RPS por cuenta) se vuelve ruido en el PWM.
Úsalo con x4.

### Paso 7: las tres ruedas (en el aire)

Primero, el sentido de cada rueda, una por una:

```bash
python prueba_omni.py rueda 0 2
```

```bash
python prueba_omni.py rueda 1 2
```

```bash
python prueba_omni.py rueda 2 2
```

Con +2 RPS cada rueda debe empujar al robot en sentido antihorario. Luego el robot:

```bash
python prueba_omni.py omni 0.3 0 0
```

```bash
python prueba_omni.py omni 0 0 6 --ms 1500
```

```bash
python prueba_omni.py secuencia
```

`secuencia`: adelante, atrás, izquierda, derecha, diagonal, giro antihorario, giro
horario y un caso que satura (0.5 m/s + 8 rad/s → factor ~0.81 con `omnimax 4`), cada
uno 1.5 s con 1 s de pausa.

Cada prueba deja:

- `*_ruedas.png`: por rueda, target contra medida y el PWM.
- `*_robot.png`: vx, vy, w pedidos (× factor de escala) contra los reconstruidos con
  los encoders (cinemática directa).
- `*_metricas.md`: por rueda y por movimiento: sobreimpulso, establecimiento, error
  final, IAE, TV del PWM; por el robot: error de vx, vy, w, cuánto giró sin que se lo
  pidieran, error de dirección y **"se tuerce"** (más de 5°).

Ojo: lo "medido" del robot sale de los encoders. Si una rueda patina, no se ve. Para
eso hace falta la IMU o la cámara.

**Límites de esta prueba** (en `config.h`): |vx|, |vy| ≤ 0.5 m/s, |w| ≤ 8 rad/s, y cada
rueda a lo más `omnimax` = 4 RPS (escala las tres igual, como `saturate()`). Si una
rueda trabada dispara la protección, **se paran las tres**.

### Paso 8: en el piso

Repite el Paso 7 en el piso, con `--ms 1000` y velocidades bajas. Compara el
`_robot.png` del piso con el del aire: si en el aire va derecho y en el piso se tuerce,
el problema es de tracción o de peso, no del PID.

## 8. Anti-windup: cómo prenderlo y por qué

En el robot `max_output = 0` (nunca se asigna), y con 0 el anti-windup del PID está
**apagado**. **Este firmware no cambia eso en `robot`.** En `defecto` (la configuración de
prueba) `max_output` sigue a `pwm_max`, como antes.

Para prenderlo o apagarlo en cualquier configuración:

```
antiwindup 1      ← max_output = pwm_max (180)
antiwindup 0      ← max_output = 0, como el robot
maxout 180        ← lo mismo que antiwindup 1, a mano
```

Qué gana, según `control_simulation/pid_vss_escenarios.py` (rueda trabada 300 ms a 6 RPS):

| | término I al soltarse | sobrepaso | pico |
|---|---|---|---|
| **con** anti-windup | 213 PWM | **6.5 %** | 6.39 RPS |
| **sin** anti-windup (el robot hoy) | 475 PWM | **39.7 %** | 8.38 RPS |

Sin anti-windup, después de un choque la rueda sale disparada ~40 % arriba del target y
no se recupera en los 2.2 s simulados. Para pasarlo al robot basta con asignar
`max_output = 255` (o el tope real del PWM) en `Motor.hpp`, **y** corregir el error 1
(`fixclamp`), porque con `max_output` > 0 ese error deja el primer ciclo en 0.

## 8b. Periodos cortos del PID (2 a 50 ms)

Hasta ahora el control corría a 25 ms (o 10 ms). Ahora `periodo <ms>` acepta cualquier valor de **2 a 50 ms**.
El **valor por defecto sigue siendo 25 ms** y con él el firmware hace lo mismo que antes (el encoder se lee cada
10 ms, el PID cada 25), así que las pruebas anteriores siguen siendo comparables.

| Comando | Qué hace |
|---|---|
| `periodo <ms>` | Periodo del PID, de 2 a 50. Responde `# ERROR` si está fuera de rango, o si el ciclo medido no cabe (ver abajo). |
| `tiempos` / `tiempos reset` | Cuánto tarda el ciclo de control: promedio, máximo, jitter y ciclos atrasados. |
| `velocidad conteo \| ventana [ms] \| tiempo` | Cómo se calcula la velocidad (por defecto `conteo`, como siempre). |
| `decimar <n>` | Manda 1 de cada n renglones por serie (por defecto 1). |

### Cómo se mide el ciclo (`tiempos`)

El planificador mide con `micros()` (Mega) o `esp_timer_get_time()` (ESP32) cuánto tarda la lectura del encoder y
el ciclo de control (PID + driver), **solo mientras corre una prueba** (sin prueba el PID casi no hace nada y el
número sería falso). Se corre una prueba, se escribe `tiempos`:

```
# TIEMPOS periodo_ms=10 periodo_encoder_ms=10 muestras=300 (se mide solo mientras corre una prueba)
# TIEMPOS encoder_us promedio=.. max=.. | control_us promedio=.. max=.. | ciclo_us promedio=.. max=..
# TIEMPOS jitter_us medio=.. max=.. | overruns=.. (trabajo>periodo=.. inicio_tarde=..) | cpu_control=..%
# TIEMPOS peor_caso_us=.. telemetria_us max=.. | renglones hechos=.. enviados=.. perdidos=.. | periodo_minimo_ms=.. (margen x1.5)
```

- **encoder / control / ciclo:** lectura del encoder de las tres ruedas, ciclo PID+driver (+ armar el renglón) y todo
  lo que hizo un tick. `peor_caso_us` es el máximo del ciclo, o encoder máx + control máx juntos (caen en el mismo
  tick de vez en cuando y una prueba corta puede no haberlo visto).
- **jitter:** cuánto se desvió el inicio de cada ciclo del periodo nominal (medio y máximo).
- **overruns (ciclos atrasados):** ciclos cuyo trabajo duró más que el periodo, o que empezaron más de 1.5 periodos
  después del anterior (se perdió un tick; en la Mega pasa si el formateo de un renglón tapa el ciclo).
- **telemetria_us (Mega):** lo más que se tardó el lazo formateando/enviando una pieza de renglón entre ticks.
- **`periodo_minimo_ms`** = (peor caso + telemetría) x 1.5, redondeado hacia arriba. El 1.5 es margen para los
  interrupts del encoder y el serie.

`periodo <ms>` compara contra esa medición: si `ms` es menor que `periodo_minimo_ms`, responde
`# ERROR periodo N ms no cabe ...` y deja el periodo anterior. Si todavía no hay mediciones lo acepta con
`# AVISO periodo sin medir`: corre una prueba y mira `tiempos`. `tiempos reset` borra la medición (por ejemplo
después de cambiar de modo, para no arrastrar un máximo viejo).

### Periodo mínimo recomendado por placa

**Mega: medido en la placa** (`periodo 10`, `encoder x2d`, `velocidad conteo`, con las ruedas trabadas, es decir sin
pulsos: la prueba se cortó a los ~300 ms por `trabado`, 56 y 125 ciclos). Las ESP32 siguen sin medirse (son
estimaciones).

| Mega, periodo 10 ms | Encoder (us) prom / máx | Control (us) prom / máx | Ciclo (us) prom / máx | Peor caso (us) |
|---|---|---|---|---|
| Una rueda (`pid 6 3`) | 523 / 2264 | 402 / 568 | 884 / 1004 | 2832 |
| Tres ruedas (`secuencia`) | 523 / 2344 | 935 / 2168 | 1421 / 2652 | 4512 |

- Los **promedios** son los que mandan: tres ruedas gastan ~1.4 ms por ciclo (14.6 % del CPU a 10 ms). Eso pone el
  piso en ~3 ms con margen x1.5; con una rueda, ~2 ms.
- Los **máximos** (2.3 ms en el encoder, 2.2 ms en el control) salen de mensajes de texto (`# AVISO trabado`,
  `# PASO`) que se formatean dentro del ciclo, no del cálculo. Por eso `periodo_minimo_ms` dio 7 y 10 ms: es
  pesimista mientras haya mensajes en la medición. Para el número limpio, mide una prueba larga que no se corte
  (`tiempos reset` antes) y mira los promedios.
- El **jitter** medio de 1 a 1.7 ms y el periodo real de ~11.5 ms (una rueda) y ~12 ms (tres) en esa captura eran un
  defecto: cuando un tick duraba más de 1 ms la Mega reiniciaba su calendario y perdía ese tiempo en cada ciclo.
  Corregido (se pone al día los ticks atrasados); vuelve a medir para confirmar que el periodo sale exacto.
- Faltan por medir con las ruedas girando: la carga de los interrupts del encoder y `velocidad tiempo`.

| Placa | Mínimo que acepta | Recomendado (3 ruedas) | Por qué |
|---|---|---|---|
| **Arduino Mega** | 2 ms (si lo medido cabe) | **5 ms** una rueda; **tres ruedas: 5 ms con `decimar 4`, o 10 ms** (por estimación + lo medido arriba, falta con ruedas girando) | AVR de 16 MHz sin FPU: cada `float` son ~6 us (+, x) y ~16 us (/). Un ciclo de las tres ruedas (PID, estimación del encoder, cinemática del renglón) sale en ~1 a 1.5 ms, más ~0.3 ms de la lectura del encoder, y los interrupts del encoder (x2d con marcas de tiempo: ~7 us por flanco, hasta ~15 000 por segundo) se llevan 5 a 10 %. Con margen x1.5 el límite está en 3 a 4 ms. Formatear un renglón de tres ruedas con `printf` son ~2.5 ms de CPU (por eso la Mega lo hace en 5 pedazos entre ticks): a 5 ms sin `decimar` eso solo ya ocupa la mitad del tiempo. Una rueda y sin renglones: se puede probar 2 a 3 ms. |
| **ESP32-S3** (el robot) | 2 ms | **5 ms** (2 a 3 ms solo si el ruido de la medición lo justifica) | A 240 MHz con FPU el ciclo completo son decenas de us, sobra tiempo. El piso es el tick de 1 ms de `esp_timer` (despertar de la tarea con ~0.1 ms de jitter) y la medición: el PCNT cuenta bien pero no marca el tiempo de cada pulso, y a 2 ms entran pocas cuentas por ciclo (ver tabla de abajo). |
| **ESP32 clásico** (banco) | 2 ms | 5 ms | Lo mismo que el S3 (240 MHz con FPU). |

Con el valor por defecto de 25 ms todas las placas tienen una holgura enorme.

### Ganancias independientes del periodo

`kp`, `ki` y `kd` significan lo mismo con cualquier periodo, porque el PID usa el `dt` **real** de cada ciclo
(medido con el reloj, no supuesto):

- Integral: `i += ki * error * dt` (si el ciclo se atrasa, integra más tiempo, no más ciclos).
- Derivada: `d = kd * (error - error_anterior) / dt`.
- Filtro del encoder (`alpha`): es "alpha por lectura de 10 ms". Con otro periodo de lectura se ajusta a
  `alpha' = 1 - (1 - alpha)^(dt / 10 ms)`, para que el filtro conserve la misma constante de tiempo. A 10 ms (el
  caso de siempre) `alpha' = alpha` exacto.

Lo comprueban `test/test_periodo`: la integral con error constante da `ki * error * tiempo` a 2, 5, 10 y 25 ms (y
con un `dt` irregular); la derivada de una rampa da `kd * pendiente` a cualquier periodo; el filtro llega al mismo
valor a 2, 5 y 10 ms; y en la simulación el escalón de 3 RPS (x4) da la misma respuesta a 5, 10 y 25 ms: la
velocidad coincide cada 100 ms con 0.35 RPS de tolerancia, el tiempo de subida al 90 % con 40 ms, y la integral
final con 6 PWM. (Lo que queda de diferencia es físico: un lazo a 25 ms reacciona más tarde que uno a 5 ms.)

### Cuándo se lee el encoder

- Periodo **menor a 20 ms**: el encoder se lee justo antes de cada ciclo de control, con el mismo periodo.
- Periodo **de 20 ms o más**: cada 10 ms, como siempre (incluido el 25 ms por defecto).

El tick base del planificador pasó de 5 ms a 1 ms (`TICK_PERIOD_MS`), que es lo que permite periodos de 2, 3, 7... ms.
Un detalle: como el comando ahora se procesa en el siguiente tick de 1 ms (antes de 5 ms), el instante exacto en que
arranca una prueba en la simulación cambia hasta 4 ms. Comparé `pid` y `omni` en la simulación contra el firmware
anterior a 25 ms: mismos tiempos de renglón, diferencia máxima de 0.17 RPS en el transitorio (0.5 RPS en `omni`) y 5
PWM, por esa fase de arranque.

### Medición de velocidad a periodos cortos

Con 294 pulsos por vuelta (x1) a 3 RPS llegan ~4 pulsos cada 5 ms, y la cuenta es entera: la medida salta de 3.4 a
4.1 RPS aunque la rueda vaya pareja. Resolución de **una cuenta** por ventana (RPS):

| Modo | 2 ms | 5 ms | 10 ms | 25 ms |
|---|---|---|---|---|
| x1 (294) | 1.70 | 0.68 | 0.34 | 0.136 |
| x2 / x2d (588) | 0.85 | 0.34 | 0.17 | 0.068 |
| x4 (1176, solo ESP32) | 0.43 | 0.17 | 0.085 | 0.034 |

Hay tres métodos (`velocidad ...`). `conteo` es el de siempre y es el que queda por defecto.

| Método | Cómo | Para qué |
|---|---|---|
| `conteo` | cuentas de la ventana / duración de la ventana | periodos de 20 ms o más; todo lo anterior |
| `ventana [ms]` | suma las cuentas y los tiempos de las últimas lecturas hasta juntar `ms` (20 por defecto) | cualquier placa; promedia varias lecturas, a cambio de un retraso de ~`ms`/2. Guarda hasta 16 lecturas (RAM de la Mega), así que la ventana efectiva es `min(ms, 16 x periodo)` |
| `tiempo` | **tiempo entre pulsos** (método M/T): la interrupción guarda `micros()` del último flanco; la velocidad es `cuentas entre dos flancos marcados / tiempo entre ellos` | **Mega** (los interrupts de A marcan cada flanco). La ventana termina en un flanco y no en un instante cualquiera, así que 1 pulso en 5 ms mide igual de bien que 10 |

Detalles de `tiempo`: si en una lectura no llegó ningún flanco, la velocidad se mantiene mientras sea posible
(no puede ser mayor que "1 cuenta por el tiempo desde el último flanco") y luego cae como 1/t; si pasan 500 ms sin
flancos es 0. El primer flanco después de un paro usa `conteo`. Con x1 y x2 el signo sale del PWM, con x2d del
encoder. El marcado de tiempo solo se activa mientras `velocidad tiempo` está elegido (cuesta ~3 us por flanco). En
el ESP32 el PCNT no marca tiempos: `velocidad tiempo` avisa y usa `ventana`.

En la simulación (x1, 3 RPS, periodo 5 ms) la desviación de `rps_medida` en régimen es 0.035 con `conteo`, 0.011
con `ventana 20` y 0.004 con `tiempo`; a 2 ms, 0.035 / 0.007 / 0.003. La desviación del PWM baja de 1.0 a 0.5.

**Qué usar a cada periodo**

| Periodo | Mega | ESP32 |
|---|---|---|
| 25 ms (por defecto) | x1 `conteo`, como siempre (o `x2d`) | x1 `conteo` |
| 10 a 24 ms | **`encoder x2d`** + `conteo` (0.17 RPS por cuenta a 10 ms) | `encoder x4` + `conteo` |
| 5 a 9 ms | **`encoder x2d`** + **`velocidad tiempo`** | `encoder x4` + `velocidad ventana 20` |
| 2 a 4 ms | **`encoder x2d`** + **`velocidad tiempo`** (una rueda; tres ruedas casi no caben) | `encoder x4` + `velocidad ventana 20`, y casi no se gana: la medición es el límite, no el PID |

En la Mega `x2d` es el mejor modo disponible (no hay x4: el canal B no tiene interrupción): dobla las cuentas
respecto a x1 y da el signo desde el encoder. `periodo` avisa cuando eliges menos de 20 ms con x1 y `conteo`.

### Telemetría que no frena el lazo

- **`decimar <n>`**: manda 1 de cada n renglones por serie. El primero siempre sale. El PID sigue corriendo a su periodo
  (solo se deja de mandar). `# AJUSTES` imprime `decimar=` y `tiempos` cuenta renglones hechos / enviados / perdidos.
  No afecta al registro de la EEPROM (el modo autónomo tiene su propia tasa).
- **Aviso de ancho de banda**: al arrancar una prueba el firmware calcula el renglón más largo que puede salir
  (73 bytes una rueda, 195 bytes tres ruedas) y lo compara con el 80 % de `baudios / 10` (8N1). Si no cabe imprime
  `# AVISO con periodo N ms cada renglon pesa ...: usa 'decimar K' o mas`.

| Enlace | Renglón | Periodo 2 ms | 5 ms | 10 ms |
|---|---|---|---|---|
| Mega, 500000 baudios (40 kB/s útiles) | 3 ruedas, 195 B | 97 kB/s: `decimar 3` | 39 kB/s (97 %): cabe justo (con `decimar 4` sobra) | 19.5 kB/s: cabe |
| Mega, 500000 baudios | 1 rueda, 73 B | 36.5 kB/s: cabe justo | 14.6 kB/s: cabe | cabe |
| ESP32, 921600 baudios (74 kB/s útiles) | 3 ruedas, 195 B | `decimar 2` | cabe | cabe |

(Los renglones reales miden ~142 B con tres ruedas, un poco menos que el peor caso con el que se calcula el aviso.)

En la Mega hay tres frenos distintos y los tres están cubiertos:
1. **El enlace** (tabla de arriba): si el buffer se llena, los renglones se tiran y se cuentan (`# AVISO se perdieron`);
   nunca se espera al puerto desde el lazo.
2. **El formateo** (`printf` con `float`, ~2.5 ms por renglón de tres ruedas): ahora se corta en 5 pedazos
   (cabeza, una rueda, otra, otra, cola; `formatOmniPart`) de menos de 1 ms, y el lazo solo formatea uno si falta
   más de 0.9 ms para el siguiente tick con trabajo. Si no hay tiempo, el renglón espera (y si se acumulan 3, se
   tira el más nuevo).
3. **La RAM:** 3 renglones esperando (~550 bytes) + un anillo de 256 bytes.

### Modo autónomo con EEPROM

La EEPROM guarda un byte en ~3.4 ms (se planean 4 ms), así que lo que guarda por segundo lo manda la EEPROM, no el
periodo: un renglón de una rueda (17 bytes) necesita 68 ms de escritura, y el registro guarda 1 de cada
`ceil(68 / periodo)` renglones de control. El control solo **copia bytes a un anillo de 128 bytes** y `loop()` escribe
**un byte por pasada, solo si la EEPROM está lista** (`eeprom_is_ready()`): el lazo nunca espera a la EEPROM. Si el
anillo se llenara, se pierde el renglón (se cuenta), no la prueba.

| Periodo | Una rueda (17 B) | Tres ruedas (50 B) |
|---|---|---|
| 2 ms | 1 de cada 34 (68 ms) | 1 de cada 100 (200 ms) |
| 5 ms | 1 de cada 14 (70 ms) | 1 de cada 40 (200 ms) |
| 10 ms | 1 de cada 7 (70 ms) | 1 de cada 20 (200 ms) |
| 25 ms | 1 de cada 3 (75 ms) | 1 de cada 8 (200 ms) |

Cada renglón guardado lleva su tiempo (`t`, 16 bits, 65 s máximo), así que el volcado sale con las marcas de tiempo
correctas a cualquier periodo. `periodo`, `velocidad` y la ventana viajan en el registro de `auto` y se aplican en el
arranque sin computadora (ojo: el registro `auto` cambió de tamaño; un `auto` guardado con el firmware anterior se
ignora, hay que volver a armarlo). Los tests `test_autonomo` revisan que a 2, 5 y 10 ms, con una EEPROM que tarda 4 ms
por byte, no se pierde ningún renglón y no se escribe más de un byte por pasada.

### Qué no pude probar sin la placa

- Los tiempos de ciclo de las ESP32 y de la Mega con las ruedas girando (la Mega se midió solo con ruedas trabadas).
- El costo real de `micros()` dentro del interrupt y cuántos renglones se pierden a 2 ms con tres ruedas.
- `velocidad tiempo` con el encoder real (en el simulador los flancos se marcan por interpolación, sin ruido).

## 9. Comandos

Los ajustes solo se cambian con los motores parados. Durante una prueba solo se aceptan
`alto`, `ping`, `config`, `ayuda` y `cine`.

**Siempre**

| Comando | Qué hace |
|---|---|
| `alto`, `stop`, `s`, `paro` | **Los tres motores a PWM 0 inmediatamente** (libres, sin freno) |
| `ping` | Solo alimenta el watchdog |
| `config` | Imprime `# CONFIG` y `# AJUSTES` |
| `ayuda`, `?`, `help` | Lista de comandos |
| `cine [vx vy w]` | Calcula la cinemática sin mover nada. Sin argumentos: R, L, det, velocidades máximas |

**Pruebas de una rueda** (la de `ruedaprueba`)

| Comando | Qué hace |
|---|---|
| `escalon <pwm> [ms]` | Lazo abierto, PWM fijo |
| `zona [paso] [ms]` | Barrido de zona muerta |
| `pid <t1> [t2] [ms1] [ms2]` | Lazo cerrado, targets en RPS (0.05 a 20) |
| `vueltas <n> [pwm]` | Gira hasta n × ppr pulsos (x1) |

**Pruebas de tres ruedas**

| Comando | Qué hace |
|---|---|
| `rueda <i> <rps> [ms]` | Solo la rueda i (0 = A izq, 1 = B atrás, 2 = C der); las otras a 0 |
| `omni <vx> <vy> <w> [ms]` | El robot: m/s, m/s, rad/s. x = frente, w + = antihorario |
| `secuencia` | Los 8 movimientos de `SEQUENCE[]` en `config.h` |

**PID** (se aplica a las tres ruedas)

| Comando | Qué hace |
|---|---|
| `kp`, `ki`, `kd <v>`, `ganancias <kp> <ki> <kd>` | Ganancias. `kd` es 0 por defecto (avisa si lo subes) |
| `maxout <v>` | `max_output` (0 = sin límite = sin anti-windup) |
| `antiwindup 0\|1` | 1: `max_output` = `pwm_max`; 0: sin límite |
| `minout <v>`, `umbral <v>` | `min_output`, `error_threshold` (RPS) |
| `reset 0\|1`, `unadir 0\|1` | `reset_within_threshold`, `one_direction_only` |
| `fixclamp 0\|1` | Corrige el error 1 (primer ciclo) |
| `fixreset 0\|1` | Corrige el error 2 (reset dentro del umbral) |
| `fixunadir 0\|1` | No integra mientras `one_direction_only` corta la salida |
| `robot` | La configuración de hoy del robot (kp 10, ki 360/210/250, `max_output` 0) |
| `defecto` | Todo a `config.h` (menos el voltaje medido) |

**Hardware**

| Comando | Qué hace |
|---|---|
| `pwmmax <v>` | Tope del PWM (1–255, por defecto 180) |
| `ppr <v>`, `alpha <v>` | Pulsos por vuelta (x1) y filtro del encoder |
| `encoder x1\|x2\|x2d\|x4` | Modo de conteo (x4 = dirección del encoder, solo ESP32; x2d = dirección del encoder, solo Mega) |
| `periodo <ms>` | Periodo de control en ms, de 2 a 50 (por defecto 25); lo valida contra `tiempos` (sección 8b) |
| `tiempos [reset]` | Tiempo del ciclo de control: promedio, máximo, jitter, overruns |
| `velocidad conteo\|ventana [ms]\|tiempo` | Cómo se mide la velocidad (por defecto `conteo`) |
| `decimar <n>` | Manda 1 de cada n renglones por serie |
| `freno 0\|1` | Con PWM 0: libre (IN1=IN2=L, como el robot) o freno (IN1=IN2=H) |
| `despues <ms>` | Reposo al final de cada prueba (100–10000, por defecto 500) |
| `watchdog <ms>` | Tiempo sin comandos antes de apagar (200–30000) |
| `ruedaprueba <i>` | Qué rueda usan las pruebas de una rueda |
| `invertir <i> 0\|1` | El motor i está montado al revés (cambia IN1/IN2) |
| `encinvertir <i> 0\|1` | A/B del encoder i al revés (solo x4) |
| `omnimax <rps>` | RPS máximas por rueda al escalar en `omni` (por defecto 4) |
| `signocero 0\|1` | Con PWM 0: signo "+" como el robot (0) o el último signo (1) |
| `pasocero 0\|1` | Pasar por 0 antes de invertir sin canal B (por defecto 1) |

**Mega: modo autónomo e IMU** (sección 5d; solo con los motores parados)

| Comando | Qué hace |
|---|---|
| `auto <prueba> [parámetros]` | Guarda en la EEPROM (Mega) o en LittleFS (ESP32) la prueba (`escalon`, `zona`, `pid`, `vueltas`, `rueda`, `omni`, `secuencia`) y los ajustes actuales; corre una vez, sola, al encender sin USB |
| `auto estado` / `auto off` | Muestra lo guardado / desarma |
| `volcar` | Manda el registro de la última prueba autónoma, con el CSV de siempre |
| `imu` | Escanea el I2C y muestra la MPU-6050 unos segundos |

**Batería y protección**

| Comando | Qué hace |
|---|---|
| `bateria [<V>]` | Sin argumento: el voltaje actual. Con argumento: el que mediste |
| `compensar 0\|1` | PWM × vnom / max(vbat, vpiso) |
| `vnom <V>`, `vpiso <V>` | Voltaje de sintonía (6) y piso (6) |
| `trabado <ms>` | Cuánto tiempo sin pulsos con PWM alto es "trabada" (50–5000, por defecto 300) |
| `trabadoaccion apagar\|limitar` | Apagar todo (como antes) o limitar el PWM y congelar la integral |
| `trabadopwm <v>` | Tope del PWM en modo `limitar` (por defecto 80) |

## 10. Seguridad que trae el firmware

- **Arranca en PWM 0** con STBY en bajo: lo primero que hace `setup()` es apagar los pines
  de las tres ruedas.
- **Tope de PWM** (`pwmmax`, 180 por defecto, nunca más de 255).
- **Watchdog:** si no llega nada en 2 s durante una prueba, todo a 0.
- **Rueda trabada:** |PWM| ≥ min(100, pwm_max) por 300 ms sin pulsos.
  - `apagar` (por defecto): para **las tres** ruedas, `motivo=trabado`.
  - `limitar`: tope de 80 y la integral congelada. Si vuelven los pulsos por 50 ms, regresa a
    normal; si sigue trabada 2 s, apaga igual. Es lo que querría el robot en un partido
    después de un choque.
- **Encoder al revés** (x4): si la medida va contra el PWM por 150 ms, para todo.
- **Reversas sin canal B:** pasa por 0 solo y espera a que la rueda esté quieta (máx. 3 s).
- Toda prueba tiene un final. Al terminar, por cualquier motivo, los motores quedan libres
  (sin freno) y STBY en bajo.

## 11. Formato del CSV

**Una rueda** (`escalon`, `zona`, `pid`, `vueltas`):

```
tiempo_ms,modo,target_rps,pulsos,rps_medida,pwm,p,i,d,vbat,banderas
```

**Tres ruedas** (`rueda`, `omni`, `secuencia`):

```
tiempo_ms,modo,paso,vx_ref,vy_ref,w_ref,factor_sat,
target0,medida0,pwm0,p0,i0, target1,..., target2,...,
vbat,vx_med,vy_med,w_med,banderas0,banderas1,banderas2
```

- `pulsos`: cuentas desde el renglón anterior, en el modo del encoder.
- `rps_medida` / `medidaN`: la velocidad filtrada, lo que ve el PID.
- `pwm`: lo que le llega al motor, con signo, ya limitado (y compensado, si `compensar 1`).
- `i`: el término integral **ya multiplicado por Ki** (en unidades de PWM).
- `vx_ref`, `vy_ref`, `w_ref`: lo pedido; `factor_sat`: la escala de `saturate()`.
- `vx_med`, `vy_med`, `w_med`: la cinemática directa de las tres medidas.
- `banderas` (se suman): 1 limitado por trabado · 2 esperando reversa · 4 recorte de
  `one_direction_only` · 8 PWM en el tope · 16 compensado · 32 trabado (apagado) · 64 encoder al revés.

Los renglones `#` son mensajes: `# CONFIG`, `# AJUSTES`, `# INICIO`, `# PASO`, `# FIN
motivo=...`, `# AVISO`, `# INFO`, `# ZONA`, `# VUELTAS`. El análisis los usa, así que no
los borres.

## 12. Por qué se pasó a 921600 baudios

Un renglón de tres ruedas tiene ~160 caracteres. A 10 ms son ~16 000 caracteres por
segundo y 115200 baudios solo da ~11 500. `platformio.ini`, `config.h` y los dos scripts
usan 921600. Con USB nativo la velocidad en baudios es solo nominal, pero se mantiene por compatibilidad con los scripts.
La Mega usa **500000** (921600 tiene demasiado error a 16 MHz); ver la sección 5c.

## 13. Discrepancias que siguen abiertas

| Qué | Lo que hay | Qué hice |
|---|---|---|
| Placa | `sketch.yaml` del robot dice ESP32-C6; la placa nueva es S3 SuperMini | Este firmware es S3. Revisar el del robot. |
| Pulsos por vuelta | Hoja: 7 × 42 = **294**. `robot_camion/Constants.hpp:5`: `ENCODER_RESOLUTION = 826.0f`, sin explicación (826 = 7 × 118, como si la caja fuera 1:118) | 294 por defecto. El Paso 2 lo resuelve. |
| RPM máximas | Hoja: 530 RPM a 6 V. `robot.py`: `MAX_RPM = 440` | Copio 440 en la cinemática, para que el firmware dé lo mismo que el simulador. Con 530, todas las velocidades máximas suben ×1.20. |
| Radios | `robot.py` pregunta por qué R = 0.026 y L = 0.0375 + 0.0025/2 | Copiados tal cual. Pendiente medirlos en el robot / CAD. |
| Ángulos | (90, 180, 270), "¿son los del robot real?" | Copiados. Emi está cambiando el CAD: si cambian, regenerar casos (sección 4). |
| IMU | MPU-6050 por I2C (GPIO35/36), confirmado en el esquemático | Pines en `config.h`, sin usar. |
| Regulador | Esquemático: MC7805 (5 V a VBUS) y "Mini 560" (3V3). Un 5 V a VBUS junto con USB conectado puede alimentar dos fuentes a la vez | No conectes USB con el switch encendido hasta confirmarlo. |
| Batería | No hay divisor en la placa | `bateria <V>` a mano. `PIN_BATTERY_ADC = -1`. |
| PSRAM | Un módulo con PSRAM octal usa GPIO33–37 | Fallarían IN1/IN2 de la rueda C y el I2C. Confirmar el módulo. |
| Mega: VM de los drivers | Driver 1 a 7.4 V y driver 2 a 6 V | Solo documentado. El firmware no distingue voltajes por driver; `compensar` usa uno solo (déjalo apagado). |
| Mega: MPU-6050 | Módulo a 3.3 V, Mega a 5 V | No se usa en estas pruebas. Antes de conectarlo, convertidor de nivel I2C (sección 5c). |
| Corriente de bloqueo | Hoja: ≤ 0.65 A a 6 V (mi simulación suponía 1.0 A) | ~0.91 A a 8.4 V < 1.2 A del TB6612. Medirla (sección 6). |

## 14. Si algo falla

| Síntoma | Qué revisar |
|---|---|
| El monitor no muestra nada | Puerto `usbmodem` correcto. Cable USB con datos. Firmware compilado con los flags USB-CDC. |
| Ningún motor se mueve | STBY (GPIO8). Batería conectada. Pines en `config.h`. |
| `# AVISO ... trabado` | Rueda trabada, encoder desconectado, o zona muerta > 100. |
| `motivo=encoder_al_reves` | En x4, A/B al revés o motor invertido: `encinvertir <i> 1`. |
| `# AVISO se perdieron N renglones` | La compu no lee tan rápido: cierra otros programas, o usa `decimar <n>` o `periodo 25`. |
| `# AVISO watchdog` | A mano: `watchdog 10000`. Con el script: el cable USB. |
| `medida` siempre en 0 pero gira | Cable del encoder, pines en `config.h`, módulo con PSRAM octal (GPIO33–37). |
| `encoder x4` dice que falta el canal B | `enc_b` de alguna rueda en `config.h` es -1. |
| (Mega) El monitor muestra basura | Velocidad: el monitor debe ir a **500000** (`pio device monitor -e mega`). |
| (Mega) El script no contesta al abrir | La Mega se reinicia al abrir el puerto: usa `--placa mega` (espera 2 s) y no tengas el monitor abierto. |
| (Mega) `encoder x4` da `# ERROR` | Es normal: en la Mega usa `x2d` (dirección del encoder) o `x2`. |
| (Mega) `# AVISO se perdieron N renglones` | El enlace o el formateo no alcanzan: `decimar <n>`, `periodo 25`, o menos decimales en `telemetria_formato.cpp`. |
| (Mega) Encendí con baterías y no corrió la prueba | ¿`auto estado` dice armada? ¿El arranque fue por reset externo (botón, o abriste el monitor)? Apaga y enciende con las baterías, sin USB. |
| (Mega) `volcar` dice `no hay datos` | La prueba no llegó a empezar (¿se canceló por bytes en el puerto?) o es de otra placa. Mira el LED: lento = esperó, fijo = corrió. |
| (Mega) `volcar` dice `la prueba no termino` | Se cortó la energía a media prueba: solo salen los renglones confirmados. |
| (Mega) Los motores chillan | El PWM no está a 31 kHz: ¿se usó otro pin que no sea 5, 6 o 7? |
| La placa no contesta al script | Firmware cargado, `--puerto`, monitor de pio cerrado. |
| El robot se tuerce en `omni` | Primero en el aire: si ahí no se tuerce, es tracción. Si sí, revisa el sentido de cada rueda (Paso 7) y compara sus Ki. |
