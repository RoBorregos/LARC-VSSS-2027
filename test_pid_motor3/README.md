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
├── platformio.ini            esp32s3 (la placa), native (pruebas en la compu), sim (simulador)
├── src/                      el firmware de la placa. Los marcados con * también se
│   │                         compilan en la compu para el simulador (sin cambiarles nada)
│   ├── config.h *            TODOS los datos que no sabemos seguro (// TODO: CONFIRMAR)
│   ├── main.cpp              crea 3 ruedas y arranca los núcleos; nada de hardware
│   ├── nucleos.h/.cpp        tarea de control (núcleo 1) y tarea serial (núcleo 0)
│   ├── planificador.h/.cpp * qué toca en cada tick de 5 ms (encoder, comandos, control)
│   ├── pruebas.h/.cpp *      qué hace cada prueba en cada ciclo, seguridad global
│   ├── comandos.h/.cpp *     interpreta los comandos de texto
│   ├── telemetria.h/.cpp     la cola de salida hacia el núcleo 0
│   ├── telemetria_formato.cpp *  renglones CSV y mensajes '#' (el texto exacto)
│   ├── hw_encoder.h/.cpp     PCNT de la S3 (x1/x2/x4)
│   ├── hw_puente.h/.cpp      TB6612: IN1, IN2, PWM (LEDC) y STBY
│   └── bateria_adc.h/.cpp    lectura del ADC (si un día la PCB trae divisor)
├── lib/control/src/control/  lo que NO toca hardware: compila en la placa Y en la compu
│   ├── pid.h/.cpp            el PID (= PID.cpp) + fixclamp, fixreset, fixunadir
│   ├── encoder.h/.cpp        pulsos → RPS, signo, filtro (= Encoder.hpp)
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
│   ├── test_pid/  test_cinematica/  test_medicion/  test_rueda/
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
  USB ─ CP2102N ─┤ tarea serial (prioridad 5)              │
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
| Placa | ESP32-S3 (`esp32-s3-devkitc-1`, 4 MB) | La PCB (ESP32-S3-WROOM-1U). Antes decía C6. |
| Variante del módulo | sin PSRAM octal | Si es **R8** (PSRAM octal), GPIO35/36/37 no se pueden usar y se pierden los encoders de B y C. |
| Pines de las ruedas | ver [tabla](#5-conexiones-de-la-pcb) | El esquemático de la PCB (V1 y V2_1 iguales). |
| STBY | IO7, compartido por los dos TB6612 | La PCB. El firmware lo prende al empezar cada prueba y lo apaga en `alto`. |
| Pulsos por vuelta | 294 (x1) | 7 PPR × 42 de la hoja. **El robot usa 826.** Ver Paso 2. |
| Batería | 7.4 V supuesto | 2S. La PCB **no** tiene divisor para medirla: usa `bateria <V>`. |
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

Al prender sale `# LISTO test_pid_motor (ESP32-S3, 3 ruedas)`, un `# CONFIG` y un
`# AJUSTES`. Escribe `ayuda` para ver los comandos. `Ctrl+C` cierra el monitor.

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
pines de la PCB. Eso sigue necesitando la placa.

Dos cosas que el simulador ya enseñó:

- **Un motor al revés no se ve en x1.** El signo sale del PWM, así que el CSV se ve
  perfecto aunque la rueda gire al revés (`test_reversed_motor_invisible_in_x1`). Por eso
  el Paso 7 revisa cada rueda a ojo con `rueda <i>`.
- **En x1, al soltar una rueda que iba hacia atrás, la medida brinca a "+".** Con PWM 0
  el signo es "+" (como el robot), y la rueda sigue girando hacia atrás mientras se
  frena. En `secuencia` se ve como un pico positivo después de cada tramo negativo.
  `--signocero` (`signocero 1`) conserva el último signo y el pico desaparece.

## 5. Conexiones de la PCB

Del esquemático (ESP32-S3-WROOM-1U). Las ruedas van en el orden de `robot.py`:

| Rueda | Lugar (ángulo) | IN1 | IN2 | PWM | Encoder A | Encoder B |
|---|---|---|---|---|---|---|
| 0 = A | izquierda (90°) | IO1 | IO2 | IO3 | IO14 | IO21 |
| 1 = B | atrás (180°) | IO4 | IO5 | IO6 | IO35 | IO36 |
| 2 = C | derecha (270°) | IO12 | IO11 | IO10 | IO39 | IO37 |

- STBY de los dos TB6612: **IO7**. El TB6612 tiene pull-down interno en STBY: mientras la
  ESP32 arranca (pin flotando), los motores quedan apagados. Uno de los dos TB6612 deja
  su canal B sin usar.
- I2C (MPU6050, externo, por el conector U14): SDA IO8, SCL IO9. Esta prueba no lo usa.
- Los encoders van a 3.3 V en la PCB, así que sus salidas no pasan de 3.3 V.
- Los dos canales de cada encoder están cableados: **x4 es posible** sin soldar nada.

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

La placa no puede medir la batería (no hay divisor en la PCB). Mídela con el
multímetro antes de cada sesión y díselo: `bateria 8.1`. Va en la columna `vbat` de
cada renglón, así puedes comparar pruebas de días distintos. La simulación da: las
mismas ganancias se establecen en 1.02 s a 6 V y en 0.70 s a 8.4 V.

**Compensación** (apagada por defecto): `compensar 1` multiplica el PWM por
`vnom / max(vbat, vpiso)` = 6.0 / 8.1 = 0.74. Así el PID ve el mismo motor que
cuando se sintonizó (a 6 V), con la batería llena o vacía. `vpiso` (6 V) evita que
una lectura mala, o una batería muerta, suba el PWM: el factor nunca pasa de 1. Marca
la bandera 16 (`COMPENSATED`).

### Paso 6: encoder x2/x4 y periodo de 10 ms

```
encoder x4
pid 6 3
```

| Modo | Cuentas por vuelta | 1 cuenta en 10 ms | Dirección |
|---|---|---|---|
| x1 (el robot) | 294 | 0.340 RPS | del PWM |
| x2 | 588 | 0.170 RPS | del PWM |
| x4 | 1176 | 0.085 RPS | **del encoder** |

La columna `dir` de `# AJUSTES` dice de dónde sale el signo (`pwm` o `encoder`). En x4,
si A/B están al revés, el PID empuja, la rueda "va para atrás" y el PID empuja más: el
firmware lo detecta en 150 ms y para (`motivo=encoder_al_reves`, bandera 64). Arréglalo
con `encinvertir <i> 1`.

`periodo 10` corre el control cada 10 ms (por defecto 25). Con x1 avisa: en la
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
| `encoder x1\|x2\|x4` | Modo de conteo (x4 = dirección del encoder) |
| `periodo 10\|25` | Periodo de control en ms |
| `freno 0\|1` | Con PWM 0: libre (IN1=IN2=L, como el robot) o freno (IN1=IN2=H) |
| `despues <ms>` | Reposo al final de cada prueba (100–10000, por defecto 500) |
| `watchdog <ms>` | Tiempo sin comandos antes de apagar (200–30000) |
| `ruedaprueba <i>` | Qué rueda usan las pruebas de una rueda |
| `invertir <i> 0\|1` | El motor i está montado al revés (cambia IN1/IN2) |
| `encinvertir <i> 0\|1` | A/B del encoder i al revés (solo x4) |
| `omnimax <rps>` | RPS máximas por rueda al escalar en `omni` (por defecto 4) |
| `signocero 0\|1` | Con PWM 0: signo "+" como el robot (0) o el último signo (1) |
| `pasocero 0\|1` | Pasar por 0 antes de invertir sin canal B (por defecto 1) |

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
usan 921600. El CP2102N de la PCB lo aguanta sin problema.

## 13. Discrepancias que siguen abiertas

| Qué | Lo que hay | Qué hice |
|---|---|---|
| Placa | `sketch.yaml` del robot dice ESP32-C6; la PCB es S3 | Este firmware es S3. Revisar el del robot. |
| Pulsos por vuelta | Hoja: 7 × 42 = **294**. `robot_camion/Constants.hpp:5`: `ENCODER_RESOLUTION = 826.0f`, sin explicación (826 = 7 × 118, como si la caja fuera 1:118) | 294 por defecto. El Paso 2 lo resuelve. |
| RPM máximas | Hoja: 530 RPM a 6 V. `robot.py`: `MAX_RPM = 440` | Copio 440 en la cinemática, para que el firmware dé lo mismo que el simulador. Con 530, todas las velocidades máximas suben ×1.20. |
| Radios | `robot.py` pregunta por qué R = 0.026 y L = 0.0375 + 0.0025/2 | Copiados tal cual. Pendiente medirlos en el robot / CAD. |
| Ángulos | (90, 180, 270), "¿son los del robot real?" | Copiados. Emi está cambiando el CAD: si cambian, regenerar casos (sección 4). |
| Regulador | Dijiste AP63205; la PCB tiene un MINI-360 (5 V) y un SGM2212-3.3 | Nada; confirmar cuál va. |
| IMU | MPU6050 no está en la PCB: va por el conector I2C U14 | Pines en `config.h`, sin usar. |
| Batería | No hay divisor en la PCB | `bateria <V>` a mano. `PIN_BATTERY_ADC = -1`. |
| PSRAM | Un módulo R8 (PSRAM octal) usa GPIO35–37 | Si es R8, los encoders de B y C no funcionan. Confirmar el módulo. |
| Corriente de bloqueo | Hoja: ≤ 0.65 A a 6 V (mi simulación suponía 1.0 A) | ~0.91 A a 8.4 V < 1.2 A del TB6612. Medirla (sección 6). |

## 14. Si algo falla

| Síntoma | Qué revisar |
|---|---|
| El monitor no muestra nada | 921600 baudios (`monitor_speed`). Cable USB con datos. |
| Ningún motor se mueve | STBY (IO7). Batería conectada. Pines en `config.h`. |
| `# AVISO ... trabado` | Rueda trabada, encoder desconectado, o zona muerta > 100. |
| `motivo=encoder_al_reves` | En x4, A/B al revés o motor invertido: `encinvertir <i> 1`. |
| `# AVISO se perdieron N renglones` | La compu no lee tan rápido: cierra otros programas, o usa `periodo 25`. |
| `# AVISO watchdog` | A mano: `watchdog 10000`. Con el script: el cable USB. |
| `medida` siempre en 0 pero gira | Cable del encoder, pines en `config.h`, módulo R8 (GPIO35–37). |
| `encoder x4` dice que falta el canal B | `enc_b` de alguna rueda en `config.h` es -1. |
| La placa no contesta al script | Firmware cargado, `--puerto`, monitor de pio cerrado. |
| El robot se tuerce en `omni` | Primero en el aire: si ahí no se tuerce, es tracción. Si sí, revisa el sentido de cada rueda (Paso 7) y compara sus Ki. |
