# test_pid_motor: prueba del PID de velocidad con un motor real

Firmware y scripts para probar **una rueda** del robot VSS fuera del robot completo.
El firmware hace lo mismo que `robots_firmware/robot_camion`: mismo PID, misma
forma de contar pulsos y de calcular la velocidad, y mismo PWM. Pero en vez de
WiFi/UDP recibe comandos de texto por el puerto serial y te manda un renglón CSV
cada 25 ms.

Antes de empezar, lee [REPORTE_FIRMWARE.md](REPORTE_FIRMWARE.md). Ahí están las
diferencias que encontré entre el firmware, la PCB y lo que se supone del hardware.

```
test_pid_motor/
├── platformio.ini          placa ESP32-C6, core Arduino 3.x (pioarduino)
├── src/
│   ├── config.h            TODOS los datos de hardware (pines, ppr, límites)
│   ├── main.cpp            loop, modos de prueba, comandos, seguridad
│   ├── pid_vss.h/.cpp      el PID (= PID.h / PID.cpp) + banderas de corrección
│   ├── encoder_rueda.h     el encoder (= Encoder.hpp)
│   └── motor_rueda.h       el puente H (= Motor::begin / set_pwm)
├── tools/
│   ├── prueba_pid.py       corre las pruebas desde la compu y las analiza
│   ├── analisis.py         ajuste del modelo, sintonía, métricas, gráficas
│   ├── generar_ejemplo.py  CSV de ejemplo con tu simulador (sin placa)
│   └── ejemplos/           los CSV y gráficas de ejemplo
└── datos/                  aquí se guardan tus pruebas (se crea solo)
```

## 1. Qué hay que confirmar antes

Todo está en `src/config.h`, marcado con `TODO: CONFIRMAR`:

| Dato | Valor que puse | De dónde salió |
|---|---|---|
| Placa | ESP32-C6 | `sketch.yaml`. La PCB del repo es un ESP32-S3. |
| Pines de la rueda A | IN1=9, IN2=14, PWM=8, ENC=7 | `Constants.hpp`. No coinciden con la PCB. |
| Driver | TB6612FNG | La PCB. El firmware no lo dice. |
| Pin STBY | `-1` (no se usa) | El firmware no lo controla. |
| Batería | 7.4 V (2S) | La PCB. Solo es informativo. |
| Pulsos por vuelta | 294 | Tu hoja de datos. **El robot usa 826.** |

Y en `platformio.ini`: si tu placa se conecta por el USB nativo del C6 (sin chip
USB-serial), quita el `;` de las dos líneas `-DARDUINO_USB_...`. Si no lo haces,
no vas a ver nada en el monitor.

Para probar otra rueda, cambia `RUEDA_PRUEBA` en `config.h` (0 = A, 1 = B, 2 = C).

## 2. Instalar

**PlatformIO.** Si `pio` no está en tu terminal, usa la ruta completa
`~/.platformio/penv/bin/pio`. La primera compilación descarga la plataforma, el
compilador y el core de Arduino (varios cientos de MB, unos 2 minutos).

**Python** (para los scripts):

```bash
cd control_vsss2/test_pid_motor/tools
```

```bash
python3 -m venv .venv
```

```bash
source .venv/bin/activate
```

```bash
pip install -r requirements.txt
```

Para probar que el análisis funciona sin la placa:

```bash
python prueba_pid.py ejemplo
```

Esto genera tres CSV con tu simulador en `tools/ejemplos/` y los analiza. El
motor del ejemplo tiene valores conocidos (K = 0.0427 a 7.4 V, τ = 0.25 s, retardo
de 15 ms, zona muerta de 30), así que puedes ver si el análisis los recupera.

## 3. Compilar y subir

Desde `control_vsss2/test_pid_motor/`:

```bash
~/.platformio/penv/bin/pio run
```

```bash
~/.platformio/penv/bin/pio run -t upload
```

Para abrir el monitor serial y escribir comandos a mano:

```bash
~/.platformio/penv/bin/pio device monitor
```

Al prender debe salir `# LISTO test_pid_motor, rueda A` y un renglón `# CONFIG`.
Escribe `ayuda` para ver los comandos. Para salir del monitor: `Ctrl+C`.

> **Ojo con el watchdog si escribes a mano.** Si no llega ningún comando en 2 s,
> el motor se apaga. El script de Python manda `ping` solo, pero en el monitor
> tendrías que estar dando Enter. Para pruebas a mano escribe primero
> `watchdog 10000` (10 s).

## 4. Conexiones (rueda A)

```
ESP32-C6            TB6612FNG              Motor N20 con encoder
--------            ---------              ---------------------
GPIO 9  ─────────── AIN1
GPIO 14 ─────────── AIN2
GPIO 8  ─────────── PWMA
3.3 V   ─────────── VCC (lógica)
3.3 V   ─────────── STBY  (o un GPIO, ver PIN_STBY)
GND     ─────────── GND ─────────────────── GND del encoder
                    AO1 ─────────────────── M1 (motor +)
                    AO2 ─────────────────── M2 (motor −)
Batería 7.4 V ───── VM
GPIO 7  ◄────────────────────────────────── salida A del encoder (C1)
3.3 V   ─────────────────────────────────── VCC del encoder
```

- **Las tierras van juntas**: la batería, el driver, el ESP32 y el encoder.
- **Alimenta el encoder con 3.3 V.** Si lo alimentas con 5 V, su salida puede
  dar 5 V, y los pines del ESP32 no aguantan eso.
- Solo se usa **un** cable del encoder. El otro canal (C2) no se conecta: el
  firmware no lo usa.
- Si la rueda gira al revés de lo esperado, voltea los cables del motor (AO1/AO2).
  No importa para la prueba, pero en el robot sí.

## 5. Lista de seguridad antes de energizar

Revisa esto **cada vez**, antes de conectar la batería:

- [ ] Revisaste los pines en `config.h` contra tu placa real.
- [ ] Las tierras están unidas y el encoder va a 3.3 V.
- [ ] La batería está cargada pero no de más (2S: entre 7.4 y 8.4 V). Mídela.
- [ ] **La rueda está en el aire** (robot sobre un soporte o una caja) y nada la toca.
- [ ] No hay cables cerca de la rueda.
- [ ] El monitor o el script ya está abierto y sabes cómo parar: escribir `s`
      y Enter, o `Ctrl+C` en el script (en los dos casos se apaga el motor).
- [ ] Tienes a la mano cómo desconectar la batería rápido.
- [ ] `pwm_max` está en 180 o menos. Con 8.4 V, 180 equivale a ~5.9 V promedio,
      el nominal del motor. No lo subas hasta tener todo probado.

Al conectar la batería **con la placa ya prendida**, el motor no debe moverse.
Si se mueve antes de mandar cualquier comando, desconecta y revisa. Lo más
probable son los pines 8/9 de *strapping* (ver el reporte) o un pin equivocado.

## 6. Las pruebas, en orden

Todas las pruebas empiezan con 300 ms en reposo y terminan con 500 ms en reposo.
Cada una se guarda en `datos/` con fecha y hora, y al lado su gráfica `.png`.
Corre los comandos desde `control_vsss2/test_pid_motor/tools` con el `.venv` activado.

### Paso 0: ¿la placa contesta?

En el monitor: `config`. Debe salir `# CONFIG ...`.

### Paso 1: zona muerta (rueda en el aire)

Es la prueba más suave (el PWM sube poco a poco), así que va primero.

```bash
python prueba_pid.py zona
```

Sube el PWM de 2 en 2 cada 200 ms hasta que la rueda gire, la deja medio
segundo y luego baja hasta que se para. Te da dos números:

- **arranca con**: el PWM mínimo para que empiece a girar desde quieta.
- **se sostiene hasta**: el más bajo con el que sigue girando. Es aproximado,
  porque al bajar la inercia la mantiene girando un rato.

Se guarda en `datos/modelo_ultimo.json` y el simulador lo usa después.
Si sale `motor trabado` antes de arrancar, la zona muerta es mayor a 100.
Revisa que la rueda gire libre.

### Paso 2: revisar los pulsos por vuelta (rueda en el aire)

Esto resuelve la duda de 294 contra 826. Pon un pedazo de cinta en la rueda
como marca. Usa un PWM unos 30 arriba del "arranca con" del paso 1, para que
gire despacio pero seguro (por ejemplo, si arrancó con 50, usa 80).

```bash
python prueba_pid.py vueltas --n 10 --pwm 80
```

La rueda gira hasta contar 10 × 294 pulsos y se para. Cuenta cuántas vueltas dio:

- **10 vueltas** → 294 está bien.
- **~3.6 vueltas** → el bueno es 826 (o sea, el motor no es 1:42).
- Otra cosa → el ppr real es `pulsos / vueltas`. El script te lo calcula si le
  pasas `analizar <csv> --vueltas-reales N`.

Si el ppr no es 294, cámbialo en `config.h` o pásalo con `--ppr` en cada prueba.

### Paso 3: escalón en lazo abierto (primero en el aire)

```bash
python prueba_pid.py escalon --pwm 150
```

PWM fijo de 150 durante 3 s. El script ajusta el modelo
`y = K·PWM·(1 − e^(−(t−θ)/τ))` y te da:

- **K** (RPS por unidad de PWM), **τ** (qué tan lento responde) y **θ** (el retardo).
- La tabla de sintonía: Kp y Ki con tu fórmula (cancelación polo-cero, la misma
  `tune_pi_pole_cancellation` de tu simulador) y con SIMC. Cada una se simula
  con tu simulador y te dice si **satura el PWM**.

Repite con `--pwm 100` y `--pwm 180`. Si K cambia mucho entre una y otra, es la
zona muerta o la fricción: el motor no es perfectamente lineal.

El modelo se guarda en `datos/modelo_ultimo.json` y lo usa el paso 4.

Los valores de θ y τ ya traen incluido el filtro del encoder (alpha = 0.3),
porque ajustamos lo mismo que ve el PID. Eso es lo que quieres para sintonizar.

### Paso 4: PID en lazo cerrado (primero en el aire)

```bash
python prueba_pid.py pid --kp 28.9 --ki 115.5 --t1 6 --t2 3
```

Pide 6 RPS por 3 s y luego 3 RPS por 3 s. Te da, para cada escalón y comparado
con lo que predice tu simulador con el K, τ y θ medidos:

- sobrepaso, tiempo de subida (10–90 %), tiempo de establecimiento (2 %),
- error en estado estable, IAE y variación total del PWM.

La gráfica tiene tres paneles: velocidad (real contra simulador), PWM (real
contra simulador) y los términos P e I reales.

**Comparar el firmware original contra el corregido:**

```bash
python prueba_pid.py pid --t1 6 --t2 3
```

```bash
python prueba_pid.py pid --t1 6 --t2 3 --fix-clamp
```

```bash
python prueba_pid.py pid --t1 6 --t2 3 --reset --umbral 0.1
```

```bash
python prueba_pid.py pid --t1 6 --t2 3 --reset --umbral 0.1 --fix-reset
```

- El primero es el original: en el primer ciclo sale PWM 0 por el error 1.
  En la gráfica es un solo ciclo de 25 ms, así que fíjate en el CSV.
- El segundo corrige el error 1.
- El tercero prende `reset_within_threshold` tal cual. Deberías ver los
  "serruchos" de tu escenario 4 y `resets_pid` mayor a 0 al final.
- El cuarto lo corrige: dentro del umbral solo deja de integrar, no resetea.

**Lo que corre hoy en el robot** (Kp 10, Ki 360, sin `max_output`):

```bash
python prueba_pid.py pid --robot --ppr 826 --pwm-max 255 --t1 2 --t2 1
```

Ojo: con 826 la rueda gira ~2.8 veces más rápido de lo que dice el target, si
294 es lo correcto. Por eso aquí uso targets bajos. Haz esta prueba solo
después de que todo lo demás funcione.

### Paso 5: en el piso

Cuando todo funcione en el aire, repite los pasos 3 y 4 con el robot en el piso,
para que la rueda cargue el peso del robot. Con una sola rueda empujando, el
robot va a girar o arrastrarse:

- Despeja el área y usa pruebas cortas: `--ms 1500`, o `--ms1 1500 --ms2 1500`.
- Empieza con targets bajos (`--t1 3 --t2 1.5`).
- Ten una mano lista para levantarlo, y `Ctrl+C`.

Compara K y τ del piso contra los del aire. Lo normal es que en el piso τ salga
más grande (más inercia) y K un poco más chico (más fricción).

## 7. Comandos del monitor serial

| Comando | Qué hace |
|---|---|
| `escalon <pwm> [ms]` | Lazo abierto: PWM fijo (ej. `escalon 150`) |
| `zona [paso] [ms]` | Barrido de zona muerta |
| `pid <t1> [t2] [ms1] [ms2]` | Lazo cerrado, targets en RPS (ej. `pid 6 3`) |
| `vueltas <n> [pwm]` | Gira hasta contar n × ppr pulsos |
| `alto`, `stop` o `s` | **PWM = 0 inmediatamente** |
| `kp`, `ki`, `kd <v>` o `ganancias <kp> <ki> <kd>` | Ganancias |
| `maxout <v>` | `max_output` del PID (0 = sin límite, como el robot) |
| `minout <v>`, `umbral <v>` | `min_output`, `error_threshold` (RPS) |
| `reset 0/1` | `reset_within_threshold` |
| `fixclamp 0/1`, `fixreset 0/1` | Correcciones de los errores 1 y 2 |
| `unadir 0/1` | `one_direction_only` (el robot lo tiene en 1) |
| `robot` | Carga la config de hoy del robot |
| `defecto` | Regresa todo a los valores de `config.h` |
| `pwmmax <v>` | Tope de seguridad del PWM (1–255, por defecto 180) |
| `ppr <v>`, `alpha <v>` | Pulsos por vuelta y filtro del encoder |
| `watchdog <ms>` | Tiempo sin comandos antes de apagar (200–30000) |
| `config`, `ping`, `ayuda` | Ver config, mantener vivo, ayuda |

Los ajustes solo se pueden cambiar con el motor parado. Durante una prueba
solo se aceptan `alto`, `ping`, `config` y `ayuda`.

**Valores por defecto:** Kp = 28.9, Ki = 115.5, Kd = 0, `max_output` = 180
(igual al tope del PWM, para que el anti-windup funcione), `one_direction_only`
= 1, los dos errores **sin corregir**. Con `maxout 0` (o `robot`) te quedas sin
anti-windup, igual que en el robot.

## 8. Seguridad que trae el firmware

- **Arranca en PWM = 0.** Lo primero que hace `setup()` es poner en bajo los
  pines de las tres ruedas, no solo la que se prueba.
- **Tope de PWM** (`pwmmax`, 180 por defecto, nunca más de 255).
- **Watchdog:** si no llega nada en 2 s durante una prueba, PWM = 0.
- **Motor trabado:** si |PWM| ≥ 100 por más de 300 ms sin pulsos, PWM = 0 y
  aviso `# AVISO motor trabado`. Puede ser la rueda trabada o el cable del
  encoder suelto.
- Toda prueba tiene un final. Al terminar, por cualquier motivo, PWM = 0.

## 9. Formato del CSV

```
tiempo_ms,modo,target_rps,pulsos,rps_medida,pwm,p,i,d
```

- `tiempo_ms`: desde que empezó la prueba.
- `pulsos`: pulsos contados desde el renglón anterior (~25 ms).
- `rps_medida`: la velocidad filtrada, lo mismo que ve el PID.
- `pwm`: lo que de verdad le llega al motor, con signo, ya limitado.
- `p`, `i`, `d`: los términos del PID en ese ciclo (0 en lazo abierto).

Los renglones que empiezan con `#` son mensajes: `# CONFIG` (la configuración
completa), `# INICIO`, `# FIN motivo=...`, `# AVISO`, `# ZONA`, `# VUELTAS`.
El análisis los usa, así que no los borres del CSV.

## 10. Si algo falla

| Síntoma | Qué revisar |
|---|---|
| El monitor no muestra nada | Baudios en 115200. Si tu placa usa el USB nativo, las banderas USB de `platformio.ini`. |
| El motor no se mueve | STBY del TB6612 en alto (o `PIN_STBY`). Batería conectada. Pines. |
| `# AVISO motor trabado` | La rueda está trabada, el encoder está desconectado, o la zona muerta es mayor a 100. |
| `# AVISO watchdog` | En el monitor a mano: usa `watchdog 10000`. Con el script, revisa el cable USB. |
| `rps_medida` siempre en 0 pero gira | El cable del encoder, el pin `enc` en `config.h`, la alimentación del encoder. |
| La segunda compilación da `IncompatiblePlatform` | Usaste una versión de pioarduino anterior a 55.03.313. Ver `platformio.ini`. |
| El script dice "La placa no contesta" | El firmware cargado, el puerto (`--puerto`), que el monitor de pio esté cerrado. |
