# Reporte: firmware `robot_camion` vs. simulador

Revisé `robots_firmware/robot_camion/` (todos los archivos) y `control_vsss2/simultator_motor.py`.
Las referencias van como `archivo:línea`.

> **Actualización (2026-12-07).** Este reporte describe el firmware del **robot**
> (`robot_camion`), que sigue diciendo ESP32-C6. `test_pid_motor` ya **no** es C6: ahora
> compila para la ESP32-S3 con los pines de la PCB (README, sección 5), así que lo de
> los pines 8/9 de *strapping* del C6 ya no aplica a esta prueba. Lo del 826 y el
> anti-windup sigue igual en el robot.

## 0. Cosas que no coinciden con lo que me dijiste

| Lo que me dijiste | Lo que encontré |
|---|---|
| El simulador está en `control_sim/pid_vss_mvp.py` | No existe `control_sim/`. El simulador está en `control_vsss2/simultator_motor.py` (con el typo "simultator"). Tiene `tune_pi_pole_cancellation`, `PIDController` y `MotorPlant`, así que es el mismo que describes. |
| Hay una matriz de pruebas `pruebas_pid.py` | No está en el repo ni en tu carpeta de usuario. Solo aparece mencionada en un comentario (`simultator_motor.py:47`). |
| Placa: Arduino o ESP32-S3-Mini | `sketch.yaml:3` dice `esp32:esp32:esp32c6` → **ESP32-C6**. Ojo: la PCB de `electronics/` usa un **ESP32-S3-WROOM-1U** con otros pines (ver sección 7). |
| Encoder: 294 pulsos por vuelta de rueda en ×1 | El firmware usa `ENCODER_RESOLUTION = 826` (`Constants.hpp:5`). 826 = 7 × 118, como si fuera un motor 1:118. Ver sección 2. |

## 1. Placa, framework y pines

- **Placa:** ESP32-C6 (`sketch.yaml:3`).
- **Framework:** Arduino-ESP32 **versión 3.x**. Se nota porque usa `ledcAttach()` (`Motor.hpp:43`) y el driver nuevo de PCNT `driver/pulse_cnt.h` (`Encoder.hpp:4`). Eso no compila con el core 2.x.
- **Driver:** el firmware no lo dice. La PCB usa **TB6612FNG**, y la lógica de `set_pwm` (IN1/IN2 + PWM) es la de ese driver.
- **Alimentación:** el firmware no la dice. La PCB marca **7.4 V** (LiPo 2S). Tu simulador asume 6 V (`simultator_motor.py:33`, marcado como SUPUESTO).

Pines (`Constants.hpp:9-22`):

| Rueda | Objeto en el .ino | IN1 | IN2 | PWM | Encoder |
|---|---|---|---|---|---|
| A | `motorLeft` | 9 | 14 | 8 | 7 |
| B | `motorBack` | 19 | 18 | 20 | 6 |
| C | `motorRight` | 2 | 1 | 0 | 5 |

- El pin 15 se usa como LED: se pone en alto en `robot_camion.ino:40-41` y parpadea cada segundo (`:76-81`).
- No hay pin de **STBY** del TB6612 en el firmware. Si en tu placa STBY va a un GPIO, el motor no se mueve hasta que ese pin esté en alto.
- Cada motor tiene **un solo cable de encoder** (`ENCA/ENCB/ENCC` son "el encoder del motor A/B/C", no los canales A/B de un mismo encoder). Por eso no se puede hacer ×4.
- En el ESP32-C6, los GPIO 8 y 9 (PWM e IN1 de la rueda A) son pines de *strapping*. Mientras la placa arranca, antes de que corra tu código, su estado no lo controla el firmware. Si la rueda A da un brinco al prender, ese es el motivo.

## 2. Cómo cuenta pulsos y cómo calcula `current_rps` (`Encoder.hpp`)

- Usa el contador de hardware PCNT. `pcnt_channel_set_edge_action(..., INCREASE, HOLD)` (`:47-51`) suma en el flanco de **subida** y no hace nada en el de bajada. Es **×1** de un solo canal.
- Filtro anti-rebote de 5 µs (`:53-57`).
- `update()` (`:70-98`) lee la cuenta, la borra y calcula:
  `rpm = pulsos·60 / (ppr · dt)`, le pone el signo de `direction_`, la pasa por un filtro exponencial con `alpha = 0.3` (`:24`, `:93-95`) y la divide entre 60 → `final_rps`.
- **El signo no sale del encoder**: lo pone `set_direction()` según el signo del PWM que se manda (`Motor.hpp:66`).
- `Motor::tick()` llama a `update()` cada **10 ms** (`Motor.hpp:56-62`), no cada 25 ms. El PID lee el último valor, que puede tener hasta 10 ms de antigüedad.

**El problema del 826.** Si tu motor de verdad da 294 pulsos por vuelta de rueda (7 × 42 × 1), el firmware divide entre 826 y ve solo **0.36 veces** la velocidad real. Eso trae tres problemas:

1. La rueda gira **2.8 veces más rápido** de lo que pide ROS (hasta que satura).
2. A 6 V la rueda llega a ~8.8 RPS reales, que el firmware lee como ~3.1 "RPS". Cualquier target mayor a ~3–4 RPS es inalcanzable: el PWM se queda pegado en 255.
3. Las ganancias "reales" (en RPS de verdad) son 0.36 veces las escritas: Kp ≈ 3.6 y Ki ≈ 128 / 89 / 75.

No sé cuál es el valor correcto: puede que tu hoja de datos o la constante estén mal. Por eso el firmware de prueba trae un comando `vueltas` para medirlo (ver README).

## 3. Cómo usa `Motor.hpp` el PID

`Motor::move()` (`Motor.hpp:82-104`):

- **El error está en RPS:** `error = new_rps - enc.get_rps()` (`:91`). ROS manda RPM y el .ino divide entre 60 (`robot_camion.ino:86-88`).
- **Target ≈ 0:** si `|new_rps| <= 0.01`, pone PWM 0 y llama a `PID::reset` (`:83-87`).
- **Dirección:** `one_direction_only = true` (`:36`) y `accept_type` según el signo del target (`:94-95`). Si el target es positivo y el PID quiere un PWM negativo, lo corta a 0.
- **Rango del PWM:** el PID **no tiene límite**. `max_output` nunca se asigna, así que queda en 0.0 (`PID.h:41`), que en `PID.cpp` significa "sin límite". El único límite es el `clamp` a ±255 dentro de `set_pwm` (`Motor.hpp:65`).
- **PWM:** 20 kHz, 8 bits (`Motor.hpp:16-17`). `set_pwm` recibe un `int`, así que la salida se trunca. Positivo → IN1=H, IN2=L; negativo → IN1=L, IN2=H; cero → los dos en L (rueda libre). `brake()` pone los dos en H (freno en corto).
- **`reset_within_threshold`:** **no está activo**. Queda en `false` por defecto (`PID.h:62`) y `Motor` no lo cambia. Además, `error_threshold = 0.0` (`Motor.hpp:37`).

## 4. ¿El target se escribe cada ciclo o solo cuando llega UDP?

**Cada ciclo.** Cada 25 ms el .ino llama a `move(left_rps)` (`robot_camion.ino:102-114`) y `move()` escribe `pid.target` y `pid.error` (`Motor.hpp:91-92`). Los valores salen de `cmd`, que solo cambia cuando llega un paquete (`Communication.hpp:109-123`). Si no llega nada, se reusa el último.

Tu simulador asume justo esto (`simultator_motor.py:270-278`), así que está bien. Además, el detalle de que `reset()` borre el target no hace daño en el robot, porque se vuelve a escribir 25 ms después.

**Ojo de seguridad:** no hay timeout. Si la PC deja de mandar paquetes, el robot sigue con el último comando para siempre. `udpReceiveCmd` regresa `newPacket`, pero el .ino lo ignora (`robot_camion.ino:84`).

## 5. Ganancias reales (`robot_camion.ino:50-52`)

| Rueda | Kp | Ki | Kd |
|---|---|---|---|
| Left (A) | 10 | 360 | 0 |
| Right (C) | 10 | 250 | 0 |
| Back (B) | 10 | 210 | 0 |

Tu sintonía es Kp ≈ 28.9, Ki ≈ 115.5. Pero ojo: las del robot están en las unidades del 826. Si 294 es lo correcto, en RPS reales equivalen a Kp ≈ 3.6 y Ki ≈ 128 / 89 / 75.

## 6. Los dos errores de `PID.cpp`

### Error 1: clamp de `first_run` → **confirmado en el código, pero hoy no afecta al robot**

`PID.cpp:59-60`:
```cpp
if (pid.max_output > 0.0) {
    pid.output = clamp(initial_output, -pid.max_output, pid.min_output);
```
El límite de arriba es `min_output`, cuando debería ser `max_output`. Con `min_output = 0`, cualquier salida positiva del primer ciclo sale en 0.

**En el robot no pasa**, porque `max_output` vale 0 (sección 3). El `if` de la línea 59 es falso, entra al `else` de la línea 62 (`pid.output = initial_output`) y el primer ciclo sale como `Kp·error`, sin límite. En tu simulador **sí** pasa, porque ahí usas `max_output = 255` (`simultator_motor.py:629`). El error aparecería en el robot en cuanto alguien le ponga `max_output`.

### Error 2: `reset_within_threshold` → **confirmado en el código, pero hoy está apagado en el robot**

`PID.cpp:116-117`:
```cpp
if (pid.reset_within_threshold && (fabs(pid.error) < pid.error_threshold)) {
    reset(pid);
```
Basta un ciclo dentro del umbral para que `reset()` (`PID.cpp:34-42`) borre el integral, la salida, el error y el target, y vuelva a poner `first_run`. En un lazo de velocidad, ese ciclo sale con PWM 0, el siguiente solo con P, y el integral empieza desde cero. Es justo lo que muestra tu escenario 4.

En el robot no se activa por dos razones: la bandera está en `false` y, aunque estuviera en `true`, `error_threshold = 0` haría que `fabs(error) < 0` nunca se cumpla.

## 7. Otras cosas que vi

1. **El anti-windup está apagado en el robot.** Como `max_output = 0`, el bloque de `PID.cpp:78-86` nunca corre. Si el PWM se satura en 255 (lo cual es fácil con el problema del 826), el integral sigue creciendo sin límite. Con Ki = 360, cuando el target baja, el PWM tarda mucho en bajar → sobrepaso grande. Para mí es el problema más importante que puede estar afectando hoy al robot.
2. **El recorte de `one_direction_only` tampoco frena el integral** (`PID.cpp:111-114`). Si el PID quiere PWM negativo y se corta a 0, el integral se sigue descargando.
3. **Serial a 9600 baudios** (`robot_camion.ino:38`). `print_debug` manda unos 110 caracteres cada 100 ms (`:116-122`), y 9600 baudios solo aguanta ~96 caracteres cada 100 ms. Lo más probable es que `Serial.print` se quede esperando y estire el periodo de 25 ms. Hay que medirlo, pero es muy probable.
4. **`#include "pid.h"` en minúsculas** (`PID.cpp:26`), y el archivo se llama `PID.h`. En macOS y Windows compila. En Linux (por ejemplo en el Docker de ROS) no.
5. **El filtro del encoder agrega retardo.** Con `alpha = 0.3` cada 10 ms, la constante de tiempo del filtro es ≈ 28 ms. Súmale hasta 10 ms de antigüedad de la lectura. Tu simulador mide en ventanas de 25 ms sin filtro, así que el robot "ve" la velocidad más tarde de lo que modela el simulador.
6. `SAMPLING_TIME` (`Constants.hpp:6`), `lastWakeTime` (`.ino:55`) y `robotData` (`functions.hpp`) no se usan.
7. La contraseña del WiFi está escrita en `Config.hpp:4-5`, y el repo es de GitHub.
8. **La PCB no coincide con el firmware.** En `electronics/` la placa es un ESP32-S3-WROOM-1U con STBY=IO7, PWMA=IO3, AIN1=IO1 y AIN2=IO2. En el firmware el GPIO 7 es un encoder. Supongo que el robot que tienes ahora usa otra placa (con C6). Hay que confirmarlo antes de conectar.

## 8. Simulador vs. firmware

| Tema | Simulador | Firmware | Qué cambia |
|---|---|---|---|
| `max_output` | 255 | 0 (sin límite) | En el sim el anti-windup funciona y el error 1 aparece. En el robot, al revés. |
| Pulsos por vuelta | 294 | 826 | Ver sección 2 |
| Medición | ventana de 25 ms, sin filtro | ventanas de 10 ms + filtro exponencial 0.3 + lectura con hasta 10 ms de retraso | El robot tiene más retardo |
| `one_direction_only` | `False` (por defecto) | `True` | No cambia mucho con targets positivos |
| Target = 0 | no está modelado | PWM 0 + `reset()` | — |
| Voltaje | 6 V (supuesto) | 7.4 V según la PCB | K real ≈ 1.2–1.4 veces mayor |
| Ganancias | 28.9 / 115.5 / 0 | 10 / 360,250,210 / 0 | — |
| PWM | `float` | `int` (truncado) | menos de 1 PWM, despreciable |

El firmware de prueba replica la lógica del robot, pero arranca con `max_output = PWM máximo` para que las banderas de los dos errores sirvan de algo. Con el comando `robot` cargas la configuración tal cual corre hoy en el robot (`max_output = 0`, Kp = 10, Ki = 360).

## 9. Arduino Mega 2560 (ambiente `mega`, 2026-12-10)

`test_pid_motor3` ahora también compila para una Arduino Mega 2560 (`pio run -e mega`), con la
tabla de pines y el procedimiento de prueba en el README (sección 5c). Esto es lo que cambió y
lo que hay que vigilar.

**Pines (5 V):** motor 1 = IN1 22, IN2 23, PWM 5, A 2, B 30; motor 2 = 24, 25, 6, 3, 31; motor 3 =
26, 27, 7, 18, 32; STBY 28 (compartido por los dos TB6612); I2C 20/21. El driver 1 va a 7.4 V y el
driver 2 a 6 V (solo documentación: el firmware usa un único voltaje de batería).

**Lo específico de ESP32 y cómo se reemplazó** (la lógica de `lib/control`, los comandos, el
planificador y el CSV no cambiaron):

| ESP32 | Mega |
|---|---|
| `ledcAttach` / `ledcWrite` | `analogWrite` (8 bits, igual que el duty del firmware) y Timer3/Timer4 a ~31 kHz |
| PCNT (`driver/pulse_cnt.h`) | ISR en INT4, INT5, INT3 (pines 2, 3, 18) con `CHANGE`; B por registro de puerto |
| FreeRTOS: 2 tareas, colas, `esp_timer` | un bucle (`cores::poll()`), buffer circular y 3 renglones |
| `snprintf` con `%f` | `-Wl,-u,vfprintf -lprintf_flt -lm` (mismas cifras que en ESP32) |
| strings en flash por defecto | `TELEMETRY_TEXT` + `PSTR` (los mensajes suman ~10 KB y la RAM es de 8 KB) |
| `<cstdint>`, `<cmath>`... | `compat_avr/` (avr-gcc no trae la librería de C++) |
| 921600 baudios | 500000 (0 % de error a 16 MHz) |

**Cambios en lo compartido:**
- Modo nuevo `x2d` en `lib/control` (cuenta ambos flancos de A y toma la dirección de B: 588 por
  vuelta, con signo). `x4` no existe en la Mega. El simulador también lo acepta.
- `VoltageSource::ADC` se llama ahora `Adc`: `avr/io.h` define `ADC` como macro.
- `WHEEL_PINS` es `inline constexpr` (una sola copia en RAM).

**Resultado de compilar:** RAM 3.8 KB de 8 KB (46 %), flash 55 KB de 248 KB (22 %), sin warnings. Pasan
`pio run -e esp32s3`, `-e esp32`, `-e sim` y `pio test -e native` (nuevo `test_mega`).

**Lo que NO está verificado (necesita el robot):**
1. La ISR y los timers reales: el código compila y la lógica de flancos está probada en la compu,
   pero no la corrí en la placa.
2. El tiempo de formatear un renglón de tres ruedas (estimo 2–3 ms por el `printf` de floats en AVR).
   Ocurre entre ticks, y el PID usa el `dt` medido, pero el periodo de control puede oscilar.
3. 500000 baudios: alcanza (~16 kB/s de ~50 kB/s), pero depende del puente USB de la placa.
4. La ISR no tiene filtro de ruido como el PCNT (5 µs): con cables largos pueden colarse flancos falsos.
5. Un `printf` con `%d` y un `long` falla en AVR (`int` = 16 bits). Se revisó con
   `-DTELEMETRY_CHECK_FORMATS` (ver README) sin warnings, pero hay que repetirlo al agregar mensajes.

