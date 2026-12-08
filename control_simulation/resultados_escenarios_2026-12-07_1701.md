# Resultados de escenarios del PID de velocidad (VSS)

Generado por `pid_vss_escenarios.py` el 2026-12-07 17:01. Base: `simulador_motor_pid.py` (sin modificar).

Ganancias: Kp = 28.87, Ki = 115.47, Kd = 0, lazo de 25 ms, PWM ±255. K = 0.0346 RPS/PWM a 6 V, τ = 0.25 s.

Comprobación: sin efectos nuevos la simulación es idéntica bit por bit (sin efectos y con batería ideal de 6 V).


## Supuestos

- Planta realista del base: zona muerta 30 PWM, fricción 10 PWM, ruido 0.02 RPS, encoder 294 pulsos/vuelta (x1), semilla 7.

- Batería: K_real = K_6V × V_bat/6. La zona muerta es un voltaje (0.71 V), así que en PWM vale 30×6/V_bat. La fricción es un par y no cambia.

- Caída al arrancar: resistencia interna equivalente 0.3 Ω (batería + cables + switch, pesimista), 2 motores arrancando juntos, corriente de bloqueo 1.0 A a 6 V (supuesto: hay que medirla). Además, una caída severa supuesta: 7.4 V que caen 1.5 V al arrancar y se recuperan con τ = 100 ms (prueba de esfuerzo).

- Descarga de 8.4 a 7.0 V en 10 s: lineal y exagerada a propósito (una LiPo real tarda minutos); sirve como prueba de esfuerzo.

- Modo freno: short brake, bornes en corto; frena con la τ = 0.25 s normal (es lo que ya hacía MotorPlant). Modo libre: salidas en alta impedancia; sin par eléctrico, solo la parte mecánica: τ·dv/dt = −0.2·v − K·F·signo(v). 0.2 = fracción del amortiguamiento que es mecánica (supuesto). Solo aplica cuando |PWM| < 0.5 (el registro de 8 bits queda en 0).

- Retardo: el PWM calculado en el ciclo k se aplica en el ciclo k + d. El lazo base ya tiene ~1 ciclo de retardo efectivo (medio ciclo por el retenedor del PWM y medio por la ventana del encoder).

- Feedforward: PWM_ff = target/0.0346 + signo(target)×30, sumado a la salida del PI (el anti-windup del PI no lo ve). Variante extra «FF corregido»: offset = fricción (10) y el PI recibe el target filtrado con τ = 0.25 s.

- Saturación: el escalón al 95 % casi no satura con esta sintonía (Kp·K = 1 pide desde el inicio el PWM de estado estable), así que también se prueba un target inalcanzable (110 %). «Sin anti-windup» = el PID sin límites internos (max_output = 0) y el ±255 aplicado afuera.

- Freno vs. libre con el PID en una sola dirección (one_direction_only = True), que es cuando el PID recorta el PWM a 0; con el PID bidireccional el PWM casi nunca es 0 exacto.

- Compensación: comando × 6/max(V_medido, 6.0 V), con ruido del ADC σ = 0.05 V.

- Choque: velocidad real = 0 sin importar el PWM durante 300 ms (de 1.5 a 1.8 s).

- Escenarios de feedforward con batería de 7.4 V (2S nominal), salvo el de descarga.

- Lazo a 10 ms y encoder x4 a 6 V para aislar el efecto del muestreo.


## 1. Batería

Ganancia del lazo y constante de tiempo esperada (con cancelación polo-cero el lazo cerrado es de primer orden: τcl = τ/(Kp·K_real)).

| Batería | K real | Kp·K | τcl teórica s | V máx RPS | PWM para 6 RPS | Zona muerta PWM |
|---|---:|---:|---:|---:|---:|---:|
| 6.0 V | 0.0346 | 1.00 | 0.250 | 8.49 | 183 | 30.0 |
| 7.4 V | 0.0427 | 1.23 | 0.203 | 10.55 | 150 | 24.3 |
| 8.4 V | 0.0485 | 1.40 | 0.179 | 12.02 | 134 | 21.4 |

![Batería](graficas/bateria_2026-12-07_1701.png)

| Caso | Tramo | Sobrep. % | Subida s | Establec. s | Error final | Rizado | PWM máx | IAE | TV | Sat. ms | Ruido PWM |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Batería 6.0 V | 0.00→6.00 | 0.0 | 0.526 | 1.025 | +0.012 | 0.027 | 199 | 1.653 | 351 | 0 | 1.32 |
| Batería 6.0 V | 5.99→3.00 | 0.1 | 0.499 | 0.975 | -0.007 | 0.020 | 100 | 0.717 | 287 | 0 | 1.45 |
| Batería 7.4 V | 0.00→6.00 | 0.2 | 0.413 | 0.800 | +0.003 | 0.031 | 199 | 1.355 | 386 | 0 | 1.70 |
| Batería 7.4 V | 6.00→3.00 | 0.2 | 0.385 | 0.750 | -0.003 | 0.016 | 82 | 0.577 | 273 | 0 | 0.98 |
| Batería 8.4 V | 0.00→6.00 | 0.2 | 0.358 | 0.700 | +0.004 | 0.036 | 195 | 1.203 | 429 | 0 | 1.87 |
| Batería 8.4 V | 6.00→3.00 | 0.3 | 0.334 | 0.650 | -0.004 | 0.022 | 71 | 0.505 | 266 | 0 | 1.28 |
| Descarga 8.4 → 7.0 V en 10 s | 0.00→6.00 | 0.0 | 0.359 | 0.750 | +0.025 | 0.019 | 195 | 1.402 | 874 | 0 | 1.19 |
| Caída al arrancar (7.4 V, R = 0.3 Ω) | 0.00→6.00 | 0.3 | 0.411 | 0.775 | -0.004 | 0.025 | 199 | 1.364 | 482 | 0 | 1.59 |
| Caída severa supuesta (7.4 → 5.9 V, τ 100 ms) | 0.00→6.00 | 0.2 | 0.395 | 0.725 | -0.002 | 0.019 | 199 | 1.360 | 389 | 0 | 1.24 |
| 7.4 V ideal (referencia) | 0.00→6.00 | 0.2 | 0.413 | 0.800 | -0.003 | 0.019 | 199 | 1.360 | 439 | 0 | 1.26 |


Descarga: el término I pasa de 134 a 155 PWM y el PWM de 136 a 156 para sostener 6 RPS; peor error medio en ventanas de 0.5 s: 0.028 RPS.

Caída por resistencia interna: el voltaje baja a 7.04 V y pasa 0 ms por debajo de 7.0 V. Establecimiento 0.78 s contra 0.80 s con batería ideal; IAE 1.364 contra 1.360.

Caída severa supuesta: el voltaje baja a 5.90 V y pasa 150 ms por debajo de 7.0 V. Establecimiento 0.72 s contra 0.80 s con batería ideal; IAE 1.360 contra 1.360.


## 2. Escenarios que faltaban

![Escenarios faltantes](graficas/escenarios_faltantes_2026-12-07_1701.png)

| Caso | Tramo | Sobrep. % | Subida s | Establec. s | Error final | Rizado | PWM máx | IAE | TV | Sat. ms | Ruido PWM |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Reversa +6 → −6 RPS | 0.00→6.00 | 0.0 | 0.526 | 1.025 | +0.012 | 0.027 | 199 | 1.653 | 351 | 0 | 1.32 |
| Reversa +6 → −6 RPS | 5.99→-6.00 | 0.0 | 0.547 | 1.025 | -0.027 | 0.036 | 210 | 3.027 | 577 | 0 | 1.22 |
| Velocidad baja 0.5 RPS | 0.00→0.50 | 19.9 | 0.456 | 3.975 | -0.013 | 0.228 | 39 | 0.404 | 432 | 0 | 2.78 |
| Velocidad baja 0.8 RPS | 0.00→0.80 | 1.8 | 0.549 | 1.050 | -0.003 | 0.019 | 38 | 0.299 | 287 | 0 | 1.29 |
| Velocidad baja 1.0 RPS | 0.00→1.00 | 1.5 | 0.632 | 1.325 | -0.003 | 0.015 | 43 | 0.350 | 443 | 0 | 1.92 |
| Escalón 95 %: 0 → 8.06 RPS (anti-windup firmware) | 0.00→8.06 | 0.0 | 0.577 | 1.100 | +0.021 | 0.042 | 255 | 2.384 | 431 | 25 | 1.07 |
| Escalón 95 %: 0 → 8.06 RPS (anti-windup firmware) | 8.05→3.00 | 0.0 | 0.498 | 0.950 | -0.010 | 0.017 | 101 | 1.205 | 367 | 0 | 1.30 |
| Inalcanzable 110 %: 9.34 → 3 RPS (anti-windup firmware) | 0.00→9.34 | 0.0 | 1.185 | — | +0.869 | 0.023 | 255 | 4.240 | 365 | 1350 | 0.35 |
| Inalcanzable 110 %: 9.34 → 3 RPS (anti-windup firmware) | 8.48→3.00 | 0.0 | 0.426 | 0.800 | -0.006 | 0.015 | 99 | 1.143 | 389 | 0 | 1.35 |
| Inalcanzable 110 %: 9.34 → 3 RPS (SIN anti-windup) | 0.00→9.34 | 0.0 | 1.132 | — | +0.863 | 0.018 | 255 | 3.931 | 0 | 2000 | 0.00 |
| Inalcanzable 110 %: 9.34 → 3 RPS (SIN anti-windup) | 8.48→3.00 | 0.0 | 0.829 | 1.525 | -0.057 | 0.090 | 255 | 2.905 | 308 | 25 | 1.97 |
| Choque 300 ms (anti-windup firmware) | 0.00→6.00 | 6.5 | 0.526 | 2.975 | -0.016 | 0.027 | 255 | 4.387 | 620 | 450 | 1.95 |
| Choque 300 ms (SIN anti-windup) | 0.00→6.00 | 39.7 | 0.582 | — | -0.371 | 0.520 | 255 | 6.590 | 356 | 1375 | 2.14 |
| Retardo 0 ciclos (0 ms) | 0.00→6.00 | 0.2 | 0.526 | 1.025 | -0.002 | 0.014 | 199 | 1.657 | 403 | 0 | 1.37 |
| Retardo 0 ciclos (0 ms) | 6.00→3.00 | 0.4 | 0.496 | 0.950 | -0.007 | 0.020 | 102 | 0.725 | 335 | 0 | 1.50 |
| Retardo 1 ciclo (25 ms) | 0.00→6.00 | 0.2 | 0.461 | 0.925 | -0.002 | 0.016 | 217 | 1.657 | 419 | 0 | 1.37 |
| Retardo 1 ciclo (25 ms) | 6.00→3.00 | 0.6 | 0.433 | 0.875 | -0.007 | 0.017 | 100 | 0.727 | 334 | 0 | 1.18 |
| Retardo 2 ciclos (50 ms) | 0.00→6.00 | 0.2 | 0.388 | 0.850 | -0.002 | 0.016 | 234 | 1.659 | 452 | 0 | 1.28 |
| Retardo 2 ciclos (50 ms) | 6.00→3.00 | 0.7 | 0.358 | 0.750 | -0.007 | 0.017 | 101 | 0.728 | 330 | 0 | 1.18 |
| Retardo 5 ciclos (125 ms): primero que falla | 0.00→6.00 | 0.2 | 0.263 | 1.125 | -0.003 | 0.016 | 255 | 1.949 | 515 | 50 | 1.32 |
| Retardo 5 ciclos (125 ms): primero que falla | 5.99→3.00 | 11.5 | 0.210 | 1.075 | -0.013 | 0.017 | 107 | 0.908 | 405 | 0 | 1.66 |
| Escalón 95 %: 0 → 8.06 RPS (SIN anti-windup) | 0.00→8.06 | 0.0 | 0.575 | 1.075 | +0.019 | 0.039 | 247 | 2.193 | 158 | 0 | 1.34 |
| Escalón 95 %: 0 → 8.06 RPS (SIN anti-windup) | 8.05→3.00 | 0.0 | 0.500 | 0.950 | -0.010 | 0.017 | 100 | 1.205 | 340 | 0 | 1.49 |
| Choque 300 ms a 8.4 V | 0.00→6.00 | 9.4 | 0.358 | 2.825 | -0.009 | 0.025 | 255 | 3.737 | 829 | 350 | 1.84 |


### 2a. Velocidad baja: barrido

| Target RPS | ¿Gira sin pararse? | ¿Estable (rizado ≤ 10%)? | Periodos parada | Error medio | Rizado RPS | Rizado % | V mín |
|---|---:|---:|---:|---:|---:|---:|---:|
| 0.30 | sí | no | 0 | -0.001 | 0.231 | 77 | 0.165 |
| 0.35 | sí | no | 0 | -0.002 | 0.223 | 64 | 0.242 |
| 0.40 | sí | no | 0 | -0.001 | 0.226 | 57 | 0.267 |
| 0.45 | sí | no | 0 | +0.003 | 0.175 | 39 | 0.357 |
| 0.50 | sí | no | 0 | -0.001 | 0.269 | 54 | 0.339 |
| 0.55 | sí | no | 0 | +0.001 | 0.234 | 43 | 0.392 |
| 0.60 | sí | no | 0 | -0.000 | 0.187 | 31 | 0.482 |
| 0.65 | sí | no | 0 | +0.000 | 0.170 | 26 | 0.535 |
| 0.70 | sí | no | 0 | -0.002 | 0.141 | 20 | 0.615 |
| 0.75 | sí | no | 0 | -0.001 | 0.114 | 15 | 0.664 |
| 0.80 | sí | sí | 0 | -0.003 | 0.027 | 3 | 0.788 |
| 0.85 | sí | sí | 0 | -0.003 | 0.027 | 3 | 0.838 |
| 0.90 | sí | sí | 0 | -0.003 | 0.024 | 3 | 0.889 |
| 0.95 | sí | sí | 0 | -0.003 | 0.024 | 3 | 0.939 |
| 1.00 | sí | sí | 0 | -0.003 | 0.025 | 3 | 0.991 |
| 1.05 | sí | sí | 0 | -0.003 | 0.025 | 2 | 1.038 |
| 1.10 | sí | sí | 0 | -0.003 | 0.023 | 2 | 1.092 |
| 1.15 | sí | sí | 0 | -0.003 | 0.026 | 2 | 1.138 |
| 1.20 | sí | sí | 0 | -0.003 | 0.026 | 2 | 1.189 |


Criterio (últimos 2 s): «gira» = la rueda nunca toca 0 y el error medio es ≤ 5 %; «estable» = además el rizado pico a pico es ≤ 10% del target. Gira sin pararse desde 0.30 RPS; es estable desde 0.80 RPS. Teórica por zona muerta y fricción: K·(zona muerta − fricción) = 0.69 RPS. Debajo de eso el PI entra en un ciclo límite: empuja por encima de la zona muerta, la rueda se pasa, el PWM baja de la zona muerta y la rueda frena; el promedio da el target, pero oscilando.


### 2b. Saturación y anti-windup

- Escalón 95 %: 0 → 8.06 RPS (anti-windup firmware): 25 ms saturado en el primer tramo, integral máx 2.100 RPS·s (I máx 243 PWM). Al pedir 3 RPS: subida 0.50 s, establecimiento 0.95 s, sobrepaso 0.0 %, IAE 1.205.

- Escalón 95 %: 0 → 8.06 RPS (SIN anti-windup): 0 ms saturado en el primer tramo, integral máx 2.100 RPS·s (I máx 243 PWM). Al pedir 3 RPS: subida 0.50 s, establecimiento 0.95 s, sobrepaso 0.0 %, IAE 1.205.

- Inalcanzable 110 %: 9.34 → 3 RPS (anti-windup firmware): 1350 ms saturado en el primer tramo, integral máx 2.043 RPS·s (I máx 236 PWM). Al pedir 3 RPS: subida 0.43 s, establecimiento 0.80 s, sobrepaso 0.0 %, IAE 1.143.

- Inalcanzable 110 %: 9.34 → 3 RPS (SIN anti-windup): 2000 ms saturado en el primer tramo, integral máx 3.811 RPS·s (I máx 440 PWM). Al pedir 3 RPS: subida 0.83 s, establecimiento 1.52 s, sobrepaso 0.0 %, IAE 2.905.


### 2c. Choque (rueda trabada 300 ms)

| Caso | Integral antes | Integral máx | I antes | I máx | Sobrep. al soltar % | V pico | Recuperación s | Sat. ms | I motor A |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Choque 300 ms (anti-windup firmware) | 1.577 | 1.847 | 182 | 213 | 6.5 | 6.39 | 1.175 | 275 | 1.00 |
| Choque 300 ms (SIN anti-windup) | 1.577 | 4.111 | 182 | 475 | 39.7 | 8.38 | — | 275 | 1.00 |
| Choque 300 ms a 8.4 V | 1.132 | 1.448 | 131 | 167 | 9.4 | 6.57 | 1.025 | 275 | 1.40 |


### 2d. Retardo: barrido

| Retardo | ms | Margen fase teórico ° | Sobrep. 0→6 % | Sobrep. 6→3 % | Establec. 6→3 s | IAE 6→3 | Ruido PWM | Cumple |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 0 | 0 | 84 | 0.2 | 0.4 | 0.950 | 0.725 | 1.50 | sí |
| 1 | 25 | 79 | 0.2 | 0.6 | 0.875 | 0.727 | 1.18 | sí |
| 2 | 50 | 73 | 0.2 | 0.7 | 0.750 | 0.728 | 1.18 | sí |
| 3 | 75 | 67 | 0.2 | 0.6 | 0.550 | 0.729 | 1.53 | sí |
| 4 | 100 | 61 | 0.2 | 3.6 | 0.650 | 0.773 | 1.18 | sí |
| 5 | 125 | 56 | 0.2 | 11.5 | 1.075 | 0.908 | 1.66 | no |
| 6 | 150 | 50 | 1.2 | 20.9 | 1.275 | 1.091 | 1.40 | no |
| 7 | 175 | 44 | 3.6 | 33.9 | 1.775 | 1.377 | 1.16 | no |
| 8 | 200 | 38 | 6.2 | 48.9 | 2.375 | 1.813 | 1.15 | no |
| 9 | 225 | 33 | 8.6 | 57.0 | — | 2.274 | 3.12 | no |
| 10 | 250 | 27 | 10.9 | 66.2 | — | 2.906 | 3.13 | no |
| 11 | 275 | 21 | 12.9 | 78.1 | — | 3.644 | 13.62 | no |
| 12 | 300 | 16 | 17.0 | 98.5 | — | 4.210 | 26.51 | no |
| 13 | 325 | 10 | 22.4 | 134.5 | — | 4.672 | 35.29 | no |
| 14 | 350 | 4 | 26.9 | 170.3 | — | 4.576 | 17.22 | no |
| 15 | 375 | -2 | 28.4 | 117.7 | — | 3.195 | 17.45 | no |
| 16 | 400 | -7 | 30.2 | 109.4 | — | 3.370 | 13.99 | no |
| 17 | 425 | -13 | 29.6 | 132.4 | 2.975 | 5.933 | 20.86 | no |
| 18 | 450 | -19 | 31.0 | 119.3 | — | 7.007 | 63.29 | no |
| 19 | 475 | -25 | 31.0 | 129.8 | — | 8.965 | 67.79 | no |
| 20 | 500 | -30 | 32.3 | 128.0 | — | 10.186 | 98.04 | no |


## 3. Modo freno vs. modo libre (TB6612FNG)

Tabla de verdad del datasheet (Toshiba TB6612FNG, rev. 2007-06-30, pág. 4): con IN1/IN2 en una dirección y PWM = L las salidas quedan L/L, «short brake»; con IN1 = IN2 = L y PWM = H quedan en alta impedancia, «stop» (motor libre); IN1 = IN2 = H también es short brake; STBY = L es standby. En cada fase apagada del PWM el driver pasa por un tiempo muerto y luego a short brake (los dos MOSFET de abajo encendidos).

![Freno vs libre](graficas/freno_vs_libre_2026-12-07_1701.png)

| Caso | Tramo | Sobrep. % | Subida s | Establec. s | Error final | Rizado | PWM máx | IAE | TV | Sat. ms | Ruido PWM |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 6 → 0 → 6 RPS, modo freno | 0.00→6.00 | 0.0 | 0.526 | 1.025 | +0.012 | 0.027 | 199 | 1.653 | 351 | 0 | 1.32 |
| 6 → 0 → 6 RPS, modo freno | 5.99→0.00 | 0.0 | 0.450 | 0.675 | +0.000 | 0.000 | 24 | 1.321 | 263 | 0 | 0.50 |
| 6 → 0 → 6 RPS, modo freno | 0.00→6.00 | 0.2 | 0.452 | 0.850 | -0.002 | 0.020 | 222 | 1.314 | 365 | 0 | 1.37 |
| 6 → 0 → 6 RPS, modo libre | 0.00→6.00 | 0.0 | 0.526 | 1.025 | +0.012 | 0.027 | 199 | 1.653 | 351 | 0 | 1.32 |
| 6 → 0 → 6 RPS, modo libre | 5.99→0.00 | 0.0 | 1.396 | 1.800 | -0.223 | 0.594 | 0 | 4.329 | 183 | 0 | 0.00 |
| 6 → 0 → 6 RPS, modo libre | 0.00→6.00 | 0.0 | 0.829 | 1.675 | +0.103 | 0.153 | 187 | 4.308 | 291 | 0 | 2.10 |
| 6 → 3 RPS, modo freno | 0.00→6.00 | 0.0 | 0.526 | 1.025 | +0.012 | 0.027 | 199 | 1.653 | 351 | 0 | 1.32 |
| 6 → 3 RPS, modo freno | 5.99→3.00 | 0.1 | 0.499 | 0.975 | -0.006 | 0.015 | 100 | 0.720 | 315 | 0 | 1.32 |
| 6 → 3 RPS, modo libre | 0.00→6.00 | 0.0 | 0.526 | 1.025 | +0.012 | 0.027 | 199 | 1.653 | 351 | 0 | 1.32 |
| 6 → 3 RPS, modo libre | 5.99→3.00 | 0.1 | 0.499 | 0.975 | -0.006 | 0.015 | 100 | 0.720 | 315 | 0 | 1.32 |
| 6 → 0 → 6 RPS, PID bidireccional | 0.00→6.00 | 0.0 | 0.526 | 1.025 | +0.012 | 0.027 | 199 | 1.653 | 351 | 0 | 1.32 |
| 6 → 0 → 6 RPS, PID bidireccional | 5.99→0.00 | 0.0 | 0.450 | 0.675 | +0.000 | 0.000 | 24 | 1.321 | 306 | 0 | 0.50 |
| 6 → 0 → 6 RPS, PID bidireccional | 0.00→6.00 | 0.2 | 0.452 | 0.850 | -0.002 | 0.020 | 222 | 1.314 | 365 | 0 | 1.37 |

| Caso | Tiempo a parar s | Tiempo a 3 RPS s | PWM mín (2-4 s) | Ciclos con PWM 0 | Integral al parar | I al parar | Re-arranque s |
|---|---:|---:|---:|---:|---:|---:|---:|
| 6 → 0 → 6 RPS, modo freno | 0.750 | 0.175 | 0 | 12 | +0.197 | +23 | 0.025 |
| 6 → 0 → 6 RPS, modo libre | 1.875 | 0.600 | 0 | 80 | -2.813 | -325 | 0.300 |
| 6 → 0 → 6 RPS, PID bidireccional | 0.750 | 0.175 | -16 | 0 | +0.197 | +23 | 0.025 |
| 6 → 3 RPS, modo freno | — | 0.975 | 84 | 0 | +0.840 | +97 | — |
| 6 → 3 RPS, modo libre | — | 0.975 | 84 | 0 | +0.840 | +97 | — |


«Re-arranque» = tiempo desde que se vuelve a pedir 6 RPS (t = 4 s) hasta que la rueda pasa de 0.1 RPS. Si el integral quedó negativo, el PID primero tiene que «pagar esa deuda» antes de dar PWM positivo.


Lazo abierto (PWM = 0 de golpe desde 6 RPS):

| Modo | 6 → 3 RPS s | 6 → 0 RPS s |
|---|---:|---:|
| Freno (short brake) | 0.160 | 0.726 |
| Libre, fracción mecánica 0.1 | 0.953 | 2.513 |
| Libre, fracción mecánica 0.2 (usada) | 0.614 | 1.870 |
| Libre, fracción mecánica 0.4 | 0.359 | 1.293 |
| Libre + autobloqueo (fricción 30) | 0.390 | 0.960 |


## 4. Feedforward y compensación de batería

![Feedforward y compensación](graficas/feedforward_compensacion_2026-12-07_1701.png)

Las primeras cuatro variantes son las pedidas; «FF corregido + comp» es extra para mostrar cómo se arregla el feedforward.

| Caso | Tramo | Sobrep. % | Subida s | Establec. s | Error final | Rizado | PWM máx | IAE | TV | Sat. ms | Ruido PWM |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Arranque 0 → 6 (7.4 V) · PI | 0.00→6.00 | 0.2 | 0.413 | 0.800 | -0.003 | 0.019 | 199 | 1.360 | 439 | 0 | 1.26 |
| Arranque 0 → 6 (7.4 V) · PI + FF | 0.00→6.00 | 29.9 | 0.166 | 1.425 | -0.005 | 0.025 | 255 | 1.710 | 381 | 250 | 1.80 |
| Arranque 0 → 6 (7.4 V) · PI + comp | 0.00→6.00 | 0.3 | 0.519 | 1.025 | -0.004 | 0.028 | 162 | 1.661 | 433 | 0 | 1.61 |
| Arranque 0 → 6 (7.4 V) · PI + FF + comp | 0.00→6.00 | 19.7 | 0.166 | 1.375 | -0.005 | 0.031 | 255 | 1.458 | 408 | 150 | 1.77 |
| Arranque 0 → 6 (7.4 V) · FF corregido + comp | 0.00→6.00 | 0.3 | 0.514 | 0.975 | -0.004 | 0.030 | 156 | 1.502 | 253 | 0 | 1.76 |
| Cambio 6 → 3 (7.4 V) · PI | 6.00→3.00 | 0.2 | 0.385 | 0.750 | -0.003 | 0.016 | 82 | 0.577 | 273 | 0 | 0.98 |
| Cambio 6 → 3 (7.4 V) · PI + FF | 6.01→3.00 | 22.9 | 0.117 | 1.275 | +0.010 | 0.036 | 83 | 0.624 | 446 | 0 | 2.45 |
| Cambio 6 → 3 (7.4 V) · PI + comp | 5.98→3.00 | 0.0 | 0.508 | 0.925 | -0.008 | 0.018 | 82 | 0.718 | 224 | 0 | 1.23 |
| Cambio 6 → 3 (7.4 V) · PI + FF + comp | 6.01→3.00 | 15.4 | 0.148 | 1.275 | +0.011 | 0.029 | 82 | 0.559 | 315 | 0 | 1.08 |
| Cambio 6 → 3 (7.4 V) · FF corregido + comp | 6.00→3.00 | 0.3 | 0.530 | 0.925 | -0.006 | 0.028 | 82 | 0.758 | 244 | 0 | 1.11 |
| Velocidad baja 0.8 (7.4 V) · PI | 0.00→0.80 | 2.1 | 0.632 | 3.975 | -0.003 | 0.021 | 32 | 0.250 | 279 | 0 | 1.39 |
| Velocidad baja 0.8 (7.4 V) · PI + FF | 0.00→0.80 | 57.9 | 0.074 | — | -0.012 | 0.117 | 78 | 0.395 | 481 | 0 | 1.97 |
| Velocidad baja 0.8 (7.4 V) · PI + comp | 0.00→0.80 | 1.8 | 0.634 | 0.900 | -0.004 | 0.014 | 31 | 0.305 | 235 | 0 | 1.10 |
| Velocidad baja 0.8 (7.4 V) · PI + FF + comp | 0.00→0.80 | 43.7 | 0.096 | 1.525 | -0.003 | 0.015 | 63 | 0.297 | 254 | 0 | 1.19 |
| Velocidad baja 0.8 (7.4 V) · FF corregido + comp | 0.00→0.80 | 2.1 | 0.495 | 3.250 | -0.003 | 0.016 | 31 | 0.204 | 224 | 0 | 1.12 |
| Descarga 8.4 → 7.0 V, 6 RPS · PI | 0.00→6.00 | 0.0 | 0.359 | 0.750 | +0.025 | 0.019 | 195 | 1.402 | 874 | 0 | 1.19 |
| Descarga 8.4 → 7.0 V, 6 RPS · PI + FF | 0.00→6.00 | 33.5 | 0.138 | 1.300 | +0.023 | 0.019 | 255 | 1.826 | 798 | 175 | 1.40 |
| Descarga 8.4 → 7.0 V, 6 RPS · PI + comp | 0.00→6.00 | 0.5 | 0.520 | 1.050 | -0.003 | 0.025 | 160 | 1.712 | 857 | 0 | 1.51 |
| Descarga 8.4 → 7.0 V, 6 RPS · PI + FF + comp | 0.00→6.00 | 18.3 | 0.150 | 1.350 | -0.005 | 0.023 | 255 | 1.399 | 904 | 75 | 1.68 |
| Descarga 8.4 → 7.0 V, 6 RPS · FF corregido + comp | 0.00→6.00 | 0.5 | 0.514 | 0.925 | -0.003 | 0.030 | 160 | 1.552 | 708 | 0 | 1.85 |

| Variante | Descarga: peor error medio | Descarga: I | 0.8 RPS: rizado | 0.8 RPS: periodos parada | 0.8 RPS: ¿estable? |
|---|---:|---:|---:|---:|---:|
| PI | 0.028 | 134 → 155 | 0.028 | 0 | sí |
| PI + FF | 0.027 | -69 → -48 | 0.129 | 0 | no |
| PI + comp | 0.012 | 183 → 183 | 0.024 | 0 | sí |
| PI + FF + comp | 0.011 | -19 → -20 | 0.027 | 0 | sí |
| FF corregido + comp | 0.011 | 0 → 0 | 0.025 | 0 | sí |


## 5. Lazo a 10 ms y encoder x4

El firmware integra con el dt real (integral += error·dt), así que Kp y Ki NO cambian al pasar a 10 ms. Si integrara por muestra (integral += error) habría que multiplicar Ki por Ts. La columna «Kp recalculado» sube Kp hasta que un pulso del encoder mueva el PWM lo mismo que hoy con 25 ms y x1.

| Configuración | RPS por pulso | PWM por pulso | Subida s | Establec. 0→6 s | Sobrep. % | Establec. 6→3 s | Ruido PWM | TV total | Sat. ms |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 25 ms · x1 (294) | 0.136 | 3.93 | 0.526 | 1.025 | 0.0 | 0.975 | 1.39 | 638 | 0 |
| 25 ms · x4 (1176) | 0.034 | 0.98 | 0.525 | 1.025 | 0.0 | 0.975 | 0.64 | 449 | 0 |
| 10 ms · x1 (294) | 0.340 | 9.82 | 0.561 | 1.040 | 0.1 | 0.950 | 4.29 | 2444 | 0 |
| 10 ms · x4 (1176) | 0.085 | 2.45 | 0.562 | 1.020 | 0.0 | 0.960 | 1.35 | 948 | 0 |
| 10 ms · x4, Kp recalculado (τcl 0.156 s) | 0.085 | 3.93 | 0.405 | 0.800 | 0.1 | 0.610 | 2.24 | 1581 | 30 |

![10 ms y x4](graficas/lazo_10ms_encoder_x4_2026-12-07_1701.png)

| Caso | Tramo | Sobrep. % | Subida s | Establec. s | Error final | Rizado | PWM máx | IAE | TV | Sat. ms | Ruido PWM |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 25 ms · x1 (294) | 0.00→6.00 | 0.0 | 0.526 | 1.025 | +0.012 | 0.027 | 199 | 1.653 | 351 | 0 | 1.32 |
| 25 ms · x1 (294) | 5.99→3.00 | 0.1 | 0.499 | 0.975 | -0.007 | 0.020 | 100 | 0.717 | 287 | 0 | 1.45 |
| 25 ms · x4 (1176) | 0.00→6.00 | 0.0 | 0.525 | 1.025 | +0.011 | 0.027 | 199 | 1.654 | 279 | 0 | 0.72 |
| 25 ms · x4 (1176) | 5.99→3.00 | 0.0 | 0.501 | 0.975 | -0.007 | 0.007 | 98 | 0.717 | 170 | 0 | 0.55 |
| 10 ms · x1 (294) | 0.00→6.00 | 0.1 | 0.561 | 1.040 | +0.007 | 0.029 | 191 | 1.609 | 1558 | 0 | 4.89 |
| 10 ms · x1 (294) | 5.99→3.00 | 0.1 | 0.533 | 0.950 | -0.004 | 0.015 | 107 | 0.736 | 885 | 0 | 3.68 |
| 10 ms · x4 (1176) | 0.00→6.00 | 0.0 | 0.562 | 1.020 | +0.007 | 0.019 | 185 | 1.610 | 518 | 0 | 1.37 |
| 10 ms · x4 (1176) | 5.99→3.00 | 0.0 | 0.535 | 0.960 | -0.004 | 0.006 | 100 | 0.736 | 430 | 0 | 1.32 |
| 10 ms · x4, Kp recalculado (τcl 0.156 s) | 0.00→6.00 | 0.1 | 0.405 | 0.800 | +0.000 | 0.012 | 255 | 1.182 | 847 | 30 | 2.33 |
| 10 ms · x4, Kp recalculado (τcl 0.156 s) | 5.99→3.00 | 0.2 | 0.324 | 0.610 | -0.001 | 0.011 | 101 | 0.457 | 734 | 0 | 2.15 |


## Conclusiones (generadas a partir de los números)


**1. ¿Las ganancias de 6 V sirven con una batería 2S?** Sí. Con 7.4 V y 8.4 V el lazo converge y se establece en 0.80 s y 0.70 s (a 6 V, 1.02 s), con sobrepaso de 0.2 % y 0.2 %. La batería multiplica la ganancia del lazo por V/6 (×1.23 y ×1.40). Como el cero del PI sigue cancelando el polo del motor, el lazo solo se vuelve más rápido (τcl 0.20 s y 0.18 s en vez de 0.25 s) y no oscila. Sostener 6 RPS pide menos PWM (183 → 150 → 134), así que sobra margen antes de saturar. El costo es el ruido en volts que recibe el motor: σ ≈ 33 / 39 / 52 mV, porque cada unidad de PWM vale más volts. La caída por resistencia interna (mínimo 7.04 V) y una caída severa supuesta a 5.9 V no lo desestabilizan: se establece en 0.78 s y 0.72 s contra 0.80 s con batería ideal.


**2. ¿Hace falta compensar la batería?** Para que funcione, no; para que sea predecible, sí conviene. Durante la descarga de 8.4 a 7.0 V el integral absorbe el cambio solo (el término I pasa de 134 a 155 PWM) y el peor error medio es 0.028 RPS, dentro de la banda de ±2 % (0.12 RPS). Ese pequeño error constante es lo esperado: un PI sigue una rampa con error ≈ (pendiente de la rampa)·τcl. Compensando, el error baja a 0.012 RPS y el integral casi no se mueve (183 → 183). Ojo: compensar no hace más rápido al lazo, lo regresa a la τcl de diseño. A 7.4 V el arranque se establece en 1.02 s compensando, contra 0.80 s sin compensar; a 8.4 V, en 1.05 s, casi igual que a 6 V (1.02 s). Sin compensar, el establecimiento va de 1.02 s a 0.70 s según el voltaje. Recomendación: compensar y, si quieres un lazo más rápido, bajar τcl en la sintonía. Así la rapidez la decides tú y no el estado de la batería.


**3. ¿Conviene el feedforward?** Tal como está planteado, no. Sumado al PI actual: arranque: IAE 1.360 → 1.710 (+26 %), sobrepaso 0.2 → 29.9 %; cambio: IAE 0.577 → 0.624 (+8 %), sobrepaso 0.2 → 22.9 %; baja: IAE 0.250 → 0.395 (+58 %), sobrepaso 2.1 → 57.9 %; descarga: IAE 1.402 → 1.826 (+30 %), sobrepaso 0.0 → 33.5 %. Mejora el IAE en 0 de 4 escenarios y lo empeora en arranque, cambio, baja, descarga; el sobrepaso llega a 57.9 % (43.7 % compensando la batería). La causa es de diseño. Con la cancelación polo-cero (Kp·K = 1) el término P ya salta justo al PWM de estado estable, así que el FF duplica ese salto: en el modelo lineal la respuesta queda (2τs+1)/(τs+1)², con 13.5 % de sobrepaso aunque el FF sea perfecto. A eso se suman dos errores del propio FF: el offset de 30 PWM es la zona muerta, pero en estado estable el motor solo necesita la fricción (10 PWM); y sin compensar, K cambia con la batería. La variante extra «FF corregido + comp» (offset = fricción y el PI recibe la referencia filtrada con τ) baja el sobrepaso máximo a 2.1 %, con IAE arranque 1.661 → 1.502; cambio 0.718 → 0.758; baja 0.305 → 0.204; descarga 1.712 → 1.552 contra «PI + comp» (-12 % en promedio; donde más ayuda es en «baja», -33 %). Si usas FF, hazlo así. Con esta sintonía el beneficio es moderado: el FF corregido no acelera el lazo (el filtro usa la misma τ), lo que hace es quitarle trabajo al integral, que ya no tiene que sostener el PWM. Rinde más si bajas Kp para tener menos ruido o si la referencia cambia en rampas.


**4. ¿Freno o modo libre?** Freno (short brake). De 6 a 0 RPS, con el PID de una sola dirección, la rueda se detiene en 0.75 s en freno y en 1.88 s en libre. En lazo abierto, el modo libre tarda 1.87 s (o 0.96 s si el autobloqueo del sinfín frena mucho), contra 0.73 s en freno. De 6 a 3 RPS el modo no cambia nada: el PI nunca baja el PWM a 0 (mínimo 84) y el IAE es 0.720 contra 0.720. Además, el modo libre empeora un error del firmware. Con one_direction_only, el anti-windup no ve el recorte a 0, así que mientras la rueda frena el integral sigue bajando. En freno el término I queda en +23 PWM y la rueda vuelve a moverse 0.03 s después de pedirle 6 RPS; en libre baja a -325 PWM y tarda 0.30 s en volver a arrancar. Con el PID bidireccional el PWM solo llega a -16, dentro de la zona muerta de 30, así que en la práctica también frena en corto: se detiene en 0.75 s. Por último, el freno es lo que el TB6612 ya hace en cada fase apagada del PWM, así que el motor se comporta igual en marcha y al parar.


**5. ¿Conviene bajar a 10 ms?** Solo si además subes Kp, y siempre con el encoder en x4. Con las mismas ganancias la rapidez casi no cambia: se establece en 1.02 s a 25 ms y en 1.02 s a 10 ms, porque la rapidez la marca τcl = 0.25 s y no el muestreo. Lo que cambia es el ruido (σ del PWM / TV): 25 ms x1 1.39 / 638; 25 ms x4 0.64 / 449; 10 ms x1 4.29 / 2444; 10 ms x4 1.35 / 948. Pasar a x4 es la mejora más barata: a 25 ms deja el ruido en el 46 %. Bajar a 10 ms con x1 lo multiplica por 3.1, porque cada pulso vale 0.340 RPS y mueve el PWM 9.8 unidades. 10 ms sirve si quieres un lazo más rápido: con x4 puedes subir Kp a 46.2 (τcl 0.156 s) y establecer en 0.80 s en vez de 1.02 s, con ruido 2.24 y 30 ms de saturación. El ESP32-S3 cuenta x4 en hardware con su periférico PCNT, sin cargar el CPU.


**6. ¿Cuánto retardo aguanta el lazo?** Hasta 4 ciclos (100 ms) de retardo extra cumple sobrepaso ≤ 10 % y converge; con 5 ciclos (125 ms) el sobrepaso ya es 11.5 %, y con 9 ciclos (225 ms) oscila tanto que ya no se establece en los 3 s simulados. El retardo de 1 o 2 ciclos que puede meter el firmware casi no se nota: en el escalón 6→3 el sobrepaso es 0.4 / 0.6 / 0.7 % y el IAE 0.725 / 0.727 / 0.728 (0, 1 y 2 ciclos). La teoría coincide. El lazo cruza ganancia unitaria en ω = 1/τcl = 4.0 rad/s, así que cada 25 ms de retardo le quita 5.7° de margen de fase (84° sin retardo extra, 73° con 2 ciclos); con 56° de margen el sobrepaso ya pasa de 10 %, y el margen llega a 0° cerca de 15 ciclos. El lazo aguanta tanto retardo porque es lento.


**7. ¿Qué pasa en un choque y hay que proteger algo?** Con la rueda trabada 300 ms el PWM se queda en 255 durante 275 ms. El anti-windup del firmware detiene el integral casi de inmediato: el término I sube de 182 a 213 PWM (sin anti-windup llegaría a 475). Al soltarse, el sobrepaso es 6.5 % (pico 6.39 RPS) y se recupera en 1.18 s, casi lo mismo que un arranque desde 0. Sin anti-windup el sobrepaso sería 39.7 % (pico 8.38 RPS) y no se recupera en los 2.2 s simulados. Con saturación sostenida (target inalcanzable durante 2 s) se ve igual: el término I se queda en 236 PWM con el anti-windup del firmware y sube a 440 sin él; al pedir después 3 RPS se establece en 0.80 s contra 1.52 s (IAE 1.143 contra 2.905). El anti-windup del firmware funciona; no hay que tocarlo. Lo que sí hay que proteger es el motor y el driver. Con la corriente de bloqueo supuesta (1.0 A a 6 V), el motor pide 1.00 A a 6 V y 1.40 A a 8.4 V, por encima de los 1.2 A promedio del TB6612 (el pico de 3.2 A sí lo aguanta). Conviene detectar el bloqueo (PWM ≥ ~200 y velocidad medida ≈ 0 durante más de ~200 ms) y, en ese caso, limitar el PWM y congelar o reiniciar el integral.
