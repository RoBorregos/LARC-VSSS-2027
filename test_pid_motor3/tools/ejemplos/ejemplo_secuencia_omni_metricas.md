# Métricas: ejemplo_secuencia_omni.csv

**Placa simulada (--sim):** el firmware real con motores de mentiritas. Sirve para revisar la lógica, no los números del motor.

modo `secuencia` · kp 28.9 · ki 115.5 · max_output 180 · encoder x1 · periodo 25 ms · vbat 6.00 V (supuesto) · compensar 0.0 · omni_max_rps 4.0

## 1. adelante  (0.30–1.80 s)

| rueda | target (RPS) | sobreimpulso | establecimiento | error final | IAE | TV PWM | PWM máx |
|---|---|---|---|---|---|---|---|
| 0 · A izquierda (90°) | -1.84 | 1.0 % | 1.25 s | -0.021 | 0.595 | 96 | 66 |
| 1 · B atrás (180°) | 0 (quieta) | — | — | se movió hasta 0.02 RPS | 0.011 | 0 | 0 |
| 2 · C derecha (270°) | +1.84 | 1.1 % | 1.02 s | +0.010 | 0.562 | 103 | 69 |

Robot (factor de escala 1.000; promedio de la segunda mitad del tramo):

| | vx (m/s) | vy (m/s) | w (rad/s) |
|---|---|---|---|
| pedido × factor | +0.300 | +0.000 | +0.00 |
| reconstruido (encoders) | +0.295 | +0.001 | +0.04 |
| error | +0.005 | -0.001 | -0.04 |

- Giro que nadie pidió: +4.1° en el tramo.
- Dirección de avance: +0.2° respecto a la pedida; rapidez 98% de la pedida.
- **no se tuerce** (umbral ±5°).

## 2. atras  (2.80–4.30 s)

| rueda | target (RPS) | sobreimpulso | establecimiento | error final | IAE | TV PWM | PWM máx |
|---|---|---|---|---|---|---|---|
| 0 · A izquierda (90°) | +1.84 | 1.5 % | 1.12 s | +0.014 | 0.596 | 106 | 70 |
| 1 · B atrás (180°) | 0 (quieta) | — | — | se movió hasta 0.02 RPS | 0.009 | 0 | 0 |
| 2 · C derecha (270°) | -1.84 | 0.5 % | 1.18 s | -0.019 | 0.562 | 95 | 66 |

Robot (factor de escala 1.000; promedio de la segunda mitad del tramo):

| | vx (m/s) | vy (m/s) | w (rad/s) |
|---|---|---|---|
| pedido × factor | -0.300 | +0.000 | +0.00 |
| reconstruido (encoders) | -0.295 | +0.000 | +0.01 |
| error | -0.005 | -0.000 | -0.01 |

- Giro que nadie pidió: -4.0° en el tramo.
- Dirección de avance: -0.0° respecto a la pedida; rapidez 98% de la pedida.
- **no se tuerce** (umbral ±5°).

## 3. izquierda  (5.30–6.80 s)

| rueda | target (RPS) | sobreimpulso | establecimiento | error final | IAE | TV PWM | PWM máx |
|---|---|---|---|---|---|---|---|
| 0 · A izquierda (90°) | 0 (quieta) | — | — | se movió hasta 0.03 RPS | 0.012 | 0 | 0 |
| 1 · B atrás (180°) | -1.84 | 0.2 % | 1.23 s | -0.026 | 0.643 | 99 | 70 |
| 2 · C derecha (270°) | 0 (quieta) | — | — | se movió hasta 0.03 RPS | 0.012 | 0 | 0 |

Robot (factor de escala 1.000; promedio de la segunda mitad del tramo):

| | vx (m/s) | vy (m/s) | w (rad/s) |
|---|---|---|---|
| pedido × factor | +0.000 | +0.300 | +0.00 |
| reconstruido (encoders) | +0.001 | +0.292 | -0.01 |
| error | -0.001 | +0.008 | +0.01 |

- Giro que nadie pidió: -1.1° en el tramo.
- Dirección de avance: -0.1° respecto a la pedida; rapidez 97% de la pedida.
- **no se tuerce** (umbral ±5°).

## 4. derecha  (7.80–9.30 s)

| rueda | target (RPS) | sobreimpulso | establecimiento | error final | IAE | TV PWM | PWM máx |
|---|---|---|---|---|---|---|---|
| 0 · A izquierda (90°) | 0 (quieta) | — | — | se movió hasta 0.02 RPS | 0.008 | 0 | 0 |
| 1 · B atrás (180°) | +1.84 | 0.3 % | no llega | +0.026 | 0.646 | 104 | 73 |
| 2 · C derecha (270°) | 0 (quieta) | — | — | se movió hasta 0.03 RPS | 0.011 | 0 | 0 |

Robot (factor de escala 1.000; promedio de la segunda mitad del tramo):

| | vx (m/s) | vy (m/s) | w (rad/s) |
|---|---|---|---|
| pedido × factor | +0.000 | -0.300 | +0.00 |
| reconstruido (encoders) | -0.000 | -0.293 | -0.00 |
| error | +0.000 | -0.007 | +0.00 |

- Giro que nadie pidió: +0.1° en el tramo.
- Dirección de avance: -0.0° respecto a la pedida; rapidez 98% de la pedida.
- **no se tuerce** (umbral ±5°).

## 5. diagonal  (10.30–11.80 s)

| rueda | target (RPS) | sobreimpulso | establecimiento | error final | IAE | TV PWM | PWM máx |
|---|---|---|---|---|---|---|---|
| 0 · A izquierda (90°) | -1.22 | 0.9 % | 1.42 s | -0.014 | 0.426 | 77 | 47 |
| 1 · B atrás (180°) | -1.22 | 0.6 % | 1.30 s | -0.024 | 0.460 | 69 | 50 |
| 2 · C derecha (270°) | +1.22 | 0.7 % | 1.42 s | +0.013 | 0.406 | 71 | 47 |

Robot (factor de escala 1.000; promedio de la segunda mitad del tramo):

| | vx (m/s) | vy (m/s) | w (rad/s) |
|---|---|---|---|
| pedido × factor | +0.200 | +0.200 | +0.00 |
| reconstruido (encoders) | +0.196 | +0.194 | +0.02 |
| error | +0.004 | +0.006 | -0.02 |

- Giro que nadie pidió: +2.4° en el tramo.
- Dirección de avance: -0.2° respecto a la pedida; rapidez 98% de la pedida.
- **no se tuerce** (umbral ±5°).

## 6. giro_antihorario  (12.80–14.30 s)

| rueda | target (RPS) | sobreimpulso | establecimiento | error final | IAE | TV PWM | PWM máx |
|---|---|---|---|---|---|---|---|
| 0 · A izquierda (90°) | +1.42 | 1.4 % | 1.12 s | +0.010 | 0.484 | 84 | 55 |
| 1 · B atrás (180°) | +1.42 | 0.9 % | 1.38 s | +0.027 | 0.521 | 83 | 57 |
| 2 · C derecha (270°) | +1.42 | 1.9 % | 1.32 s | +0.010 | 0.456 | 84 | 54 |

Robot (factor de escala 1.000; promedio de la segunda mitad del tramo):

| | vx (m/s) | vy (m/s) | w (rad/s) |
|---|---|---|---|
| pedido × factor | +0.000 | +0.000 | +6.00 |
| reconstruido (encoders) | +0.000 | +0.003 | +5.90 |
| error | -0.000 | -0.003 | +0.10 |

- Giró +403° de +516° pedidos en el tramo (la diferencia es sobre todo el arranque).
- El centro se movió 0.5 cm mientras giraba en su lugar.
- **no se tuerce** (umbral ±5°).

## 7. giro_horario  (15.30–16.80 s)

| rueda | target (RPS) | sobreimpulso | establecimiento | error final | IAE | TV PWM | PWM máx |
|---|---|---|---|---|---|---|---|
| 0 · A izquierda (90°) | -1.42 | 0.8 % | 1.43 s | -0.023 | 0.483 | 87 | 54 |
| 1 · B atrás (180°) | -1.42 | 1.2 % | 1.20 s | -0.017 | 0.519 | 77 | 56 |
| 2 · C derecha (270°) | -1.42 | 1.3 % | 1.47 s | -0.019 | 0.457 | 80 | 52 |

Robot (factor de escala 1.000; promedio de la segunda mitad del tramo):

| | vx (m/s) | vy (m/s) | w (rad/s) |
|---|---|---|---|
| pedido × factor | +0.000 | +0.000 | -6.00 |
| reconstruido (encoders) | -0.000 | -0.002 | -5.87 |
| error | +0.000 | +0.002 | -0.13 |

- Giró -402° de -516° pedidos en el tramo (la diferencia es sobre todo el arranque).
- El centro se movió 0.5 cm mientras giraba en su lugar.
- **no se tuerce** (umbral ±5°).

## 8. saturacion  (17.80–19.30 s)

| rueda | target (RPS) | sobreimpulso | establecimiento | error final | IAE | TV PWM | PWM máx |
|---|---|---|---|---|---|---|---|
| 0 · A izquierda (90°) | -0.94 | 1.1 % | 1.43 s | -0.011 | 0.351 | 63 | 39 |
| 1 · B atrás (180°) | +1.53 | 1.1 % | 1.10 s | +0.013 | 0.553 | 82 | 62 |
| 2 · C derecha (270°) | +4.00 | 0.4 % | 0.72 s | +0.013 | 1.116 | 195 | 147 |

Robot (factor de escala 0.807; promedio de la segunda mitad del tramo):

| | vx (m/s) | vy (m/s) | w (rad/s) |
|---|---|---|---|
| pedido × factor | +0.403 | +0.000 | +6.45 |
| reconstruido (encoders) | +0.399 | +0.005 | +6.45 |
| error | +0.004 | -0.005 | -0.00 |

- Giró +462° de +555° pedidos en el tramo (la diferencia es sobre todo el arranque).
- Dirección de avance: +0.8° respecto a la pedida; rapidez 99% de la pedida.
- **no se tuerce** (umbral ±5°).

Notas:
- Sobreimpulso, establecimiento (banda ±2 %) y error final (promedio de los últimos 0.5 s) salen de `step_metrics` de tu simulador, con la velocidad MEDIDA.
- IAE = ∫|target − medida| dt. TV PWM = suma de los saltos del PWM (qué tanto se sacude).
- vx, vy, w medidos vienen de los encoders: si una rueda patina, aquí no se ve.
