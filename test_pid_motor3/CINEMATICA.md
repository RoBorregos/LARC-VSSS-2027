# Cinemática del robot omni (3 ruedas)

Esto explica `lib/control/src/control/cinematica.*`, que es una copia de `robot.py`
(`omni_wheels`, `saturate`, `global_to_local`) más la cinemática directa. Que el firmware
da los mismos números que `robot.py` lo comprueban `test/test_cinematica` y
`tools/verificar_cinematica.py`.

## Convenciones (las de robot.py)

- Marco del **robot**: x = el frente, y = la izquierda. vx, vy en m/s.
- w (ω) positivo = **antihorario** visto desde arriba, en rad/s.
- La rueda i está a un ángulo aᵢ medido desde el frente: `ANGLES_OMNI = (90, 180, 270)`.
- Velocidad de rueda positiva = empuja al robot en sentido antihorario alrededor de su centro.

| Rueda | Ángulo | Dónde | En la PCB |
|---|---|---|---|
| 0 | 90° | izquierda | A |
| 1 | 180° | atrás | B |
| 2 | 270° | derecha | C |

## De dónde sale la fórmula

La rueda i está en pᵢ = L·(cos aᵢ, sin aᵢ). Una rueda omni solo empuja en la dirección
en la que rueda. Sus rodillos dejan que se deslice de lado sin resistencia. Esa
dirección (girando antihorario) es tᵢ = (−sin aᵢ, cos aᵢ).

Si el robot se mueve con (vx, vy) y gira con ω, el punto donde está la rueda se mueve con
v + ω × pᵢ. La rueda solo "ve" la parte de esa velocidad que va en tᵢ:

```
v_borde_i = tᵢ · (v + ω × pᵢ)
          = −vx·sin aᵢ + vy·cos aᵢ + L·ω          ← la línea de robot.py
w_rueda_i = v_borde_i / R                          [rad/s]
```

(ω × pᵢ = ω·L·(−sin aᵢ, cos aᵢ) = ω·L·tᵢ, y tᵢ·tᵢ = 1. Por eso el giro entra como L·ω
en las tres ruedas.)

- **R** (`WHEEL_RADIUS` = 0.026 m) convierte la velocidad del borde de la rueda en giro de la rueda.
- **L** (`CENTRAL_DIST_WHEEL` = 0.0375 + 0.0025/2 = 0.03875 m) convierte el giro del robot
  en velocidad del borde: es la distancia del centro del robot al punto de apoyo de la rueda.

## Como matriz, y la cinemática directa

```
⎡v_borde_0⎤   ⎡−sin a₀  cos a₀  L⎤ ⎡vx⎤
⎢v_borde_1⎥ = ⎢−sin a₁  cos a₁  L⎥ ⎢vy⎥        con (90, 180, 270):    ⎡−1   0  L⎤
⎣v_borde_2⎦   ⎣−sin a₂  cos a₂  L⎦ ⎣ω ⎦                           A = ⎢ 0  −1  L⎥
                                                                       ⎣ 1   0  L⎦
```

det A = 2L = 0.0775 ≠ 0, así que A se puede invertir: de las tres velocidades medidas
sale **una sola** velocidad del robot. Con estos ángulos queda muy simple:

```
v0 = L·ω − vx          vx = (v2 − v0) / 2
v1 = L·ω − vy    ⇒     ω  = (v0 + v2) / (2L)
v2 = L·ω + vx          vy = (v0 + v2) / 2 − v1
```

(vᵢ = w_rueda_i · R). El firmware no usa estas tres líneas: invierte la matriz con
cofactores, para que siga funcionando si cambian los ángulos. La prueba
`test_layout_120_also_works` lo comprueba con (60, 180, 300).

Si dos ruedas quedan en la misma línea (por ejemplo 90, 90, 270), det = 0 y
`configure()` lo rechaza.

## Qué significa el layout en T

- **Adelante/atrás** (solo vx): giran las ruedas 0 y 2, en sentidos opuestos. La 1 no gira.
- **De lado** (solo vy): **solo gira la rueda 1**. La 0 y la 2 se quedan quietas.
- **Girar** (solo ω): las tres igual, L·ω/R.

Una hipótesis de dinámica, **no comprobada**: al ir de lado, la rueda 1 empuja desde
atrás, a una distancia L del centro. Ese empujón hace girar al robot. Para que no gire,
las ruedas 0 y 2 tienen que hacer fuerza **estando quietas**. Su target es 0, y con
target 0 el firmware pone PWM 0 (como `Motor::move()`): no las controla activamente. Lo
que las sostiene es el sinfín autobloqueante de la caja (y `freno 1`, si lo prendes).
Si hay juego en la caja o los rodillos resbalan, el robot puede torcerse al ir de lado.
Se ve en `prueba_omni.py secuencia`, en los pasos `izquierda` y `derecha`
("giro que nadie pidió").

## Velocidades máximas

La rueda más cargada llega al tope. Velocidad del borde: w_máx · R.

| | con `MAX_RPM` = 440 (robot.py) | con 530 RPM (hoja, a 6 V) | en esta prueba (`omnimax 4` RPS) |
|---|---|---|---|
| w por rueda | 46.08 rad/s | 55.50 rad/s | 25.13 rad/s |
| borde de la rueda | 1.198 m/s | 1.443 m/s | 0.653 m/s |
| adelante (vx) | **1.198 m/s** | 1.443 m/s | 0.653 m/s |
| de lado (vy) | **1.198 m/s** | 1.443 m/s | 0.653 m/s |
| diagonal 45° | **1.694 m/s** (×√2) | 2.041 m/s | 0.924 m/s |
| girando (ω) | **30.9 rad/s** (4.9 vueltas/s) | 37.2 rad/s | 16.9 rad/s |

En una dirección θ cualquiera (sin girar): v_máx = borde / max(|cos θ|, |sin θ|). La
diagonal es la más rápida porque reparte el trabajo: la rueda 1 hace vy y las ruedas 0
y 2 hacen vx. El comando `cine` (sin argumentos) imprime estos números desde la placa.

## Saturación (saturate)

Si alguna rueda necesita más de w_máx, **las tres** se multiplican por el mismo factor
= w_máx / max|wᵢ|. Así el robot va en la misma dirección, solo más despacio. Recortar
solo la rueda que se pasa cambiaría la dirección. En el CSV, `factor_sat` es ese
factor, y la directa de las ruedas saturadas da (vx, vy, ω) × factor
(`test_forward_of_saturated_is_v_times_factor`).

## De rad/s a lo que usa el PID

El PID trabaja en RPS: `rps = w_rueda / 2π`. El sentido de montaje no se arregla aquí:
`invertir <i>` intercambia IN1/IN2 en el driver, y el signo del encoder cambia con él.
Así el PID, el CSV y la cinemática siempre hablan en la convención del robot, y la
conversión es solo ÷ 2π.

## global_to_local y basic.py

`global_to_local(vx_g, vy_g, θ)` gira una velocidad del marco de la **cancha** al marco del
**robot** (θ = hacia dónde ve el robot, en grados). ω es el mismo en los dos marcos.

Por lo que vi de `basic.py`, la estrategia calcula velocidades en el marco de la cancha.
Entonces tienen que pasar por `global_to_local` antes de `omni_wheels`. **Pendiente de
confirmar:** no vi el código que une `basic.py` con `robot.py`.

## Preguntas de los comentarios de robot.py

| Pregunta en robot.py | Estado |
|---|---|
| "How does this work?" (la línea de `v_wheel`) | Explicado arriba ("De dónde sale la fórmula"). Es geometría, no depende del robot. |
| "Why are the two radii different?" | Arriba está qué papel juega cada uno en la fórmula. **Pendiente:** de dónde sale 0.0375 + 0.0025/2 y si coincide con el robot real. Medirlo en el CAD. |
| "Are these angles the same as in our real robot?" | **Pendiente.** Emi está cambiando el CAD. Si cambian, regenerar casos (README, sección 4). |
| "Why do we define the two kinds of movement?" (`differential_wheels`) | **Pendiente.** Depende de para qué lo usa rSim; no lo adivino. |
| "How does this single-line for work?" | `max(abs(w) for w in wheels)` es una *generator expression*: recorre `wheels`, saca el valor absoluto de cada una y `max` se queda con el mayor. Es Python, no depende del robot. |
| Las constantes "MUST match rSim/src/robosim/vssconfig.h" | **Pendiente.** `vssconfig.h` no está en el disco; no lo pude comparar. |

## Discrepancias (no resueltas a propósito)

- **440 contra 530 RPM.** `robot.py` usa 440; la hoja del motor dice 530 a 6 V. El
  firmware copia 440 para dar lo mismo que el simulador. Con 530, todo sube ×1.20.
- **R y L** sin medir en el robot real.
- **Ángulos** (90, 180, 270) pendientes del CAD nuevo.
