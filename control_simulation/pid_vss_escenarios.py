"""Escenarios extra para el PID de velocidad de una rueda del robot VSS.

Extiende simulador_motor_pid.py SIN modificarlo: importa sus clases y funciones
(PIDController, MotorPlant, step_metrics, ...) y agrega cinco grupos de pruebas:

  1. Batería: el voltaje real cambia la ganancia del motor, K_real = K_6V * V/6.
  2. Escenarios que faltaban: reversa, velocidad baja, saturación, choque y retardo.
  3. Modo freno vs. modo libre del TB6612FNG cuando el PWM es 0.
  4. Feedforward y compensación de batería.
  5. Lazo a 10 ms y encoder x4.

Regla de oro: cada efecto nuevo se apaga con su valor por defecto, y sin efectos
la simulación da EXACTAMENTE lo mismo que simulador_motor_pid.simulate. Eso se
comprueba al arrancar (si no coincide, el programa se detiene).

Salidas (nunca sobrescribe nada: todo lleva fecha y hora en el nombre):
  graficas/<grupo>_<AAAA-MM-DD_HHMM>.png
  resultados_escenarios_<AAAA-MM-DD_HHMM>.md
"""

import math
import os
from collections import deque
from datetime import datetime

import matplotlib

matplotlib.use("Agg")  # solo guardamos PNG, no abre ventanas
import matplotlib.pyplot as plt
import numpy as np

try:
    import pid_vss_mvp as base          # nombre que usa pruebas_pid.py
except ImportError:
    import simulador_motor_pid as base  # nombre del archivo en este repo


# ---------------------------------------------------------------------------
# Datos que vienen del simulador base (no se repiten aquí para no divergir)
# ---------------------------------------------------------------------------
TS_MS = base.SAMPLE_TIME_MS                 # 25 ms
PWM_MAX = base.MAX_PWM                      # 255
K_REF = base.PLANT_GAIN                     # 0.0346 RPS/PWM, calculada a V_REF
V_REF = base.SUPPLY_V                       # 6 V: voltaje con el que se calculó K
TAU = base.PLANT_TAU                        # 0.25 s (supuesto del base)
PPR_X1 = base.ENCODER_PPR_MOTOR * base.GEAR_RATIO   # 7 * 42 = 294 pulsos por vuelta de rueda
PPR_X4 = 4 * PPR_X1                                 # 1176 con decodificación en cuadratura
PLANTA_REAL = dict(base.REALISTIC_PLANT)    # zona muerta 30, fricción 10, ruido 0.02, encoder, seed 7
GANANCIAS = base.tune_pi_pole_cancellation(K_REF, TAU, base.DESIRED_TAU_CL)  # (28.9, 115.6, 0)
BANDA = base.SETTLING_BAND                  # ±2 %
REQ_SOBREPASO = base.REQ_OVERSHOOT_PCT      # 10 %
REQ_ESTABLEC = base.REQ_SETTLING_S          # 2 s

# ---------------------------------------------------------------------------
# Supuestos NUEVOS de este archivo (todos se imprimen y van al reporte)
# ---------------------------------------------------------------------------
PWM_CERO = 0.5             # |PWM| < 0.5 se redondea a 0 en el registro de 8 bits
I_BLOQUEO_REF_A = 1.0      # SUPUESTO: corriente de bloqueo del N20 a 6 V con PWM 255 (medirla)
N_MOTORES = 2              # ruedas que jalan de la misma batería
R_INTERNA_CAIDA_OHM = 0.3  # SUPUESTO pesimista: batería + cables + switch + conectores
FRACCION_LIBRE = 0.2       # SUPUESTO: fracción del amortiguamiento que es mecánica (ver modo libre)
FRICCION_AUTOBLOQUEO_PWM = 30.0  # SUPUESTO: fricción extra si la rueda intenta mover al sinfín
SIGMA_ADC_V = 0.05         # SUPUESTO: ruido de la lectura de batería (ADC + divisor), en V
V_MIN_SEGURIDAD = 6.0      # 2S a 3.0 V por celda: nunca dividir entre menos que esto
I_DRIVER_PROM_A = 1.2      # TB6612FNG, datasheet: 1.2 A promedio por canal
I_DRIVER_PICO_A = 3.2      # TB6612FNG, datasheet: 3.2 A pico por canal
CAIDA_SEVERA_V = 1.5       # SUPUESTO (prueba de esfuerzo): al arrancar el voltaje cae 1.5 V...
CAIDA_SEVERA_TAU = 0.10    # ...y se recupera con tau = 100 ms
RIZADO_ESTABLE = 0.10      # velocidad baja "estable": rizado pico a pico <= 10 % del target

# Feedforward tal como se pidió: offset = zona muerta.
FF_ESTANDAR = dict(k=K_REF, offset_pwm=PLANTA_REAL["deadzone_pwm"])
# Feedforward "corregido": offset = fricción (es lo que el modelo necesita en estado
# estable: pwm = v/K + F) y el PI recibe la referencia filtrada con la tau del motor.
FF_CORREGIDO = dict(k=K_REF, offset_pwm=PLANTA_REAL["friction_pwm"])
COMP_ESTANDAR = dict(v_nominal=V_REF, sigma_v=SIGMA_ADC_V, v_min=V_MIN_SEGURIDAD, seed=11)

AQUI = os.path.dirname(os.path.abspath(__file__))
CARPETA_GRAFICAS = os.path.join(AQUI, "graficas")


# ---------------------------------------------------------------------------
# Batería
# ---------------------------------------------------------------------------
class Bateria:
    """Fuente con voltaje en circuito abierto (fijo o función del tiempo) y una
    resistencia interna opcional.

    V_terminales = V_abierto(t) - R_interna * (corriente total de los motores)

    Con r_interna_ohm = 0 es una fuente ideal (el voltaje no cae con la carga).
    """

    def __init__(self, v_abierto, r_interna_ohm=0.0, n_motores=N_MOTORES):
        self.v_abierto = v_abierto
        self.r_interna_ohm = r_interna_ohm
        self.n_motores = n_motores

    def v_abierto_en(self, t):
        return float(self.v_abierto(t)) if callable(self.v_abierto) else float(self.v_abierto)

    def voltaje(self, t, i_bateria_por_motor):
        # Suponemos que las dos ruedas piden lo mismo (peor caso: arrancan juntas).
        return self.v_abierto_en(t) - self.r_interna_ohm * self.n_motores * i_bateria_por_motor


def descarga_lineal(v0, v1, t0, t1):
    """Voltaje que baja en línea recta de v0 (en t0) a v1 (en t1)."""
    def v(t):
        x = min(1.0, max(0.0, (t - t0) / (t1 - t0)))
        return v0 + (v1 - v0) * x
    return v


def caida_exponencial(v, dv, tau, t0=0.0):
    """Voltaje v que en t0 cae de golpe dv volts y se recupera con constante tau."""
    def f(t):
        return v if t < t0 else v - dv * math.exp(-(t - t0) / tau)
    return f


# ---------------------------------------------------------------------------
# Planta extendida (subclase: la original no se toca)
# ---------------------------------------------------------------------------
class MotorPlantExtendida(base.MotorPlant):
    """MotorPlant + batería, modo de paro del TB6612, rueda trabada y corriente.

    Parámetros nuevos (todos apagados por defecto):
      * bateria (None = fuente ideal a V_REF): objeto Bateria. El motor recibe
        V_bat en vez de 6 V, así que la "velocidad a la que empuja" el PWM escala
        por V_bat/V_REF. La zona muerta es un VOLTAJE mínimo (30/255*6 = 0.7 V),
        así que en PWM se vuelve 30*6/V_bat. La fricción es un par: no cambia.
      * modo_paro ("freno" = original): qué hace el driver cuando el PWM es 0.
          - "freno": short brake, bornes en corto -> frena con la tau normal
            (así se comporta MotorPlant original).
          - "libre": stop, salidas en alta impedancia -> no hay corriente ni par
            eléctrico; solo frena la parte mecánica:
                tau * dv/dt = -fraccion_libre * v - K * friccion_libre_pwm * signo(v)
      * bloqueo (None): (t_inicio, t_fin) en que la rueda está trabada:
        velocidad real = 0 sin importar el PWM.
      * i_bloqueo_ref_a: corriente de bloqueo a V_REF con PWM 255. Solo sirve para
        estimar la corriente (no cambia la dinámica salvo con r_interna > 0).

    Corriente (modelo de motor DC, en unidades normalizadas):
        I_motor = I_bloqueo * (V_aplicado - fuerza_contraelectromotriz) / V_REF
                = I_bloqueo * (escala*duty - v / (K*255))
        I_batería = duty * I_motor   (la batería solo da corriente en la fase ON)
    """

    def __init__(self, bateria=None, modo_paro="freno", fraccion_libre=FRACCION_LIBRE,
                 friccion_libre_pwm=None, bloqueo=None, i_bloqueo_ref_a=I_BLOQUEO_REF_A,
                 v_referencia=V_REF, **kwargs):
        super().__init__(**kwargs)
        if modo_paro not in ("freno", "libre"):
            raise ValueError("modo_paro debe ser 'freno' o 'libre'")
        self.bateria = bateria
        self.modo_paro = modo_paro
        self.fraccion_libre = fraccion_libre
        self.friccion_libre_pwm = self.friction_pwm if friccion_libre_pwm is None else friccion_libre_pwm
        self.bloqueo = bloqueo
        self.i_bloqueo_ref_a = i_bloqueo_ref_a
        self.v_referencia = v_referencia
        self.t = 0.0
        self.v_bat = bateria.v_abierto_en(0.0) if bateria is not None else v_referencia
        # Diagnóstico del último periodo de control
        self.v_min_periodo = 0.0
        self.i_motor_pico = 0.0
        self.i_bateria = 0.0

    # -- utilidades -------------------------------------------------------
    def escala(self):
        """Cuánto más (o menos) empuja el motor que a V_REF."""
        return self.v_bat / self.v_referencia

    def trabada(self, t):
        return (self.bloqueo is not None
                and self.bloqueo[0] - 1e-9 <= t < self.bloqueo[1] - 1e-9)

    def max_speed(self, max_pwm):
        """Velocidad máxima sostenible con el voltaje actual de la batería."""
        e = self.escala()
        if max_pwm < self.deadzone_pwm / e:
            return 0.0
        return max(0.0, self.gain * (e * max_pwm - self.friction_pwm))

    # -- física -------------------------------------------------------------
    def _paso_libre(self, h):
        """Motor desconectado (stop): sin par eléctrico, solo fricción mecánica."""
        if abs(self.speed) <= 1e-9:
            return 0.0
        fr = self.gain * self.friccion_libre_pwm
        nueva = self.speed + h * (-self.fraccion_libre * self.speed
                                  - math.copysign(fr, self.speed)) / self.tau
        return 0.0 if nueva * self.speed < 0 else nueva

    def step(self, pwm, duration):
        """Igual que MotorPlant.step (mismas ecuaciones, mismo orden de
        operaciones, así que sin efectos da el mismo resultado bit por bit) más
        batería, modo libre, bloqueo y corriente."""
        n = max(1, int(round(duration / self.physics_dt)))
        h = duration / n
        friction = self.gain * self.friction_pwm
        v_max_ref = self.gain * PWM_MAX
        duty = pwm / PWM_MAX
        libre = self.modo_paro == "libre" and abs(pwm) < PWM_CERO
        self.v_min_periodo = abs(self.speed)
        self.i_motor_pico = 0.0
        for _ in range(n):
            escala = self.escala()
            if self.trabada(self.t):
                new_speed = 0.0
            elif libre:
                new_speed = self._paso_libre(h)
            else:
                # --- copia de MotorPlant.step con la escala de batería ---
                effective = 0.0 if abs(pwm) < self.deadzone_pwm / escala else pwm
                drive = self.gain * escala * effective
                if abs(self.speed) > 1e-9:
                    opposing = math.copysign(friction, self.speed)
                    new_speed = self.speed + h * (drive - self.speed - opposing) / self.tau
                    if new_speed * self.speed < 0 and abs(drive) <= friction:
                        new_speed = 0.0
                elif abs(drive) <= friction:
                    new_speed = 0.0
                else:
                    new_speed = h * (drive - math.copysign(friction, drive)) / self.tau
            self.position += 0.5 * (self.speed + new_speed) * h
            self.speed = new_speed

            # Corriente estimada (en modo libre los bornes están abiertos: 0 A).
            i_motor = 0.0 if libre else self.i_bloqueo_ref_a * (escala * duty - new_speed / v_max_ref)
            self.i_bateria = duty * i_motor
            self.t += h
            if self.bateria is not None:
                self.v_bat = self.bateria.voltaje(self.t, self.i_bateria)
            self.v_min_periodo = min(self.v_min_periodo, abs(new_speed))
            self.i_motor_pico = max(self.i_motor_pico, abs(i_motor))
        return self.speed


# ---------------------------------------------------------------------------
# Lazo de control extendido
# ---------------------------------------------------------------------------
def _clamp(v, lo, hi):
    return lo if v < lo else (hi if hi < v else v)


def simular(pid, planta, schedule, duracion_s, ts_ms=TS_MS, retardo_ciclos=0,
            feedforward=None, compensacion=None, filtro_referencia=None):
    """Como base.simulate, con extras opcionales (todos apagados por defecto):

      * ts_ms: periodo del lazo (la planta debe crearse con sample_time = ts_ms/1000).
      * retardo_ciclos: el PWM calculado en el ciclo k se aplica en el k + d.
      * feedforward: dict(k, offset_pwm). PWM_ff = target/k + signo(target)*offset.
      * compensacion: dict(v_nominal, sigma_v, v_min, seed). El comando se
        multiplica por v_nominal / max(V_medido, v_min), con V_medido = V_bat + ruido.
      * filtro_referencia (None): tau en s. El PI ya no recibe el target crudo sino
        el target filtrado con un primer orden de esa tau, o sea, la velocidad que
        el motor alcanzaría solo con el feedforward. Así el PI solo corrige lo que
        el feedforward no adivinó. (Las métricas se siguen midiendo contra el target crudo.)

    El comando final siempre se recorta a ±255 (con el PID original ya viene
    recortado, así que eso no cambia nada).
    """
    n = int(round(duracion_s * 1000 / ts_ms))
    keys = ("t", "target", "target_pid", "speed", "measured", "error", "pwm", "pwm_aplicado",
            "p", "i", "d", "ff", "integral", "v_bat", "v_medido", "corriente", "v_min_periodo",
            "reset")
    log = {k: np.zeros(n) for k in keys}
    cola = deque([0.0] * retardo_ciclos)
    rng_adc = np.random.default_rng(compensacion["seed"]) if compensacion else None
    r_filtrada = 0.0
    a_filtro = 1.0 - math.exp(-ts_ms / 1000.0 / filtro_referencia) if filtro_referencia else None
    for k in range(n):
        now_ms = k * ts_ms
        t = now_ms / 1000.0
        target = base.target_at(schedule, t)
        target_pid = r_filtrada if filtro_referencia else target
        measured = planta.read_encoder()
        u = pid.update(target_pid, measured, now_ms)
        if filtro_referencia:
            r_filtrada += a_filtro * (target - r_filtrada)   # para el siguiente ciclo

        ff = 0.0
        if feedforward and target != 0.0:
            ff = target / feedforward["k"] + math.copysign(feedforward["offset_pwm"], target)
        comando = u + ff

        v_medido = float("nan")
        if compensacion:
            v_medido = planta.v_bat + rng_adc.normal(0.0, compensacion["sigma_v"])
            comando *= compensacion["v_nominal"] / max(v_medido, compensacion["v_min"])
        comando = _clamp(comando, -PWM_MAX, PWM_MAX)

        if retardo_ciclos:
            cola.append(comando)
            aplicado = cola.popleft()
        else:
            aplicado = comando

        row = (t, target, target_pid, planta.speed, measured, target - measured, comando, aplicado,
               pid.p_term, pid.i_term, pid.d_term, ff, pid.integral_error, planta.v_bat,
               v_medido, planta.i_motor_pico, planta.v_min_periodo, float(pid.was_reset))
        for key, value in zip(keys, row):
            log[key][k] = value
        planta.step(aplicado, ts_ms / 1000.0)
    return log


# ---------------------------------------------------------------------------
# Métricas
# ---------------------------------------------------------------------------
def metricas(log, t0, t1, target, ts_ms):
    """step_metrics del base + IAE, TV, tiempo saturado y ruido del PWM."""
    m = base.step_metrics(log, t0, t1, target)
    ts_s = ts_ms / 1000.0
    mask = (log["t"] >= t0 - 1e-9) & (log["t"] < t1 - 1e-9)
    idx = np.nonzero(mask)[0]
    e = log["target"][mask] - log["speed"][mask]
    m["iae"] = float(np.sum(np.abs(e)) * ts_s)
    desde = max(idx[0] - 1, 0)                       # incluye el salto al empezar el tramo
    m["tv"] = float(np.sum(np.abs(np.diff(log["pwm"][desde:idx[-1] + 1]))))
    m["t_sat_ms"] = float(np.sum(np.abs(log["pwm"][mask]) >= PWM_MAX - 1e-9) * ts_ms)
    cola = mask & (log["t"] >= t1 - base.STEADY_WINDOW_S - 1e-9)
    m["ruido_pwm"] = float(np.std(log["pwm"][cola]))
    return m


def correr(nombre, schedule, duracion, planta_kw=None, pid_kw=None, sim_kw=None,
           ts_ms=TS_MS, gains=GANANCIAS, principal=-1, **extra):
    """Arma planta + PID, simula y calcula las métricas de cada tramo."""
    cfg = dict(PLANTA_REAL)
    cfg["sample_time"] = ts_ms / 1000.0
    cfg.update(planta_kw or {})
    planta = MotorPlantExtendida(**cfg)
    pid_kw = dict(pid_kw or {})
    sin_aw = pid_kw.pop("sin_anti_windup", False)
    kp, ki, kd = gains
    # "Sin anti-windup": el PID no conoce los límites (max_output = 0 apaga el
    # clamp y el anti-windup de pid.cpp); el ±255 lo pone simular() afuera.
    pid = base.PIDController(kp, ki, kd, max_output=0.0 if sin_aw else PWM_MAX, **pid_kw)
    log = simular(pid, planta, schedule, duracion, ts_ms=ts_ms, **(sim_kw or {}))
    starts = [s for s, _ in schedule] + [duracion]
    ms = [metricas(log, starts[i], starts[i + 1], schedule[i][1], ts_ms)
          for i in range(len(schedule))]
    caso = dict(nombre=nombre, log=log, metricas=ms, planta=planta, pid=pid, ts_ms=ts_ms,
                gains=gains, schedule=schedule, duracion=duracion, principal=principal,
                sim_kw=sim_kw or {}, sin_aw=sin_aw)
    caso.update(extra)
    return caso


def m_principal(caso):
    return caso["metricas"][caso["principal"]]


def tiempo_hasta(log, t0, condicion):
    """Primer instante >= t0 en que se cumple condicion(i); None si nunca."""
    for i in np.nonzero(log["t"] >= t0 - 1e-9)[0]:
        if condicion(i):
            return float(log["t"][i] - t0)
    return None


# ---------------------------------------------------------------------------
# Comprobación: sin efectos nuevos, todo es idéntico al simulador base
# ---------------------------------------------------------------------------
def verificar_equivalencia():
    sched, dur = [(0.0, 6.0), (2.0, 3.0)], 4.0
    kp, ki, kd = GANANCIAS
    log_base = base.simulate(base.PIDController(kp, ki, kd, max_output=PWM_MAX),
                             base.MotorPlant(**PLANTA_REAL), sched, dur)
    log_nuevo = simular(base.PIDController(kp, ki, kd, max_output=PWM_MAX),
                        MotorPlantExtendida(**PLANTA_REAL), sched, dur)
    exacto = all(np.array_equal(log_base[k], log_nuevo[k])
                 for k in ("t", "target", "speed", "measured", "pwm", "p", "i", "d"))
    # Con una batería ideal de exactamente 6 V también debe salir igual.
    log_6v = simular(base.PIDController(kp, ki, kd, max_output=PWM_MAX),
                     MotorPlantExtendida(bateria=Bateria(V_REF), **PLANTA_REAL), sched, dur)
    exacto_6v = all(np.array_equal(log_base[k], log_6v[k]) for k in ("speed", "pwm"))
    if not (exacto and exacto_6v):
        raise SystemExit("ERROR: la planta extendida sin efectos NO reproduce al simulador base.")
    return "idéntica bit por bit (sin efectos y con batería ideal de 6 V)"


# ---------------------------------------------------------------------------
# GRUPO 1: batería
# ---------------------------------------------------------------------------
def grupo_bateria():
    R = {}
    sched, dur = [(0.0, 6.0), (2.0, 3.0)], 4.0
    for v in (6.0, 7.4, 8.4):
        R[f"{v:.1f}"] = correr(f"Batería {v:.1f} V", sched, dur,
                               planta_kw=dict(bateria=Bateria(v)), mostrar_v=True, principal=0,
                               v_bat=v)
    R["descarga"] = correr("Descarga 8.4 → 7.0 V en 10 s", [(0.0, 6.0)], 10.0,
                           planta_kw=dict(bateria=Bateria(descarga_lineal(8.4, 7.0, 0.0, 10.0))),
                           mostrar_v=True)
    R["caida"] = correr(f"Caída al arrancar (7.4 V, R = {R_INTERNA_CAIDA_OHM} Ω)", [(0.0, 6.0)], 3.0,
                        planta_kw=dict(bateria=Bateria(7.4, r_interna_ohm=R_INTERNA_CAIDA_OHM)),
                        mostrar_v=True)
    R["caida_severa"] = correr(
        f"Caída severa supuesta (7.4 → {7.4 - CAIDA_SEVERA_V:.1f} V, τ {CAIDA_SEVERA_TAU * 1000:.0f} ms)",
        [(0.0, 6.0)], 3.0,
        planta_kw=dict(bateria=Bateria(caida_exponencial(7.4, CAIDA_SEVERA_V, CAIDA_SEVERA_TAU))),
        mostrar_v=True)
    R["caida_ref"] = correr("7.4 V ideal (referencia)", [(0.0, 6.0)], 3.0,
                            planta_kw=dict(bateria=Bateria(7.4)))
    return R


def analisis_descarga(caso, t_desde=2.0):
    """Error medio por ventanas de 0.5 s una vez establecido, y cómo se movió el I."""
    log = caso["log"]
    peor = 0.0
    for a in np.arange(t_desde, caso["duracion"] - 1e-9, 0.5):
        w = (log["t"] >= a) & (log["t"] < a + 0.5)
        peor = max(peor, abs(float(np.mean(log["target"][w] - log["speed"][w]))))
    i_ini = float(log["i"][np.searchsorted(log["t"], t_desde)])
    i_fin = float(np.mean(log["i"][-20:]))
    return dict(peor_error_medio=peor, i_ini=i_ini, i_fin=i_fin,
                pwm_ini=float(np.mean(log["pwm"][(log["t"] >= t_desde) & (log["t"] < t_desde + 0.5)])),
                pwm_fin=float(np.mean(log["pwm"][-20:])))


# ---------------------------------------------------------------------------
# GRUPO 2: escenarios que faltaban
# ---------------------------------------------------------------------------
def evaluar_baja(caso, ventana=2.0):
    """¿Se sostiene la velocidad? Miramos los últimos `ventana` segundos.

    Dos niveles:
      * gira: la rueda nunca toca 0 y el error medio es <= 5 % (puede oscilar).
      * estable: además el rizado pico a pico es <= RIZADO_ESTABLE del target.
    """
    log, dur = caso["log"], caso["duracion"]
    w = log["t"] >= dur - ventana - 1e-9
    v = log["speed"][w]
    objetivo = caso["schedule"][-1][1]
    paradas = int(np.sum(log["v_min_periodo"][w] <= 1e-6))   # periodos en que la rueda tocó 0
    error_medio = float(objetivo - np.mean(v))
    rizado = float(np.ptp(v))
    gira = paradas == 0 and abs(error_medio) <= 0.05 * objetivo
    estable = gira and rizado <= RIZADO_ESTABLE * objetivo
    return dict(objetivo=objetivo, paradas=paradas, error_medio=error_medio, rizado=rizado,
                rizado_pct=100.0 * rizado / objetivo, v_min=float(np.min(log["v_min_periodo"][w])),
                gira=gira, sostiene=estable)


def minima_que_cumple(barrido, clave):
    """La velocidad más baja a partir de la cual TODAS las de arriba cumplen."""
    minima = None
    for r in reversed(barrido):
        if not r[clave]:
            break
        minima = r["objetivo"]
    return minima


def metricas_choque(caso, t0, t1):
    log, ts = caso["log"], caso["ts_ms"]
    antes = np.nonzero(log["t"] < t0 - 1e-9)[0][-1]
    desde = log["t"] >= t0 - 1e-9
    durante = desde & (log["t"] < t1 - 1e-9)
    seg = base.step_metrics(log, t1, caso["duracion"], caso["schedule"][-1][1])
    return dict(
        integral_antes=float(log["integral"][antes]),
        integral_max=float(np.max(log["integral"][desde])),
        i_antes=float(log["i"][antes]),
        i_max=float(np.max(log["i"][desde])),
        sobrepaso_suelta=seg["overshoot_pct"],
        v_pico=float(np.max(log["speed"][log["t"] >= t1 - 1e-9])),
        recuperacion=seg["settling_time"],
        sat_bloqueo_ms=float(np.sum(np.abs(log["pwm"][durante]) >= PWM_MAX - 1e-9) * ts),
        i_motor_bloqueo=float(np.max(log["corriente"][durante])),
    )


def barrido_retardo(max_d=20):
    sched, dur = [(0.0, 6.0), (3.0, 3.0)], 6.0
    wc = GANANCIAS[0] * K_REF / TAU            # cruce de ganancia: 1/tau_cl = 4 rad/s
    filas = []
    for d in range(max_d + 1):
        c = correr(f"retardo {d}", sched, dur, sim_kw=dict(retardo_ciclos=d))
        m0, m1 = c["metricas"]
        t_total = (1 + d) * TS_MS / 1000.0     # ZOH (Ts/2) + ventana del encoder (Ts/2) + d*Ts
        pm = 90.0 - math.degrees(wc * t_total)
        ok = (m1["converged"] and m1["overshoot_pct"] <= REQ_SOBREPASO
              and m0["overshoot_pct"] <= REQ_SOBREPASO)
        filas.append(dict(d=d, ms=d * TS_MS, pm=pm, m0=m0, m1=m1, ok=ok, caso=c))
    return filas


def grupo_escenarios():
    R = {}
    R["reversa"] = correr("Reversa +6 → −6 RPS", [(0.0, 6.0), (2.0, -6.0)], 4.0)
    for v in (0.5, 0.8, 1.0):
        R[f"baja_{v}"] = correr(f"Velocidad baja {v} RPS", [(0.0, v)], 4.0)
    R["barrido_baja"] = []
    for v in np.round(np.arange(0.30, 1.201, 0.05), 2):
        c = correr(f"{v}", [(0.0, float(v))], 5.0)
        R["barrido_baja"].append(evaluar_baja(c))
    R["v_min_gira"] = minima_que_cumple(R["barrido_baja"], "gira")
    R["v_min_estable"] = minima_que_cumple(R["barrido_baja"], "sostiene")

    # Escalón grande: 95 % de la velocidad máxima (lo pedido) y, para que el
    # anti-windup de verdad trabaje, un target inalcanzable (110 %): el PWM se
    # queda pegado en 255 y el integral tiene 2 s para "inflarse".
    vmax = MotorPlantExtendida(**PLANTA_REAL).max_speed(PWM_MAX)
    t_sat, t_inal = round(0.95 * vmax, 2), round(1.10 * vmax, 2)
    R["t_sat"], R["t_inal"], R["vmax"] = t_sat, t_inal, vmax
    sched = [(0.0, t_sat), (2.0, 3.0)]
    R["sat_fw"] = correr(f"Escalón 95 %: 0 → {t_sat} RPS (anti-windup firmware)", sched, 4.0,
                         principal=0)
    R["sat_sin"] = correr(f"Escalón 95 %: 0 → {t_sat} RPS (SIN anti-windup)", sched, 4.0,
                          pid_kw=dict(sin_anti_windup=True), principal=0)
    sched = [(0.0, t_inal), (2.0, 3.0)]
    R["inal_fw"] = correr(f"Inalcanzable 110 %: {t_inal} → 3 RPS (anti-windup firmware)", sched,
                          4.0, principal=1)
    R["inal_sin"] = correr(f"Inalcanzable 110 %: {t_inal} → 3 RPS (SIN anti-windup)", sched, 4.0,
                           pid_kw=dict(sin_anti_windup=True), principal=1)
    for k in ("sat_fw", "sat_sin", "inal_fw", "inal_sin"):
        log = R[k]["log"]
        R[k]["i_max"] = float(np.max(log["i"]))
        R[k]["integral_max"] = float(np.max(log["integral"]))

    bloq = (1.5, 1.8)
    R["bloqueo"] = bloq
    R["choque_fw"] = correr("Choque 300 ms (anti-windup firmware)", [(0.0, 6.0)], 4.0,
                            planta_kw=dict(bloqueo=bloq))
    R["choque_sin"] = correr("Choque 300 ms (SIN anti-windup)", [(0.0, 6.0)], 4.0,
                             planta_kw=dict(bloqueo=bloq), pid_kw=dict(sin_anti_windup=True))
    R["choque_84"] = correr("Choque 300 ms a 8.4 V", [(0.0, 6.0)], 4.0,
                            planta_kw=dict(bloqueo=bloq, bateria=Bateria(8.4)))
    for k in ("choque_fw", "choque_sin", "choque_84"):
        R[k]["choque"] = metricas_choque(R[k], *bloq)

    R["barrido_retardo"] = barrido_retardo()
    for d in (0, 1, 2):
        c = R["barrido_retardo"][d]["caso"]
        c["nombre"] = f"Retardo {d} ciclo{'s' if d != 1 else ''} ({d * TS_MS} ms)"
        c["principal"] = 1
        R[f"retardo_{d}"] = c
    falla = next((f for f in R["barrido_retardo"] if not f["ok"]), None)
    R["retardo_falla"] = falla
    if falla is not None:
        falla["caso"]["nombre"] = f"Retardo {falla['d']} ciclos ({falla['ms']} ms): primero que falla"
        falla["caso"]["principal"] = 1
    return R


# ---------------------------------------------------------------------------
# GRUPO 3: modo freno vs. modo libre
# ---------------------------------------------------------------------------
def desaceleracion_lazo_abierto(**planta_kw):
    """Motor a 6 RPS, PWM = 0 de golpe. Tiempo hasta 3 RPS y hasta parar."""
    cfg = dict(PLANTA_REAL)
    cfg.update(planta_kw)
    p = MotorPlantExtendida(**cfg)
    p.speed = 6.0
    t, t3, t0 = 0.0, None, None
    while t < 10.0:
        p.step(0.0, 0.001)
        t += 0.001
        if t3 is None and p.speed <= 3.0:
            t3 = t
        if p.speed <= 1e-6:
            t0 = t
            break
    return t3, t0


def grupo_paro():
    R = {}
    una = dict(one_direction_only=True)   # el PID no puede pedir reversa: recorta a 0
    # 6 -> 0 y luego otra vez a 6: el re-arranque muestra lo que dejó el integral.
    sched_60 = [(0.0, 6.0), (2.0, 0.0), (4.0, 6.0)]
    for modo in ("freno", "libre"):
        R[f"{modo}_60"] = correr(f"6 → 0 → 6 RPS, modo {modo}", sched_60, 6.0,
                                 planta_kw=dict(modo_paro=modo), pid_kw=una, principal=1)
        R[f"{modo}_63"] = correr(f"6 → 3 RPS, modo {modo}", [(0.0, 6.0), (2.0, 3.0)], 4.5,
                                 planta_kw=dict(modo_paro=modo), pid_kw=una, principal=1)
    R["bidir_60"] = correr("6 → 0 → 6 RPS, PID bidireccional", sched_60, 6.0, principal=1)
    for k in ("freno_60", "libre_60", "bidir_60", "freno_63", "libre_63"):
        log = R[k]["log"]
        para = R[k]["schedule"][1][1] == 0.0
        R[k]["t_parado"] = (tiempo_hasta(log, 2.0, lambda i: log["v_min_periodo"][i] <= 1e-6)
                            if para else None)
        R[k]["t_a_3"] = tiempo_hasta(log, 2.0, lambda i: log["speed"][i] <= 3.0 + BANDA * 3.0)
        tramo = (log["t"] >= 2.0 - 1e-9) & (log["t"] < 4.0 - 1e-9)
        R[k]["pwm_min_despues"] = float(np.min(log["pwm"][tramo]))
        R[k]["ciclos_pwm_cero"] = int(np.sum(np.abs(log["pwm"][tramo]) < PWM_CERO))
        fin = np.nonzero(tramo)[0][-1]
        R[k]["integral_parado"] = float(log["integral"][fin])
        R[k]["i_parado"] = float(log["i"][fin])
        R[k]["rearranque"] = (tiempo_hasta(log, 4.0, lambda i: log["speed"][i] > 0.1)
                              if para else None)

    R["lazo_abierto"] = []
    for etiqueta, kw in (
            ("Freno (short brake)", dict(modo_paro="freno")),
            ("Libre, fracción mecánica 0.1", dict(modo_paro="libre", fraccion_libre=0.1)),
            ("Libre, fracción mecánica 0.2 (usada)", dict(modo_paro="libre", fraccion_libre=0.2)),
            ("Libre, fracción mecánica 0.4", dict(modo_paro="libre", fraccion_libre=0.4)),
            (f"Libre + autobloqueo (fricción {FRICCION_AUTOBLOQUEO_PWM:.0f})",
             dict(modo_paro="libre", fraccion_libre=0.2, friccion_libre_pwm=FRICCION_AUTOBLOQUEO_PWM))):
        t3, t0 = desaceleracion_lazo_abierto(**kw)
        R["lazo_abierto"].append(dict(modo=etiqueta, t3=t3, t0=t0))
    return R


# ---------------------------------------------------------------------------
# GRUPO 4: feedforward y compensación de batería
# ---------------------------------------------------------------------------
VARIANTES = (
    ("PI", {}),
    ("PI + FF", dict(feedforward=FF_ESTANDAR)),
    ("PI + comp", dict(compensacion=COMP_ESTANDAR)),
    ("PI + FF + comp", dict(feedforward=FF_ESTANDAR, compensacion=COMP_ESTANDAR)),
    # Extra (no estaba en la lista): cómo se arregla el feedforward.
    ("FF corregido + comp", dict(feedforward=FF_CORREGIDO, compensacion=COMP_ESTANDAR,
                                 filtro_referencia=TAU)),
)
ESCENARIOS_FF = (
    ("arranque", "Arranque 0 → 6 (7.4 V)", [(0.0, 6.0)], 3.0, Bateria(7.4), 0),
    ("cambio", "Cambio 6 → 3 (7.4 V)", [(0.0, 6.0), (2.0, 3.0)], 4.0, Bateria(7.4), 1),
    ("baja", "Velocidad baja 0.8 (7.4 V)", [(0.0, 0.8)], 4.0, Bateria(7.4), 0),
    ("descarga", "Descarga 8.4 → 7.0 V, 6 RPS", [(0.0, 6.0)], 10.0,
     Bateria(descarga_lineal(8.4, 7.0, 0.0, 10.0)), 0),
)


def grupo_ff():
    R = {}
    for clave, titulo, sched, dur, bat, principal in ESCENARIOS_FF:
        for variante, sim_kw in VARIANTES:
            c = correr(f"{titulo} · {variante}", sched, dur, planta_kw=dict(bateria=bat),
                       sim_kw=sim_kw, principal=principal, mostrar_v=(clave == "descarga"),
                       escenario=clave, variante=variante)
            if clave == "descarga":
                c["descarga"] = analisis_descarga(c)
            if clave == "baja":
                c["baja"] = evaluar_baja(c)
            R[(clave, variante)] = c
    return R


# ---------------------------------------------------------------------------
# GRUPO 5: lazo a 10 ms y encoder x4
# ---------------------------------------------------------------------------
def resolucion(ppr, ts_ms):
    """RPS que vale un pulso en una ventana de ts_ms."""
    return 1.0 / (ppr * ts_ms / 1000.0)


def grupo_10ms():
    # Ganancia "recalculada": con 10 ms y x4 cada pulso vale menos RPS, así que
    # podemos subir Kp hasta que un pulso mueva el PWM lo mismo que hoy
    # (Kp * resolución constante). Eso da una tau_cl más chica.
    tau_cl_rapida = base.DESIRED_TAU_CL * resolucion(PPR_X4, 10) / resolucion(PPR_X1, TS_MS)
    gan_rapidas = base.tune_pi_pole_cancellation(K_REF, TAU, tau_cl_rapida)
    configs = (
        ("25 ms · x1 (294)", 25, PPR_X1, GANANCIAS),
        ("25 ms · x4 (1176)", 25, PPR_X4, GANANCIAS),
        ("10 ms · x1 (294)", 10, PPR_X1, GANANCIAS),
        ("10 ms · x4 (1176)", 10, PPR_X4, GANANCIAS),
        (f"10 ms · x4, Kp recalculado (τcl {tau_cl_rapida:.3f} s)", 10, PPR_X4, gan_rapidas),
    )
    R = {"tau_cl_rapida": tau_cl_rapida, "gan_rapidas": gan_rapidas, "casos": []}
    for nombre, ts, ppr, g in configs:
        c = correr(nombre, [(0.0, 6.0), (2.0, 3.0)], 4.0, planta_kw=dict(pulses_per_rev=ppr),
                   ts_ms=ts, gains=g, principal=0, ppr=ppr,
                   res=resolucion(ppr, ts), pwm_por_pulso=g[0] * resolucion(ppr, ts))
        log = c["log"]
        c["tv_total"] = float(np.sum(np.abs(np.diff(log["pwm"]))))
        c["ruido_medio"] = float(np.mean([m["ruido_pwm"] for m in c["metricas"]]))
        R["casos"].append(c)
    return R


# ---------------------------------------------------------------------------
# Gráficas (mismo estilo que base.plot_results)
# ---------------------------------------------------------------------------
C_FF, C_VBAT = "#7b61c9", "#c0506a"


def _t(v):
    return "—" if v is None else f"{v:.2f} s"


def _texto_metricas(caso):
    m = m_principal(caso)
    pref = "" if len(caso["metricas"]) == 1 else f"{m['y0']:.1f}→{m['target']:.1f}: "
    return (f"{pref}sobrepaso {m['overshoot_pct']:.1f} % · establec. {_t(m['settling_time'])}"
            f" · IAE {m['iae']:.3f}")


def graficar(casos, ruta, titulo, columnas=None):
    """Una columna por caso: (a) velocidad real, medida y target (+ V_bat si
    aplica); (b) PWM y términos P, I, D (+ FF si aplica). Si hay más casos que
    columnas, se acomodan en varias bandas."""
    n = len(casos)
    c = min(columnas or n, n)
    b = math.ceil(n / c)
    # Cuántas entradas tendrá la leyenda y cuántas filas ocupa (para dejarle espacio arriba).
    entradas = (7 + any(np.any(k["log"]["ff"] != 0.0) for k in casos)
                + any(k.get("mostrar_v") for k in casos))
    ancho = 4.7 * c
    ncol = min(entradas, max(3, int(ancho / 1.7)))
    filas_leyenda = math.ceil(entradas / ncol)
    alto = 6.2 * b + 0.95 + 0.25 * filas_leyenda
    fig = plt.figure(figsize=(ancho, alto), facecolor=base.SURFACE)
    exterior = fig.add_gridspec(b, 1, hspace=0.24, top=1 - (0.95 + 0.25 * filas_leyenda) / alto,
                                bottom=0.55 / alto,
                                left=0.045 if c > 3 else 0.08, right=0.975)
    bandas = [exterior[i].subgridspec(2, c, hspace=0.1, wspace=0.26) for i in range(b)]
    leyenda = {}
    for idx, caso in enumerate(casos):
        fila, col = divmod(idx, c)
        log = caso["log"]
        t = log["t"]
        ax = fig.add_subplot(bandas[fila][0, col])
        base._style_axis(ax)
        ax.step(t, log["measured"], where="post", color=base.MUTED, linewidth=0.8, alpha=0.7,
                label="Medida por el encoder")
        ax.step(t, log["target"], where="post", color=base.INK, linewidth=1.2,
                linestyle=(0, (4, 3)), label="Target")
        ax.plot(t, log["speed"], color=base.C_SPEED, linewidth=2.0, label="Velocidad real")
        ax.set_title(caso["nombre"], loc="left", fontsize=9.5, color=base.INK,
                     fontweight="bold", pad=19)
        ax.text(0.0, 1.025, _texto_metricas(caso), transform=ax.transAxes, fontsize=7.8,
                color=base.INK_2)
        ax.tick_params(labelbottom=False)
        if col == 0:
            ax.set_ylabel("(a) Velocidad (RPS)", fontsize=9, color=base.INK_2)
        if caso.get("mostrar_v"):
            ax2 = ax.twinx()
            ax2.plot(t, log["v_bat"], color=C_VBAT, linewidth=1.1, alpha=0.85, label="V batería")
            vmin, vmax = float(np.min(log["v_bat"])), float(np.max(log["v_bat"]))
            ax2.set_ylim(min(5.5, vmin - 0.3), max(9.0, vmax + 0.3))
            ax2.tick_params(colors=C_VBAT, labelsize=7.5, length=0)
            for side in ("top", "left", "bottom"):
                ax2.spines[side].set_visible(False)
            ax2.spines["right"].set_color(base.AXIS)
            for h, lab in zip(*ax2.get_legend_handles_labels()):
                leyenda.setdefault(lab, h)

        ax_u = fig.add_subplot(bandas[fila][1, col], sharex=ax)
        base._style_axis(ax_u)
        ax_u.axhline(PWM_MAX, color=base.INK_2, linewidth=1.0, linestyle=(0, (2, 2)))
        ax_u.axhline(-PWM_MAX, color=base.INK_2, linewidth=1.0, linestyle=(0, (2, 2)))
        ax_u.step(t, log["p"], where="post", color=base.C_P, linewidth=1.3, label="Término P")
        ax_u.step(t, log["i"], where="post", color=base.C_I, linewidth=1.3, label="Término I")
        ax_u.step(t, log["d"], where="post", color=base.C_D, linewidth=1.3, label="Término D")
        if np.any(log["ff"] != 0.0):
            ax_u.step(t, log["ff"], where="post", color=C_FF, linewidth=1.3, label="Feedforward")
        ax_u.step(t, log["pwm"], where="post", color=base.INK, linewidth=1.9, label="PWM al driver")
        lim = max(PWM_MAX * 1.15, 1.05 * float(np.max(np.abs(np.r_[log["p"], log["i"]]))))
        ax_u.set_ylim(-lim, lim)
        ax_u.set_xlabel("Tiempo (s)", fontsize=9, color=base.INK_2)
        if col == 0:
            ax_u.set_ylabel("(b) PWM y términos del PID", fontsize=9, color=base.INK_2)
        g = caso["gains"]
        ax_u.text(0.99, 0.03, f"Kp {g[0]:.1f} · Ki {g[1]:.1f} · Ts {caso['ts_ms']} ms",
                  transform=ax_u.transAxes, ha="right", fontsize=7.5, color=base.MUTED)
        for a in (ax, ax_u):
            for h, lab in zip(*a.get_legend_handles_labels()):
                leyenda.setdefault(lab, h)

    leg = fig.legend(list(leyenda.values()), list(leyenda.keys()), loc="upper right",
                     ncol=ncol, fontsize=8.5, frameon=False,
                     bbox_to_anchor=(0.975, 1 - 0.45 / alto))
    for text in leg.get_texts():
        text.set_color(base.INK_2)
    fig.suptitle(titulo, x=0.012, y=1 - 0.2 / alto, ha="left", va="top", fontsize=13,
                 color=base.INK, fontweight="bold")
    fig.savefig(ruta, dpi=130, facecolor=base.SURFACE)
    plt.close(fig)


# ---------------------------------------------------------------------------
# Tablas
# ---------------------------------------------------------------------------
COLUMNAS = ("Caso", "Tramo", "Sobrep. %", "Subida s", "Establec. s", "Error final",
            "Rizado", "PWM máx", "IAE", "TV", "Sat. ms", "Ruido PWM")


def _n(v, fmt="{:.2f}"):
    return "—" if v is None else fmt.format(v)


def filas_de(casos, todos_los_tramos=True):
    filas = []
    for caso in casos:
        tramos = caso["metricas"] if todos_los_tramos else [m_principal(caso)]
        for m in tramos:
            filas.append((caso["nombre"], f"{m['y0']:.2f}→{m['target']:.2f}",
                          _n(m["overshoot_pct"], "{:.1f}"), _n(m["rise_time"], "{:.3f}"),
                          _n(m["settling_time"], "{:.3f}"), _n(m["ss_error"], "{:+.3f}"),
                          _n(m["ripple_pp"], "{:.3f}"), _n(m["pwm_max"], "{:.0f}"),
                          _n(m["iae"], "{:.3f}"), _n(m["tv"], "{:.0f}"),
                          _n(m["t_sat_ms"], "{:.0f}"), _n(m["ruido_pwm"], "{:.2f}")))
    return filas


def tabla_consola(columnas, filas):
    anchos = [max(len(str(c)), *(len(str(f[i])) for f in filas)) for i, c in enumerate(columnas)]
    linea = " | ".join(str(c).ljust(anchos[i]) if i == 0 else str(c).rjust(anchos[i])
                       for i, c in enumerate(columnas))
    print(linea)
    print("-" * len(linea))
    for f in filas:
        print(" | ".join(str(v).ljust(anchos[i]) if i == 0 else str(v).rjust(anchos[i])
                         for i, v in enumerate(f)))


def tabla_md(columnas, filas):
    out = ["| " + " | ".join(columnas) + " |",
           "|" + "|".join("---" if i == 0 else "---:" for i in range(len(columnas))) + "|"]
    for f in filas:
        out.append("| " + " | ".join(str(v) for v in f) + " |")
    return "\n".join(out)


class Reporte:
    """Imprime en consola y va armando el Markdown al mismo tiempo."""

    def __init__(self):
        self.md = []

    def titulo(self, texto, nivel=2):
        print("\n" + "=" * 100 + f"\n{texto.upper()}\n" + "=" * 100)
        self.md.append(f"\n{'#' * nivel} {texto}\n")

    def texto(self, texto):
        print(texto)
        self.md.append(texto + "\n")

    def tabla(self, columnas, filas):
        tabla_consola(columnas, filas)
        self.md.append(tabla_md(columnas, filas) + "\n")

    def imagen(self, ruta, alt):
        rel = os.path.relpath(ruta, AQUI)
        print(f"  Gráfica: {ruta}")
        self.md.append(f"![{alt}]({rel})\n")


# ---------------------------------------------------------------------------
# Conclusiones (salen de los números)
# ---------------------------------------------------------------------------
def pct(a, b):
    return 100.0 * (a - b) / b if b else float("nan")


def _t_o(v, nunca="no se recupera en la ventana simulada"):
    return nunca if v is None else f"{v:.2f} s"


def conclusiones(RB, RE, RP, RF, RT):
    c = []
    F = PLANTA_REAL["friction_pwm"]

    # 1. ¿Las ganancias de 6 V sirven con 2S? ---------------------------------
    b6, b74, b84 = (m_principal(RB[k]) for k in ("6.0", "7.4", "8.4"))
    ok_2s = all(m["converged"] and m["overshoot_pct"] <= REQ_SOBREPASO
                and m["settling_time"] is not None and m["settling_time"] <= REQ_ESTABLEC
                for m in (b74, b84))
    ruido_mv = {k: 1000.0 * np.mean([m["ruido_pwm"] for m in RB[k]["metricas"]]) / PWM_MAX * float(k)
                for k in ("6.0", "7.4", "8.4")}
    pwm6 = {k: 6.0 / (K_REF * float(k) / V_REF) + F for k in ("6.0", "7.4", "8.4")}
    tcl = {k: TAU / (GANANCIAS[0] * K_REF * float(k) / V_REF) for k in ("7.4", "8.4")}
    ref, cai, sev = (m_principal(RB[k]) for k in ("caida_ref", "caida", "caida_severa"))
    v_cai = float(np.min(RB["caida"]["log"]["v_bat"]))
    ok_caidas = all(m["converged"] and m["overshoot_pct"] <= REQ_SOBREPASO for m in (cai, sev))
    c.append(
        f"**1. ¿Las ganancias de 6 V sirven con una batería 2S?** {'Sí.' if ok_2s else 'No del todo.'} "
        f"Con 7.4 V y 8.4 V el lazo converge y se establece en {_t(b74['settling_time'])} y "
        f"{_t(b84['settling_time'])} (a 6 V, {_t(b6['settling_time'])}), con sobrepaso de "
        f"{b74['overshoot_pct']:.1f} % y {b84['overshoot_pct']:.1f} %. La batería multiplica la ganancia "
        f"del lazo por V/6 (×{7.4 / V_REF:.2f} y ×{8.4 / V_REF:.2f}). Como el cero del PI sigue "
        f"cancelando el polo del motor, el lazo solo se vuelve más rápido (τcl {tcl['7.4']:.2f} s y "
        f"{tcl['8.4']:.2f} s en vez de {TAU:.2f} s) y no oscila. Sostener 6 RPS pide menos PWM "
        f"({pwm6['6.0']:.0f} → {pwm6['7.4']:.0f} → {pwm6['8.4']:.0f}), así que sobra margen antes de "
        f"saturar. El costo es el ruido en volts que recibe el motor: σ ≈ {ruido_mv['6.0']:.0f} / "
        f"{ruido_mv['7.4']:.0f} / {ruido_mv['8.4']:.0f} mV, porque cada unidad de PWM vale más volts. "
        f"La caída por resistencia interna (mínimo {v_cai:.2f} V) y una caída severa supuesta a "
        f"{7.4 - CAIDA_SEVERA_V:.1f} V {'no lo desestabilizan' if ok_caidas else 'sí lo afectan'}: "
        f"se establece en {_t(cai['settling_time'])} y {_t(sev['settling_time'])} contra "
        f"{_t(ref['settling_time'])} con batería ideal.")

    # 2. ¿Hace falta compensar la batería? ------------------------------------
    dpi, dco = RF[("descarga", "PI")]["descarga"], RF[("descarga", "PI + comp")]["descarga"]
    a_pi, a_co = m_principal(RF[("arranque", "PI")]), m_principal(RF[("arranque", "PI + comp")])
    d_co = m_principal(RF[("descarga", "PI + comp")])
    banda = BANDA * 6.0
    necesaria = dpi["peor_error_medio"] > banda or not ok_2s
    c.append(
        f"**2. ¿Hace falta compensar la batería?** "
        + ("Sí: sin compensar el error se sale de la banda. "
           if necesaria else "Para que funcione, no; para que sea predecible, sí conviene. ")
        + f"Durante la descarga de 8.4 a 7.0 V el integral absorbe el cambio solo (el término I pasa "
        f"de {dpi['i_ini']:.0f} a {dpi['i_fin']:.0f} PWM) y el peor error medio es "
        f"{dpi['peor_error_medio']:.3f} RPS, {'dentro' if dpi['peor_error_medio'] <= banda else 'fuera'} "
        f"de la banda de ±2 % ({banda:.2f} RPS). Ese pequeño error constante es lo esperado: un PI "
        f"sigue una rampa con error ≈ (pendiente de la rampa)·τcl. Compensando, el error baja a "
        f"{dco['peor_error_medio']:.3f} RPS y el integral casi no se mueve ({dco['i_ini']:.0f} → "
        f"{dco['i_fin']:.0f}). Ojo: compensar no hace más rápido al lazo, lo regresa a la τcl de "
        f"diseño. A 7.4 V el arranque se establece en {_t(a_co['settling_time'])} compensando, contra "
        f"{_t(a_pi['settling_time'])} sin compensar; a 8.4 V, en {_t(d_co['settling_time'])}, casi "
        f"igual que a 6 V ({_t(b6['settling_time'])}). Sin compensar, el establecimiento va de "
        f"{_t(b6['settling_time'])} a {_t(b84['settling_time'])} según el voltaje. Recomendación: "
        f"compensar y, si quieres un lazo más rápido, bajar τcl en la sintonía. Así la rapidez la "
        f"decides tú y no el estado de la batería.")

    # 3. ¿Conviene el feedforward? ----------------------------------------------
    detalle, gana, peor = [], 0, []
    for clave, *_ in ESCENARIOS_FF:
        a, f = m_principal(RF[(clave, "PI")]), m_principal(RF[(clave, "PI + FF")])
        p = pct(f["iae"], a["iae"])
        gana += p < -5
        if p > 5:
            peor.append(clave)
        detalle.append(f"{clave}: IAE {a['iae']:.3f} → {f['iae']:.3f} ({p:+.0f} %), sobrepaso "
                       f"{a['overshoot_pct']:.1f} → {f['overshoot_pct']:.1f} %")
    sob_ff = max(m_principal(RF[(k, "PI + FF")])["overshoot_pct"] for k, *_ in ESCENARIOS_FF)
    sob_ffc = max(m_principal(RF[(k, "PI + FF + comp")])["overshoot_pct"] for k, *_ in ESCENARIOS_FF)
    sob_cor = max(m_principal(RF[(k, "FF corregido + comp")])["overshoot_pct"] for k, *_ in ESCENARIOS_FF)
    cor_vs = []
    for clave, *_ in ESCENARIOS_FF:
        b, k = m_principal(RF[(clave, "PI + comp")]), m_principal(RF[(clave, "FF corregido + comp")])
        cor_vs.append(f"{clave} {b['iae']:.3f} → {k['iae']:.3f}")
    cambios_cor = {k: pct(m_principal(RF[(k, "FF corregido + comp")])["iae"],
                          m_principal(RF[(k, "PI + comp")])["iae"]) for k, *_ in ESCENARIOS_FF}
    iae_cor = float(np.mean(list(cambios_cor.values())))
    mejor_cor = min(cambios_cor, key=cambios_cor.get)
    grado = "claro" if iae_cor < -20 else ("moderado" if iae_cor < -5 else "chico")
    conviene = gana >= 3 and sob_ff <= REQ_SOBREPASO
    c.append(
        f"**3. ¿Conviene el feedforward?** "
        + ("Sí. " if conviene else "Tal como está planteado, no. ")
        + f"Sumado al PI actual: {'; '.join(detalle)}. Mejora el IAE en {gana} de 4 escenarios"
        + (f" y lo empeora en {', '.join(peor)}" if peor else "")
        + f"; el sobrepaso llega a {sob_ff:.1f} % ({sob_ffc:.1f} % compensando la batería). La causa "
        f"es de diseño. Con la cancelación polo-cero (Kp·K = 1) el término P ya salta justo al PWM de "
        f"estado estable, así que el FF duplica ese salto: en el modelo lineal la respuesta queda "
        f"(2τs+1)/(τs+1)², con {100 * math.exp(-2):.1f} % de sobrepaso aunque el FF sea perfecto. "
        f"A eso se suman dos errores del propio FF: el offset de {FF_ESTANDAR['offset_pwm']:.0f} PWM "
        f"es la zona muerta, pero en estado estable el motor solo necesita la fricción ({F:.0f} PWM); "
        f"y sin compensar, K cambia con la batería. La variante extra «FF corregido + comp» (offset = "
        f"fricción y el PI recibe la referencia filtrada con τ) baja el sobrepaso máximo a "
        f"{sob_cor:.1f} %, con IAE {'; '.join(cor_vs)} contra «PI + comp» ({iae_cor:+.0f} % en "
        f"promedio; donde más ayuda es en «{mejor_cor}», {cambios_cor[mejor_cor]:+.0f} %). Si usas "
        f"FF, hazlo así. Con esta sintonía el beneficio es {grado}: el FF corregido no acelera el "
        f"lazo (el filtro usa la misma τ), lo que hace es quitarle trabajo al integral, que ya no "
        f"tiene que sostener el PWM. Rinde más si bajas Kp para tener menos ruido o si la referencia "
        f"cambia en rampas.")

    # 4. ¿Freno o libre? ------------------------------------------------------
    f60, l60, b60, f63, l63 = (RP[k] for k in ("freno_60", "libre_60", "bidir_60", "freno_63", "libre_63"))
    la = RP["lazo_abierto"]
    freno = la[0]
    libre = [r for r in la if "(usada)" in r["modo"]][0]
    auto = [r for r in la if "autobloqueo" in r["modo"]][0]
    freno_gana = (f60["t_parado"] or 99) <= (l60["t_parado"] or 99)
    zona = PLANTA_REAL["deadzone_pwm"]
    iae63 = (m_principal(f63)["iae"], m_principal(l63)["iae"])
    c.append(
        f"**4. ¿Freno o modo libre?** {'Freno (short brake).' if freno_gana else 'Libre.'} "
        f"De 6 a 0 RPS, con el PID de una sola dirección, la rueda se detiene en {_t(f60['t_parado'])} "
        f"en freno y en {_t(l60['t_parado'])} en libre. En lazo abierto, el modo libre tarda "
        f"{_t(libre['t0'])} (o {_t(auto['t0'])} si el autobloqueo del sinfín frena mucho), contra "
        f"{_t(freno['t0'])} en freno. De 6 a 3 RPS el modo "
        + ("no cambia nada" if abs(iae63[0] - iae63[1]) < 0.01 * iae63[0] else "cambia poco")
        + f": el PI nunca baja el PWM a 0 (mínimo {f63['pwm_min_despues']:.0f}) y el IAE es "
        f"{iae63[0]:.3f} contra {iae63[1]:.3f}. Además, el modo libre empeora un error del firmware. "
        f"Con one_direction_only, el anti-windup no ve el recorte a 0, así que mientras la rueda frena "
        f"el integral sigue bajando. En freno el término I queda en {f60['i_parado']:+.0f} PWM y la "
        f"rueda vuelve a moverse {_t(f60['rearranque'])} después de "
        f"pedirle 6 RPS; en libre baja a {l60['i_parado']:+.0f} PWM y tarda {_t(l60['rearranque'])} en "
        f"volver a arrancar. "
        + (f"Con el PID bidireccional el PWM solo llega a {b60['pwm_min_despues']:.0f}, dentro de la "
           f"zona muerta de {zona:.0f}, así que en la práctica también frena en corto: se detiene en "
           f"{_t(b60['t_parado'])}. "
           if abs(b60["pwm_min_despues"]) < zona else
           f"Con el PID bidireccional se usa PWM negativo ({b60['pwm_min_despues']:.0f}) y se detiene en "
           f"{_t(b60['t_parado'])}. ")
        + "Por último, el freno es lo que el TB6612 ya hace en cada fase apagada del PWM, así que el "
          "motor se comporta igual en marcha y al parar.")

    # 5. ¿10 ms? ----------------------------------------------------------------
    r25x1, r25x4, r10x1, r10x4, r10r = RT["casos"]
    s = {k["nombre"]: m_principal(k)["settling_time"] for k in RT["casos"]}
    acelera_igual = (s[r10x4["nombre"]] or 9) < 0.9 * (s[r25x1["nombre"]] or 9)
    acelera_rec = (s[r10r["nombre"]] or 9) < 0.9 * (s[r25x1["nombre"]] or 9)
    c.append(
        f"**5. ¿Conviene bajar a 10 ms?** "
        + ("Sí, con el encoder en x4." if acelera_igual else
           ("Solo si además subes Kp, y siempre con el encoder en x4." if acelera_rec else "No."))
        + f" Con las mismas ganancias la rapidez casi no cambia: se establece en "
        f"{_t(s[r25x1['nombre']])} a 25 ms y en {_t(s[r10x4['nombre']])} a 10 ms, porque la rapidez la "
        f"marca τcl = {base.DESIRED_TAU_CL} s y no el muestreo. Lo que cambia es el ruido (σ del PWM / "
        f"TV): 25 ms x1 {r25x1['ruido_medio']:.2f} / {r25x1['tv_total']:.0f}; 25 ms x4 "
        f"{r25x4['ruido_medio']:.2f} / {r25x4['tv_total']:.0f}; 10 ms x1 {r10x1['ruido_medio']:.2f} / "
        f"{r10x1['tv_total']:.0f}; 10 ms x4 {r10x4['ruido_medio']:.2f} / {r10x4['tv_total']:.0f}. "
        f"Pasar a x4 es la mejora más barata: a 25 ms deja el ruido en el "
        f"{100 * r25x4['ruido_medio'] / r25x1['ruido_medio']:.0f} %. Bajar a 10 ms con x1 lo multiplica "
        f"por {r10x1['ruido_medio'] / r25x1['ruido_medio']:.1f}, porque cada pulso vale "
        f"{r10x1['res']:.3f} RPS y mueve el PWM {r10x1['pwm_por_pulso']:.1f} unidades. 10 ms sirve si "
        f"quieres un lazo más rápido: con x4 puedes subir Kp a {r10r['gains'][0]:.1f} (τcl "
        f"{RT['tau_cl_rapida']:.3f} s) y establecer en {_t(s[r10r['nombre']])} en vez de "
        f"{_t(s[r25x1['nombre']])}, con ruido {r10r['ruido_medio']:.2f} y "
        f"{sum(m['t_sat_ms'] for m in r10r['metricas']):.0f} ms de saturación. El ESP32-S3 cuenta x4 en "
        f"hardware con su periférico PCNT, sin cargar el CPU.")

    # 6. Retardo ------------------------------------------------------------------
    barrido = RE["barrido_retardo"]
    ultimo_ok = max((f["d"] for f in barrido if f["ok"]), default=0)
    falla = RE["retardo_falla"]
    inestable = next((f for f in barrido if f["m1"]["settling_time"] is None), None)
    r0, r1, r2 = (barrido[d]["m1"] for d in (0, 1, 2))
    wc = GANANCIAS[0] * K_REF / TAU
    c.append(
        f"**6. ¿Cuánto retardo aguanta el lazo?** Hasta {ultimo_ok} ciclos ({ultimo_ok * TS_MS} ms) "
        f"de retardo extra cumple sobrepaso ≤ {REQ_SOBREPASO:.0f} % y converge"
        + (f"; con {falla['d']} ciclos ({falla['ms']} ms) el sobrepaso ya es "
           f"{max(falla['m0']['overshoot_pct'], falla['m1']['overshoot_pct']):.1f} %" if falla else "")
        + (f", y con {inestable['d']} ciclos ({inestable['ms']} ms) oscila tanto que ya no se "
           f"establece en los 3 s simulados" if inestable else "")
        + f". El retardo de 1 o 2 ciclos que puede meter el firmware casi no se nota: en el escalón "
        f"6→3 el sobrepaso es {r0['overshoot_pct']:.1f} / {r1['overshoot_pct']:.1f} / "
        f"{r2['overshoot_pct']:.1f} % y el IAE {r0['iae']:.3f} / {r1['iae']:.3f} / {r2['iae']:.3f} "
        f"(0, 1 y 2 ciclos). La teoría coincide. El lazo cruza ganancia unitaria en ω = 1/τcl = "
        f"{wc:.1f} rad/s, así que cada 25 ms de retardo le quita "
        f"{math.degrees(wc * TS_MS / 1000):.1f}° de margen de fase ({barrido[0]['pm']:.0f}° sin "
        f"retardo extra, {barrido[2]['pm']:.0f}° con 2 ciclos)"
        + (f"; con {falla['pm']:.0f}° de margen el sobrepaso ya pasa de {REQ_SOBREPASO:.0f} %" if falla else "")
        + f", y el margen llega a 0° cerca de {(math.pi / 2 / wc) / (TS_MS / 1000) - 1:.0f} ciclos. "
        f"El lazo aguanta tanto retardo porque es lento.")

    # 7. Choque ---------------------------------------------------------------------
    fw, sin, c84 = (RE[k]["choque"] for k in ("choque_fw", "choque_sin", "choque_84"))
    proteger = c84["i_motor_bloqueo"] > I_DRIVER_PROM_A
    ifw, isin = RE["inal_fw"], RE["inal_sin"]
    c.append(
        f"**7. ¿Qué pasa en un choque y hay que proteger algo?** Con la rueda trabada 300 ms el PWM se "
        f"queda en 255 durante {fw['sat_bloqueo_ms']:.0f} ms. El anti-windup del firmware detiene el "
        f"integral casi de inmediato: el término I sube de {fw['i_antes']:.0f} a {fw['i_max']:.0f} PWM "
        f"(sin anti-windup llegaría a {sin['i_max']:.0f}). Al soltarse, el sobrepaso es "
        f"{fw['sobrepaso_suelta']:.1f} % (pico {fw['v_pico']:.2f} RPS) y se recupera en "
        f"{_t_o(fw['recuperacion'])}, casi lo mismo que un arranque desde 0. Sin anti-windup el "
        f"sobrepaso sería {sin['sobrepaso_suelta']:.1f} % (pico {sin['v_pico']:.2f} RPS) y "
        f"{'se recuperaría en ' + _t_o(sin['recuperacion']) if sin['recuperacion'] else 'no se recupera en los 2.2 s simulados'}. "
        f"Con saturación sostenida (target inalcanzable durante 2 s) se ve igual: el término I se "
        f"queda en {ifw['i_max']:.0f} PWM con el anti-windup del firmware y sube a {isin['i_max']:.0f} "
        f"sin él; al pedir después 3 RPS se establece en {_t(m_principal(ifw)['settling_time'])} "
        f"contra {_t_o(m_principal(isin)['settling_time'])} (IAE {m_principal(ifw)['iae']:.3f} contra "
        f"{m_principal(isin)['iae']:.3f}). El anti-windup del firmware funciona; no hay que tocarlo. "
        f"Lo que sí hay que proteger es el motor y el driver. Con la "
        f"corriente de bloqueo supuesta ({I_BLOQUEO_REF_A:.1f} A a 6 V), el motor pide "
        f"{fw['i_motor_bloqueo']:.2f} A a 6 V y {c84['i_motor_bloqueo']:.2f} A a 8.4 V, "
        + ("por encima de los 1.2 A promedio del TB6612 (el pico de 3.2 A sí lo aguanta). "
           if proteger else "debajo de los 1.2 A promedio del TB6612, pero sin margen. ")
        + "Conviene detectar el bloqueo (PWM ≥ ~200 y velocidad medida ≈ 0 durante más de ~200 ms) y, "
          "en ese caso, limitar el PWM y congelar o reiniciar el integral.")
    return c


# ---------------------------------------------------------------------------
# Programa principal
# ---------------------------------------------------------------------------
def ruta_unica(carpeta, nombre, ext, sello):
    """graficas/<nombre>_<sello>.<ext>; si ya existe, agrega _2, _3, ... (nunca sobrescribe)."""
    os.makedirs(carpeta, exist_ok=True)
    ruta = os.path.join(carpeta, f"{nombre}_{sello}.{ext}")
    k = 2
    while os.path.exists(ruta):
        ruta = os.path.join(carpeta, f"{nombre}_{sello}_{k}.{ext}")
        k += 1
    return ruta


def main():
    sello = datetime.now().strftime("%Y-%m-%d_%H%M")
    rep = Reporte()
    kp, ki, kd = GANANCIAS
    print("=== ESCENARIOS EXTRA DEL PID DE VELOCIDAD (VSS) ===")
    print(f"Base: {base.__name__}.py  ·  Kp = {kp:.2f}, Ki = {ki:.2f}, Kd = {kd:g}, Ts = {TS_MS} ms")
    equivalencia = verificar_equivalencia()
    print(f"Comprobación: sin efectos nuevos la simulación es {equivalencia}.")

    rep.md.append(f"# Resultados de escenarios del PID de velocidad (VSS)\n\n"
                  f"Generado por `pid_vss_escenarios.py` el {datetime.now():%Y-%m-%d %H:%M}. "
                  f"Base: `{base.__name__}.py` (sin modificar).\n\n"
                  f"Ganancias: Kp = {kp:.2f}, Ki = {ki:.2f}, Kd = {kd:g}, lazo de {TS_MS} ms, "
                  f"PWM ±{PWM_MAX:.0f}. K = {K_REF:.4f} RPS/PWM a {V_REF:g} V, τ = {TAU} s.\n\n"
                  f"Comprobación: sin efectos nuevos la simulación es {equivalencia}.\n")
    rep.titulo("Supuestos")
    for s in (
            f"Planta realista del base: zona muerta {PLANTA_REAL['deadzone_pwm']:.0f} PWM, fricción "
            f"{PLANTA_REAL['friction_pwm']:.0f} PWM, ruido {PLANTA_REAL['noise_std']} RPS, encoder "
            f"{PLANTA_REAL['pulses_per_rev']} pulsos/vuelta (x1), semilla {PLANTA_REAL['seed']}.",
            f"Batería: K_real = K_{V_REF:g}V × V_bat/{V_REF:g}. La zona muerta es un voltaje "
            f"({PLANTA_REAL['deadzone_pwm'] / PWM_MAX * V_REF:.2f} V), así que en PWM vale "
            f"{PLANTA_REAL['deadzone_pwm']:.0f}×{V_REF:g}/V_bat. La fricción es un par y no cambia.",
            f"Caída al arrancar: resistencia interna equivalente {R_INTERNA_CAIDA_OHM} Ω (batería + "
            f"cables + switch, pesimista), {N_MOTORES} motores arrancando juntos, corriente de "
            f"bloqueo {I_BLOQUEO_REF_A} A a 6 V (supuesto: hay que medirla). Además, una caída severa "
            f"supuesta: 7.4 V que caen {CAIDA_SEVERA_V} V al arrancar y se recuperan con τ = "
            f"{CAIDA_SEVERA_TAU * 1000:.0f} ms (prueba de esfuerzo).",
            "Descarga de 8.4 a 7.0 V en 10 s: lineal y exagerada a propósito (una LiPo real tarda "
            "minutos); sirve como prueba de esfuerzo.",
            f"Modo freno: short brake, bornes en corto; frena con la τ = {TAU} s normal (es lo que ya "
            f"hacía MotorPlant). Modo libre: salidas en alta impedancia; sin par eléctrico, solo la "
            f"parte mecánica: τ·dv/dt = −{FRACCION_LIBRE}·v − K·F·signo(v). "
            f"{FRACCION_LIBRE} = fracción del amortiguamiento que es mecánica (supuesto). Solo aplica "
            f"cuando |PWM| < {PWM_CERO} (el registro de 8 bits queda en 0).",
            "Retardo: el PWM calculado en el ciclo k se aplica en el ciclo k + d. El lazo base ya "
            "tiene ~1 ciclo de retardo efectivo (medio ciclo por el retenedor del PWM y medio por "
            "la ventana del encoder).",
            f"Feedforward: PWM_ff = target/{K_REF:.4f} + signo(target)×{FF_ESTANDAR['offset_pwm']:.0f}, "
            f"sumado a la salida del PI (el anti-windup del PI no lo ve). Variante extra «FF corregido»: "
            f"offset = fricción ({FF_CORREGIDO['offset_pwm']:.0f}) y el PI recibe el target filtrado "
            f"con τ = {TAU} s.",
            "Saturación: el escalón al 95 % casi no satura con esta sintonía (Kp·K = 1 pide desde el "
            "inicio el PWM de estado estable), así que también se prueba un target inalcanzable "
            "(110 %). «Sin anti-windup» = el PID sin límites internos (max_output = 0) y el ±255 "
            "aplicado afuera.",
            "Freno vs. libre con el PID en una sola dirección (one_direction_only = True), que es "
            "cuando el PID recorta el PWM a 0; con el PID bidireccional el PWM casi nunca es 0 exacto.",
            f"Compensación: comando × {V_REF:g}/max(V_medido, {V_MIN_SEGURIDAD} V), con ruido del ADC "
            f"σ = {SIGMA_ADC_V} V.",
            "Choque: velocidad real = 0 sin importar el PWM durante 300 ms (de 1.5 a 1.8 s).",
            "Escenarios de feedforward con batería de 7.4 V (2S nominal), salvo el de descarga.",
            "Lazo a 10 ms y encoder x4 a 6 V para aislar el efecto del muestreo.",
    ):
        rep.texto(f"- {s}")

    # ---------------- Grupo 1 ----------------
    RB = grupo_bateria()
    rep.titulo("1. Batería")
    rep.texto("Ganancia del lazo y constante de tiempo esperada (con cancelación polo-cero el lazo "
              "cerrado es de primer orden: τcl = τ/(Kp·K_real)).")
    filas = []
    for v in (6.0, 7.4, 8.4):
        kr = K_REF * v / V_REF
        filas.append((f"{v:.1f} V", f"{kr:.4f}", f"{kp * kr:.2f}", f"{TAU / (kp * kr):.3f}",
                      f"{MotorPlantExtendida(bateria=Bateria(v), **PLANTA_REAL).max_speed(PWM_MAX):.2f}",
                      f"{6.0 / kr + PLANTA_REAL['friction_pwm']:.0f}",
                      f"{PLANTA_REAL['deadzone_pwm'] * V_REF / v:.1f}"))
    rep.tabla(("Batería", "K real", "Kp·K", "τcl teórica s", "V máx RPS", "PWM para 6 RPS",
               "Zona muerta PWM"), filas)
    casos = [RB["6.0"], RB["7.4"], RB["8.4"], RB["descarga"], RB["caida"], RB["caida_severa"]]
    ruta = ruta_unica(CARPETA_GRAFICAS, "bateria", "png", sello)
    graficar(casos, ruta, f"Batería: ganancias de 6 V con 6.0, 7.4 y 8.4 V, descarga y caídas al "
                          f"arrancar (Kp {kp:.1f}, Ki {ki:.1f}, Ts {TS_MS} ms)", columnas=3)
    rep.imagen(ruta, "Batería")
    rep.tabla(COLUMNAS, filas_de(casos + [RB["caida_ref"]]))
    d = analisis_descarga(RB["descarga"])
    rep.texto(f"\nDescarga: el término I pasa de {d['i_ini']:.0f} a {d['i_fin']:.0f} PWM y el PWM de "
              f"{d['pwm_ini']:.0f} a {d['pwm_fin']:.0f} para sostener 6 RPS; peor error medio en "
              f"ventanas de 0.5 s: {d['peor_error_medio']:.3f} RPS.")
    for k, etiqueta in (("caida", "Caída por resistencia interna"), ("caida_severa", "Caída severa supuesta")):
        lc = RB[k]["log"]
        bajo7 = float(np.sum(lc["v_bat"] < 7.0) * TS_MS)
        rep.texto(f"{etiqueta}: el voltaje baja a {np.min(lc['v_bat']):.2f} V y pasa {bajo7:.0f} ms por "
                  f"debajo de 7.0 V. Establecimiento {_t(m_principal(RB[k])['settling_time'])} contra "
                  f"{_t(m_principal(RB['caida_ref'])['settling_time'])} con batería ideal; IAE "
                  f"{m_principal(RB[k])['iae']:.3f} contra {m_principal(RB['caida_ref'])['iae']:.3f}.")

    # ---------------- Grupo 2 ----------------
    RE = grupo_escenarios()
    rep.titulo("2. Escenarios que faltaban")
    casos = [RE["reversa"], RE["baja_0.5"], RE["baja_0.8"], RE["baja_1.0"], RE["sat_fw"],
             RE["inal_fw"], RE["inal_sin"], RE["choque_fw"], RE["choque_sin"], RE["retardo_0"],
             RE["retardo_1"], RE["retardo_2"]]
    if RE["retardo_falla"] is not None:
        casos.append(RE["retardo_falla"]["caso"])
    ruta = ruta_unica(CARPETA_GRAFICAS, "escenarios_faltantes", "png", sello)
    graficar(casos, ruta, f"Escenarios: reversa, velocidad baja, saturación, choque y retardo "
                          f"(Kp {kp:.1f}, Ki {ki:.1f}, Ts {TS_MS} ms, 6 V)", columnas=5)
    rep.imagen(ruta, "Escenarios faltantes")
    rep.tabla(COLUMNAS, filas_de(casos + [RE["sat_sin"], RE["choque_84"]]))

    rep.titulo("2a. Velocidad baja: barrido", nivel=3)
    vmin_teo = MotorPlantExtendida(**PLANTA_REAL).min_sustained_speed()
    rep.tabla(("Target RPS", "¿Gira sin pararse?", f"¿Estable (rizado ≤ {RIZADO_ESTABLE:.0%})?",
               "Periodos parada", "Error medio", "Rizado RPS", "Rizado %", "V mín"),
              [(f"{r['objetivo']:.2f}", "sí" if r["gira"] else "no", "sí" if r["sostiene"] else "no",
                r["paradas"], f"{r['error_medio']:+.3f}", f"{r['rizado']:.3f}",
                f"{r['rizado_pct']:.0f}", f"{r['v_min']:.3f}")
               for r in RE["barrido_baja"]])
    rep.texto(f"\nCriterio (últimos 2 s): «gira» = la rueda nunca toca 0 y el error medio es ≤ 5 %; "
              f"«estable» = además el rizado pico a pico es ≤ {RIZADO_ESTABLE:.0%} del target. "
              f"Gira sin pararse desde {_n(RE['v_min_gira'], '{:.2f} RPS')}; es estable desde "
              f"{_n(RE['v_min_estable'], '{:.2f} RPS')}. Teórica por zona muerta y fricción: "
              f"K·(zona muerta − fricción) = {vmin_teo:.2f} RPS. Debajo de eso el PI entra en un ciclo "
              f"límite: empuja por encima de la zona muerta, la rueda se pasa, el PWM baja de la zona "
              f"muerta y la rueda frena; el promedio da el target, pero oscilando.")

    rep.titulo("2b. Saturación y anti-windup", nivel=3)
    for k in ("sat_fw", "sat_sin", "inal_fw", "inal_sin"):
        cs = RE[k]
        m0, m1 = cs["metricas"]
        rep.texto(f"- {cs['nombre']}: {m0['t_sat_ms']:.0f} ms saturado en el primer tramo, integral máx "
                  f"{cs['integral_max']:.3f} RPS·s (I máx {cs['i_max']:.0f} PWM). Al pedir 3 RPS: "
                  f"subida {_t(m1['rise_time'])}, establecimiento {_t(m1['settling_time'])}, sobrepaso "
                  f"{m1['overshoot_pct']:.1f} %, IAE {m1['iae']:.3f}.")

    rep.titulo("2c. Choque (rueda trabada 300 ms)", nivel=3)
    filas = []
    for k in ("choque_fw", "choque_sin", "choque_84"):
        ch = RE[k]["choque"]
        filas.append((RE[k]["nombre"], f"{ch['integral_antes']:.3f}", f"{ch['integral_max']:.3f}",
                      f"{ch['i_antes']:.0f}", f"{ch['i_max']:.0f}", f"{ch['sobrepaso_suelta']:.1f}",
                      f"{ch['v_pico']:.2f}", _n(ch["recuperacion"], "{:.3f}"),
                      f"{ch['sat_bloqueo_ms']:.0f}", f"{ch['i_motor_bloqueo']:.2f}"))
    rep.tabla(("Caso", "Integral antes", "Integral máx", "I antes", "I máx", "Sobrep. al soltar %",
               "V pico", "Recuperación s", "Sat. ms", "I motor A"), filas)

    rep.titulo("2d. Retardo: barrido", nivel=3)
    rep.tabla(("Retardo", "ms", "Margen fase teórico °", "Sobrep. 0→6 %", "Sobrep. 6→3 %",
               "Establec. 6→3 s", "IAE 6→3", "Ruido PWM", "Cumple"),
              [(f["d"], f["ms"], f"{f['pm']:.0f}", f"{f['m0']['overshoot_pct']:.1f}",
                f"{f['m1']['overshoot_pct']:.1f}", _n(f["m1"]["settling_time"], "{:.3f}"),
                f"{f['m1']['iae']:.3f}", f"{f['m1']['ruido_pwm']:.2f}", "sí" if f["ok"] else "no")
               for f in RE["barrido_retardo"]])

    # ---------------- Grupo 3 ----------------
    RP = grupo_paro()
    rep.titulo("3. Modo freno vs. modo libre (TB6612FNG)")
    rep.texto("Tabla de verdad del datasheet (Toshiba TB6612FNG, rev. 2007-06-30, pág. 4): con "
              "IN1/IN2 en una dirección y PWM = L las salidas quedan L/L, «short brake»; con "
              "IN1 = IN2 = L y PWM = H quedan en alta impedancia, «stop» (motor libre); IN1 = IN2 = H "
              "también es short brake; STBY = L es standby. En cada fase apagada del PWM el driver pasa "
              "por un tiempo muerto y luego a short brake (los dos MOSFET de abajo encendidos).")
    casos = [RP["freno_60"], RP["libre_60"], RP["freno_63"], RP["libre_63"], RP["bidir_60"]]
    ruta = ruta_unica(CARPETA_GRAFICAS, "freno_vs_libre", "png", sello)
    graficar(casos, ruta, f"TB6612FNG: freno (short brake) vs. libre (stop) con PWM = 0 "
                          f"(PID de una dirección, Kp {kp:.1f}, Ki {ki:.1f})")
    rep.imagen(ruta, "Freno vs libre")
    rep.tabla(COLUMNAS, filas_de(casos))
    rep.tabla(("Caso", "Tiempo a parar s", "Tiempo a 3 RPS s", "PWM mín (2-4 s)",
               "Ciclos con PWM 0", "Integral al parar", "I al parar", "Re-arranque s"),
              [(RP[k]["nombre"], _n(RP[k]["t_parado"], "{:.3f}"), _n(RP[k]["t_a_3"], "{:.3f}"),
                f"{RP[k]['pwm_min_despues']:.0f}", RP[k]["ciclos_pwm_cero"],
                f"{RP[k]['integral_parado']:+.3f}", f"{RP[k]['i_parado']:+.0f}",
                _n(RP[k]["rearranque"], "{:.3f}"))
               for k in ("freno_60", "libre_60", "bidir_60", "freno_63", "libre_63")])
    rep.texto("\n«Re-arranque» = tiempo desde que se vuelve a pedir 6 RPS (t = 4 s) hasta que la rueda "
              "pasa de 0.1 RPS. Si el integral quedó negativo, el PID primero tiene que «pagar esa "
              "deuda» antes de dar PWM positivo.")
    rep.texto("\nLazo abierto (PWM = 0 de golpe desde 6 RPS):")
    rep.tabla(("Modo", "6 → 3 RPS s", "6 → 0 RPS s"),
              [(r["modo"], _n(r["t3"], "{:.3f}"), _n(r["t0"], "{:.3f}")) for r in RP["lazo_abierto"]])

    # ---------------- Grupo 4 ----------------
    RF = grupo_ff()
    rep.titulo("4. Feedforward y compensación de batería")
    casos = [RF[(clave, v)] for clave, *_ in ESCENARIOS_FF for v, _ in VARIANTES]
    ruta = ruta_unica(CARPETA_GRAFICAS, "feedforward_compensacion", "png", sello)
    graficar(casos, ruta, f"Feedforward y compensación de batería: {len(VARIANTES)} variantes × "
                          f"{len(ESCENARIOS_FF)} escenarios (Kp {kp:.1f}, Ki {ki:.1f}, Ts {TS_MS} ms)",
             columnas=len(VARIANTES))
    rep.imagen(ruta, "Feedforward y compensación")
    rep.texto("Las primeras cuatro variantes son las pedidas; «FF corregido + comp» es extra para "
              "mostrar cómo se arregla el feedforward.")
    rep.tabla(COLUMNAS, filas_de(casos, todos_los_tramos=False))
    filas = []
    for v, _ in VARIANTES:
        dd = RF[("descarga", v)]["descarga"]
        bb = RF[("baja", v)]["baja"]
        filas.append((v, f"{dd['peor_error_medio']:.3f}", f"{dd['i_ini']:.0f} → {dd['i_fin']:.0f}",
                      f"{bb['rizado']:.3f}", bb["paradas"], "sí" if bb["sostiene"] else "no"))
    rep.tabla(("Variante", "Descarga: peor error medio", "Descarga: I", "0.8 RPS: rizado",
               "0.8 RPS: periodos parada", "0.8 RPS: ¿estable?"), filas)

    # ---------------- Grupo 5 ----------------
    RT = grupo_10ms()
    rep.titulo("5. Lazo a 10 ms y encoder x4")
    rep.texto("El firmware integra con el dt real (integral += error·dt), así que Kp y Ki NO cambian "
              "al pasar a 10 ms. Si integrara por muestra (integral += error) habría que multiplicar Ki "
              "por Ts. La columna «Kp recalculado» sube Kp hasta que un pulso del encoder mueva el PWM "
              "lo mismo que hoy con 25 ms y x1.")
    rep.tabla(("Configuración", "RPS por pulso", "PWM por pulso", "Subida s", "Establec. 0→6 s",
               "Sobrep. %", "Establec. 6→3 s", "Ruido PWM", "TV total", "Sat. ms"),
              [(cs["nombre"], f"{cs['res']:.3f}", f"{cs['pwm_por_pulso']:.2f}",
                _n(cs["metricas"][0]["rise_time"], "{:.3f}"),
                _n(cs["metricas"][0]["settling_time"], "{:.3f}"),
                f"{cs['metricas'][0]['overshoot_pct']:.1f}",
                _n(cs["metricas"][1]["settling_time"], "{:.3f}"), f"{cs['ruido_medio']:.2f}",
                f"{cs['tv_total']:.0f}", f"{sum(m['t_sat_ms'] for m in cs['metricas']):.0f}")
               for cs in RT["casos"]])
    ruta = ruta_unica(CARPETA_GRAFICAS, "lazo_10ms_encoder_x4", "png", sello)
    graficar(RT["casos"], ruta, "Periodo del lazo y resolución del encoder: 25 ms vs 10 ms, x1 vs x4 (6 V)")
    rep.imagen(ruta, "10 ms y x4")
    rep.tabla(COLUMNAS, filas_de(RT["casos"]))

    # ---------------- Conclusiones ----------------
    rep.titulo("Conclusiones (generadas a partir de los números)")
    for parrafo in conclusiones(RB, RE, RP, RF, RT):
        rep.texto("\n" + parrafo)

    ruta_md = ruta_unica(AQUI, "resultados_escenarios", "md", sello)
    with open(ruta_md, "w", encoding="utf-8") as f:
        f.write("\n".join(rep.md))
    print(f"\nReporte guardado en: {ruta_md}")


if __name__ == "__main__":
    main()
