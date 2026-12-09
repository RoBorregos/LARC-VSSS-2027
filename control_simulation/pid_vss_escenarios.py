"""Extra scenarios for the speed PID of one wheel of the VSS robot.

It extends simulador_motor_pid.py WITHOUT modifying it: I import its classes and
functions (PIDController, MotorPlant, step_metrics, ...) and add five groups of tests:

  1. Battery: the real voltage changes the motor's gain, K_real = K_6V * V/6.
  2. Missing scenarios: reverse, low speed, saturation, crash and delay.
  3. Brake mode vs. coast mode of the TB6612FNG when the PWM is 0.
  4. Feedforward and battery compensation.
  5. Loop at 10 ms and x4 encoder.

Golden rule: every new effect is off at its default value, and with no effects
the simulation gives EXACTLY the same as simulador_motor_pid.simulate. I check
that at startup (if it doesn't match, the program stops).

Outputs (it never overwrites anything: everything has the date and time in its name):
  graficas/<group>_<YYYY-MM-DD_HHMM>.png
  resultados_escenarios_<YYYY-MM-DD_HHMM>.md
"""

import math
import os
from collections import deque
from datetime import datetime

import matplotlib

matplotlib.use("Agg")  # I only save PNGs, no windows open
import matplotlib.pyplot as plt
import numpy as np

try:
    import pid_vss_mvp as base          # the name pruebas_pid.py uses
except ImportError:
    import simulador_motor_pid as base  # the file's name in this repo


# ---------------------------------------------------------------------------
# Data that comes from the base simulator (not repeated here so they can't drift apart)
# ---------------------------------------------------------------------------
TS_MS = base.SAMPLE_TIME_MS                 # 25 ms
PWM_MAX = base.MAX_PWM                      # 255
K_REF = base.PLANT_GAIN                     # 0.0346 RPS/PWM, computed at V_REF
V_REF = base.SUPPLY_V                       # 6 V: the voltage K was computed with
TAU = base.PLANT_TAU                        # 0.25 s (the base's assumption)
PPR_X1 = base.ENCODER_PPR_MOTOR * base.GEAR_RATIO   # 7 * 42 = 294 pulses per wheel turn
PPR_X4 = 4 * PPR_X1                                 # 1176 with quadrature decoding
REAL_PLANT = dict(base.REALISTIC_PLANT)    # dead zone 30, friction 10, noise 0.02, encoder, seed 7
GAINS = base.tune_pi_pole_cancellation(K_REF, TAU, base.DESIRED_TAU_CL)  # (28.9, 115.6, 0)
BAND = base.SETTLING_BAND                  # ±2 %
REQ_OVERSHOOT = base.REQ_OVERSHOOT_PCT      # 10 %
REQ_SETTLING = base.REQ_SETTLING_S          # 2 s

# ---------------------------------------------------------------------------
# NEW assumptions of this file (all of them get printed and go into the report)
# ---------------------------------------------------------------------------
PWM_ZERO = 0.5             # |PWM| < 0.5 rounds to 0 in the 8-bit register
I_STALL_REF_A = 1.0      # ASSUMED: stall current of the N20 at 6 V with PWM 255 (measure it)
N_MOTORS = 2              # wheels drawing from the same battery
INTERNAL_R_DROP_OHM = 0.3  # pessimistic ASSUMPTION: battery + wires + switch + connectors
COAST_FRACTION = 0.2       # ASSUMED: fraction of the damping that's mechanical (see coast mode)
SELF_LOCK_FRICTION_PWM = 30.0  # ASSUMED: extra friction if the wheel tries to drive the worm gear
SIGMA_ADC_V = 0.05         # ASSUMED: noise of the battery reading (ADC + divider), in V
V_MIN_SAFETY = 6.0      # 2S at 3.0 V per cell: never divide by less than this
I_DRIVER_AVG_A = 1.2      # TB6612FNG, datasheet: 1.2 A average per channel
I_DRIVER_PEAK_A = 3.2      # TB6612FNG, datasheet: 3.2 A peak per channel
SEVERE_DROP_V = 1.5       # ASSUMED (stress test): at startup the voltage drops 1.5 V...
SEVERE_DROP_TAU = 0.10    # ...and recovers with tau = 100 ms
STABLE_RIPPLE = 0.10      # "stable" low speed: peak-to-peak ripple <= 10 % of the target

# Feedforward as it was asked for: offset = dead zone.
FF_STANDARD = dict(k=K_REF, offset_pwm=REAL_PLANT["deadzone_pwm"])
# "Fixed" feedforward: offset = friction (that's what the model needs in steady
# state: pwm = v/K + F) and the PI gets the reference filtered with the motor's tau.
FF_FIXED = dict(k=K_REF, offset_pwm=REAL_PLANT["friction_pwm"])
COMP_STANDARD = dict(v_nominal=V_REF, sigma_v=SIGMA_ADC_V, v_min=V_MIN_SAFETY, seed=11)

HERE = os.path.dirname(os.path.abspath(__file__))
PLOTS_FOLDER = os.path.join(HERE, "graficas")


# ---------------------------------------------------------------------------
# Battery
# ---------------------------------------------------------------------------
class Battery:
    """A source with an open-circuit voltage (fixed or a function of time) and an
    optional internal resistance.

    V_terminals = V_open(t) - R_internal * (total current of the motors)

    With internal_r_ohm = 0 it's an ideal source (the voltage doesn't sag with load).
    """

    def __init__(self, v_open, internal_r_ohm=0.0, n_motors=N_MOTORS):
        self.v_open = v_open
        self.internal_r_ohm = internal_r_ohm
        self.n_motors = n_motors

    def v_open_at(self, t):
        return float(self.v_open(t)) if callable(self.v_open) else float(self.v_open)

    def voltage(self, t, i_battery_per_motor):
        # I assume both wheels ask for the same (worst case: they start together).
        return self.v_open_at(t) - self.internal_r_ohm * self.n_motors * i_battery_per_motor


def linear_discharge(v0, v1, t0, t1):
    """A voltage that goes down in a straight line from v0 (at t0) to v1 (at t1)."""
    def v(t):
        x = min(1.0, max(0.0, (t - t0) / (t1 - t0)))
        return v0 + (v1 - v0) * x
    return v


def exponential_drop(v, dv, tau, t0=0.0):
    """A voltage v that drops by dv volts all at once at t0 and recovers with time constant tau."""
    def f(t):
        return v if t < t0 else v - dv * math.exp(-(t - t0) / tau)
    return f


# ---------------------------------------------------------------------------
# Extended plant (a subclass: the original stays untouched)
# ---------------------------------------------------------------------------
class ExtendedMotorPlant(base.MotorPlant):
    """MotorPlant + battery, the TB6612's stop mode, a stalled wheel and current.

    New parameters (all off by default):
      * battery (None = ideal source at V_REF): a Battery object. The motor gets
        V_bat instead of 6 V, so the "speed the PWM pushes towards" scales by
        V_bat/V_REF. The dead zone is a minimum VOLTAGE (30/255*6 = 0.7 V), so
        in PWM it becomes 30*6/V_bat. Friction is a torque: it doesn't change.
      * stop_mode ("freno" = original): what the driver does when the PWM is 0.
          - "freno": short brake, terminals shorted -> it brakes with the normal tau
            (that's how the original MotorPlant behaves).
          - "libre": stop, outputs in high impedance -> no current and no electrical
            torque; only the mechanical part brakes:
                tau * dv/dt = -coast_fraction * v - K * coast_friction_pwm * sign(v)
      * stall (None): (t_start, t_end) when the wheel is stuck:
        real speed = 0 no matter the PWM.
      * i_stall_ref_a: stall current at V_REF with PWM 255. It's only used to
        estimate the current (it doesn't change the dynamics unless internal_r > 0).

    Current (DC motor model, in normalized units):
        I_motor = I_stall * (V_applied - back_emf) / V_REF
                = I_stall * (scale*duty - v / (K*255))
        I_battery = duty * I_motor   (the battery only gives current during the ON phase)
    """

    def __init__(self, battery=None, stop_mode="freno", coast_fraction=COAST_FRACTION,
                 coast_friction_pwm=None, stall=None, i_stall_ref_a=I_STALL_REF_A,
                 v_reference=V_REF, **kwargs):
        super().__init__(**kwargs)
        if stop_mode not in ("freno", "libre"):
            raise ValueError("modo_paro debe ser 'freno' o 'libre'")
        self.battery = battery
        self.stop_mode = stop_mode
        self.coast_fraction = coast_fraction
        self.coast_friction_pwm = self.friction_pwm if coast_friction_pwm is None else coast_friction_pwm
        self.stall = stall
        self.i_stall_ref_a = i_stall_ref_a
        self.v_reference = v_reference
        self.t = 0.0
        self.v_bat = battery.v_open_at(0.0) if battery is not None else v_reference
        # Diagnostics of the last control period
        self.v_min_period = 0.0
        self.i_motor_peak = 0.0
        self.i_battery = 0.0

    # -- helpers -----------------------------------------------------------
    def scale(self):
        """How much more (or less) the motor pushes than at V_REF."""
        return self.v_bat / self.v_reference

    def stalled(self, t):
        return (self.stall is not None
                and self.stall[0] - 1e-9 <= t < self.stall[1] - 1e-9)

    def max_speed(self, max_pwm):
        """Maximum sustainable speed with the battery's current voltage."""
        e = self.scale()
        if max_pwm < self.deadzone_pwm / e:
            return 0.0
        return max(0.0, self.gain * (e * max_pwm - self.friction_pwm))

    # -- physics ------------------------------------------------------------
    def _coast_step(self, h):
        """Motor disconnected (stop): no electrical torque, only mechanical friction."""
        if abs(self.speed) <= 1e-9:
            return 0.0
        fr = self.gain * self.coast_friction_pwm
        coast_speed = self.speed + h * (-self.coast_fraction * self.speed
                                  - math.copysign(fr, self.speed)) / self.tau
        return 0.0 if coast_speed * self.speed < 0 else coast_speed

    def step(self, pwm, duration):
        """Same as MotorPlant.step (same equations, same order of operations, so
        with no effects it gives the same result bit for bit) plus battery, coast
        mode, stall and current."""
        n = max(1, int(round(duration / self.physics_dt)))
        h = duration / n
        friction = self.gain * self.friction_pwm
        v_max_ref = self.gain * PWM_MAX
        duty = pwm / PWM_MAX
        coasting = self.stop_mode == "libre" and abs(pwm) < PWM_ZERO
        self.v_min_period = abs(self.speed)
        self.i_motor_peak = 0.0
        for _ in range(n):
            scale = self.scale()
            if self.stalled(self.t):
                new_speed = 0.0
            elif coasting:
                new_speed = self._coast_step(h)
            else:
                # --- copy of MotorPlant.step with the battery scale ---
                effective = 0.0 if abs(pwm) < self.deadzone_pwm / scale else pwm
                drive = self.gain * scale * effective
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

            # Estimated current (in coast mode the terminals are open: 0 A).
            i_motor = 0.0 if coasting else self.i_stall_ref_a * (scale * duty - new_speed / v_max_ref)
            self.i_battery = duty * i_motor
            self.t += h
            if self.battery is not None:
                self.v_bat = self.battery.voltage(self.t, self.i_battery)
            self.v_min_period = min(self.v_min_period, abs(new_speed))
            self.i_motor_peak = max(self.i_motor_peak, abs(i_motor))
        return self.speed


# ---------------------------------------------------------------------------
# Extended control loop
# ---------------------------------------------------------------------------
def _clamp(v, lo, hi):
    return lo if v < lo else (hi if hi < v else v)


def simulate(pid, plant, schedule, duration_s, ts_ms=TS_MS, delay_cycles=0,
            feedforward=None, compensation=None, reference_filter=None):
    """Like base.simulate, with optional extras (all off by default):

      * ts_ms: loop period (the plant must be created with sample_time = ts_ms/1000).
      * delay_cycles: the PWM computed in cycle k gets applied in cycle k + d.
      * feedforward: dict(k, offset_pwm). PWM_ff = target/k + sign(target)*offset.
      * compensation: dict(v_nominal, sigma_v, v_min, seed). The command gets
        multiplied by v_nominal / max(V_measured, v_min), with V_measured = V_bat + noise.
      * reference_filter (None): tau in s. The PI no longer gets the raw target but
        the target filtered with a first order of that tau, that is, the speed the
        motor would reach with the feedforward alone. That way the PI only corrects
        what the feedforward didn't guess. (The metrics are still measured against
        the raw target.)

    The final command is always clipped to ±255 (with the original PID it already
    comes clipped, so that changes nothing).
    """
    n = int(round(duration_s * 1000 / ts_ms))
    keys = ("t", "target", "target_pid", "speed", "measured", "error", "pwm", "pwm_aplicado",
            "p", "i", "d", "ff", "integral", "v_bat", "v_medido", "corriente", "v_min_periodo",
            "reset")
    log = {k: np.zeros(n) for k in keys}
    queue = deque([0.0] * delay_cycles)
    rng_adc = np.random.default_rng(compensation["seed"]) if compensation else None
    r_filtered = 0.0
    a_filter = 1.0 - math.exp(-ts_ms / 1000.0 / reference_filter) if reference_filter else None
    for k in range(n):
        now_ms = k * ts_ms
        t = now_ms / 1000.0
        target = base.target_at(schedule, t)
        target_pid = r_filtered if reference_filter else target
        measured = plant.read_encoder()
        u = pid.update(target_pid, measured, now_ms)
        if reference_filter:
            r_filtered += a_filter * (target - r_filtered)   # for the next cycle

        ff = 0.0
        if feedforward and target != 0.0:
            ff = target / feedforward["k"] + math.copysign(feedforward["offset_pwm"], target)
        command = u + ff

        v_measured = float("nan")
        if compensation:
            v_measured = plant.v_bat + rng_adc.normal(0.0, compensation["sigma_v"])
            command *= compensation["v_nominal"] / max(v_measured, compensation["v_min"])
        command = _clamp(command, -PWM_MAX, PWM_MAX)

        if delay_cycles:
            queue.append(command)
            applied = queue.popleft()
        else:
            applied = command

        row = (t, target, target_pid, plant.speed, measured, target - measured, command, applied,
               pid.p_term, pid.i_term, pid.d_term, ff, pid.integral_error, plant.v_bat,
               v_measured, plant.i_motor_peak, plant.v_min_period, float(pid.was_reset))
        for key, value in zip(keys, row):
            log[key][k] = value
        plant.step(applied, ts_ms / 1000.0)
    return log


# ---------------------------------------------------------------------------
# Metrics
# ---------------------------------------------------------------------------
def metrics(log, t0, t1, target, ts_ms):
    """The base's step_metrics + IAE, TV, time saturated and PWM noise."""
    m = base.step_metrics(log, t0, t1, target)
    ts_s = ts_ms / 1000.0
    mask = (log["t"] >= t0 - 1e-9) & (log["t"] < t1 - 1e-9)
    idx = np.nonzero(mask)[0]
    e = log["target"][mask] - log["speed"][mask]
    m["iae"] = float(np.sum(np.abs(e)) * ts_s)
    since = max(idx[0] - 1, 0)                       # includes the jump at the start of the segment
    m["tv"] = float(np.sum(np.abs(np.diff(log["pwm"][since:idx[-1] + 1]))))
    m["t_sat_ms"] = float(np.sum(np.abs(log["pwm"][mask]) >= PWM_MAX - 1e-9) * ts_ms)
    queue = mask & (log["t"] >= t1 - base.STEADY_WINDOW_S - 1e-9)
    m["ruido_pwm"] = float(np.std(log["pwm"][queue]))
    return m


def run(name, schedule, length_s, plant_kw=None, pid_kw=None, sim_kw=None,
           ts_ms=TS_MS, gains=GAINS, primary=-1, **extra):
    """Builds plant + PID, simulates and computes the metrics of each segment."""
    cfg = dict(REAL_PLANT)
    cfg["sample_time"] = ts_ms / 1000.0
    cfg.update(plant_kw or {})
    plant = ExtendedMotorPlant(**cfg)
    pid_kw = dict(pid_kw or {})
    no_aw = pid_kw.pop("sin_anti_windup", False)
    kp, ki, kd = gains
    # "No anti-windup": the PID doesn't know the limits (max_output = 0 turns off
    # pid.cpp's clamp and anti-windup); simulate() applies the ±255 outside.
    pid = base.PIDController(kp, ki, kd, max_output=0.0 if no_aw else PWM_MAX, **pid_kw)
    log = simulate(pid, plant, schedule, length_s, ts_ms=ts_ms, **(sim_kw or {}))
    starts = [s for s, _ in schedule] + [length_s]
    ms = [metrics(log, starts[i], starts[i + 1], schedule[i][1], ts_ms)
          for i in range(len(schedule))]
    sim_case = dict(nombre=name, log=log, metricas=ms, planta=plant, pid=pid, ts_ms=ts_ms,
                gains=gains, schedule=schedule, duracion=length_s, principal=primary,
                sim_kw=sim_kw or {}, sin_aw=no_aw)
    sim_case.update(extra)
    return sim_case


def m_primary(sim_case):
    return sim_case["metricas"][sim_case["principal"]]


def time_until(log, t0, condition):
    """First instant >= t0 where condition(i) holds; None if it never does."""
    for i in np.nonzero(log["t"] >= t0 - 1e-9)[0]:
        if condition(i):
            return float(log["t"][i] - t0)
    return None


# ---------------------------------------------------------------------------
# Check: with no new effects, everything is identical to the base simulator
# ---------------------------------------------------------------------------
def check_equivalence():
    sched, dur = [(0.0, 6.0), (2.0, 3.0)], 4.0
    kp, ki, kd = GAINS
    log_base = base.simulate(base.PIDController(kp, ki, kd, max_output=PWM_MAX),
                             base.MotorPlant(**REAL_PLANT), sched, dur)
    new_log = simulate(base.PIDController(kp, ki, kd, max_output=PWM_MAX),
                        ExtendedMotorPlant(**REAL_PLANT), sched, dur)
    exact = all(np.array_equal(log_base[k], new_log[k])
                 for k in ("t", "target", "speed", "measured", "pwm", "p", "i", "d"))
    # With an ideal battery of exactly 6 V it must also come out the same.
    log_6v = simulate(base.PIDController(kp, ki, kd, max_output=PWM_MAX),
                     ExtendedMotorPlant(battery=Battery(V_REF), **REAL_PLANT), sched, dur)
    exact_6v = all(np.array_equal(log_base[k], log_6v[k]) for k in ("speed", "pwm"))
    if not (exact and exact_6v):
        raise SystemExit("ERROR: la planta extendida sin efectos NO reproduce al simulador base.")
    return "idéntica bit por bit (sin efectos y con batería ideal de 6 V)"


# ---------------------------------------------------------------------------
# GROUP 1: battery
# ---------------------------------------------------------------------------
def group_battery():
    R = {}
    sched, dur = [(0.0, 6.0), (2.0, 3.0)], 4.0
    for v in (6.0, 7.4, 8.4):
        R[f"{v:.1f}"] = run(f"Batería {v:.1f} V", sched, dur,
                               plant_kw=dict(battery=Battery(v)), mostrar_v=True, primary=0,
                               v_bat=v)
    R["descarga"] = run("Descarga 8.4 → 7.0 V en 10 s", [(0.0, 6.0)], 10.0,
                           plant_kw=dict(battery=Battery(linear_discharge(8.4, 7.0, 0.0, 10.0))),
                           mostrar_v=True)
    R["caida"] = run(f"Caída al arrancar (7.4 V, R = {INTERNAL_R_DROP_OHM} Ω)", [(0.0, 6.0)], 3.0,
                        plant_kw=dict(battery=Battery(7.4, internal_r_ohm=INTERNAL_R_DROP_OHM)),
                        mostrar_v=True)
    R["caida_severa"] = run(
        f"Caída severa supuesta (7.4 → {7.4 - SEVERE_DROP_V:.1f} V, τ {SEVERE_DROP_TAU * 1000:.0f} ms)",
        [(0.0, 6.0)], 3.0,
        plant_kw=dict(battery=Battery(exponential_drop(7.4, SEVERE_DROP_V, SEVERE_DROP_TAU))),
        mostrar_v=True)
    R["caida_ref"] = run("7.4 V ideal (referencia)", [(0.0, 6.0)], 3.0,
                            plant_kw=dict(battery=Battery(7.4)))
    return R


def discharge_analysis(sim_case, t_from=2.0):
    """Mean error over 0.5 s windows once settled, and how the I term moved."""
    log = sim_case["log"]
    worst = 0.0
    for a in np.arange(t_from, sim_case["duracion"] - 1e-9, 0.5):
        w = (log["t"] >= a) & (log["t"] < a + 0.5)
        worst = max(worst, abs(float(np.mean(log["target"][w] - log["speed"][w]))))
    i_start = float(log["i"][np.searchsorted(log["t"], t_from)])
    i_end = float(np.mean(log["i"][-20:]))
    return dict(peor_error_medio=worst, i_ini=i_start, i_fin=i_end,
                pwm_ini=float(np.mean(log["pwm"][(log["t"] >= t_from) & (log["t"] < t_from + 0.5)])),
                pwm_fin=float(np.mean(log["pwm"][-20:])))


# ---------------------------------------------------------------------------
# GROUP 2: the missing scenarios
# ---------------------------------------------------------------------------
def evaluate_low(sim_case, window=2.0):
    """Does it hold the speed? I look at the last `window` seconds.

    Two levels:
      * "gira" (spins): the wheel never touches 0 and the mean error is <= 5 % (it may oscillate).
      * stable: on top of that, the peak-to-peak ripple is <= STABLE_RIPPLE of the target.
    """
    log, dur = sim_case["log"], sim_case["duracion"]
    w = log["t"] >= dur - window - 1e-9
    v = log["speed"][w]
    goal = sim_case["schedule"][-1][1]
    stops_count = int(np.sum(log["v_min_periodo"][w] <= 1e-6))   # periods where the wheel touched 0
    mean_error = float(goal - np.mean(v))
    ripple = float(np.ptp(v))
    spins = stops_count == 0 and abs(mean_error) <= 0.05 * goal
    stable = spins and ripple <= STABLE_RIPPLE * goal
    return dict(objetivo=goal, paradas=stops_count, error_medio=mean_error, rizado=ripple,
                rizado_pct=100.0 * ripple / goal, v_min=float(np.min(log["v_min_periodo"][w])),
                gira=spins, sostiene=stable)


def minimum_that_passes(sweep, scen_key):
    """The lowest speed from which ALL the ones above pass."""
    minimum = None
    for r in reversed(sweep):
        if not r[scen_key]:
            break
        minimum = r["objetivo"]
    return minimum


def crash_metrics(sim_case, t0, t1):
    log, ts = sim_case["log"], sim_case["ts_ms"]
    before = np.nonzero(log["t"] < t0 - 1e-9)[0][-1]
    since = log["t"] >= t0 - 1e-9
    during = since & (log["t"] < t1 - 1e-9)
    second = base.step_metrics(log, t1, sim_case["duracion"], sim_case["schedule"][-1][1])
    return dict(
        integral_antes=float(log["integral"][before]),
        integral_max=float(np.max(log["integral"][since])),
        i_antes=float(log["i"][before]),
        i_max=float(np.max(log["i"][since])),
        sobrepaso_suelta=second["overshoot_pct"],
        v_pico=float(np.max(log["speed"][log["t"] >= t1 - 1e-9])),
        recuperacion=second["settling_time"],
        sat_bloqueo_ms=float(np.sum(np.abs(log["pwm"][during]) >= PWM_MAX - 1e-9) * ts),
        i_motor_bloqueo=float(np.max(log["corriente"][during])),
    )


def delay_sweep(max_d=20):
    sched, dur = [(0.0, 6.0), (3.0, 3.0)], 6.0
    wc = GAINS[0] * K_REF / TAU            # gain crossover: 1/tau_cl = 4 rad/s
    rows = []
    for d in range(max_d + 1):
        c = run(f"retardo {d}", sched, dur, sim_kw=dict(delay_cycles=d))
        m0, m1 = c["metricas"]
        t_total = (1 + d) * TS_MS / 1000.0     # ZOH (Ts/2) + encoder window (Ts/2) + d*Ts
        pm = 90.0 - math.degrees(wc * t_total)
        ok = (m1["converged"] and m1["overshoot_pct"] <= REQ_OVERSHOOT
              and m0["overshoot_pct"] <= REQ_OVERSHOOT)
        rows.append(dict(d=d, ms=d * TS_MS, pm=pm, m0=m0, m1=m1, ok=ok, caso=c))
    return rows


def group_scenarios():
    R = {}
    R["reversa"] = run("Reversa +6 → −6 RPS", [(0.0, 6.0), (2.0, -6.0)], 4.0)
    for v in (0.5, 0.8, 1.0):
        R[f"baja_{v}"] = run(f"Velocidad baja {v} RPS", [(0.0, v)], 4.0)
    R["barrido_baja"] = []
    for v in np.round(np.arange(0.30, 1.201, 0.05), 2):
        c = run(f"{v}", [(0.0, float(v))], 5.0)
        R["barrido_baja"].append(evaluate_low(c))
    R["v_min_gira"] = minimum_that_passes(R["barrido_baja"], "gira")
    R["v_min_estable"] = minimum_that_passes(R["barrido_baja"], "sostiene")

    # Big step: 95 % of the maximum speed (what was asked for) and, so the
    # anti-windup really has to work, an unreachable target (110 %): the PWM
    # stays stuck at 255 and the integral has 2 s to "inflate".
    vmax = ExtendedMotorPlant(**REAL_PLANT).max_speed(PWM_MAX)
    t_sat, t_unreachable = round(0.95 * vmax, 2), round(1.10 * vmax, 2)
    R["t_sat"], R["t_inal"], R["vmax"] = t_sat, t_unreachable, vmax
    sched = [(0.0, t_sat), (2.0, 3.0)]
    R["sat_fw"] = run(f"Escalón 95 %: 0 → {t_sat} RPS (anti-windup firmware)", sched, 4.0,
                         primary=0)
    R["sat_sin"] = run(f"Escalón 95 %: 0 → {t_sat} RPS (SIN anti-windup)", sched, 4.0,
                          pid_kw=dict(sin_anti_windup=True), primary=0)
    sched = [(0.0, t_unreachable), (2.0, 3.0)]
    R["inal_fw"] = run(f"Inalcanzable 110 %: {t_unreachable} → 3 RPS (anti-windup firmware)", sched,
                          4.0, primary=1)
    R["inal_sin"] = run(f"Inalcanzable 110 %: {t_unreachable} → 3 RPS (SIN anti-windup)", sched, 4.0,
                           pid_kw=dict(sin_anti_windup=True), primary=1)
    for k in ("sat_fw", "sat_sin", "inal_fw", "inal_sin"):
        log = R[k]["log"]
        R[k]["i_max"] = float(np.max(log["i"]))
        R[k]["integral_max"] = float(np.max(log["integral"]))

    stall_win = (1.5, 1.8)
    R["bloqueo"] = stall_win
    R["choque_fw"] = run("Choque 300 ms (anti-windup firmware)", [(0.0, 6.0)], 4.0,
                            plant_kw=dict(stall=stall_win))
    R["choque_sin"] = run("Choque 300 ms (SIN anti-windup)", [(0.0, 6.0)], 4.0,
                             plant_kw=dict(stall=stall_win), pid_kw=dict(sin_anti_windup=True))
    R["choque_84"] = run("Choque 300 ms a 8.4 V", [(0.0, 6.0)], 4.0,
                            plant_kw=dict(stall=stall_win, battery=Battery(8.4)))
    for k in ("choque_fw", "choque_sin", "choque_84"):
        R[k]["choque"] = crash_metrics(R[k], *stall_win)

    R["barrido_retardo"] = delay_sweep()
    for d in (0, 1, 2):
        c = R["barrido_retardo"][d]["caso"]
        c["nombre"] = f"Retardo {d} ciclo{'s' if d != 1 else ''} ({d * TS_MS} ms)"
        c["principal"] = 1
        R[f"retardo_{d}"] = c
    failure = next((f for f in R["barrido_retardo"] if not f["ok"]), None)
    R["retardo_falla"] = failure
    if failure is not None:
        failure["caso"]["nombre"] = f"Retardo {failure['d']} ciclos ({failure['ms']} ms): primero que falla"
        failure["caso"]["principal"] = 1
    return R


# ---------------------------------------------------------------------------
# GROUP 3: brake mode vs. coast mode
# ---------------------------------------------------------------------------
def open_loop_deceleration(**plant_kw):
    """Motor at 6 RPS, PWM = 0 all at once. Time until 3 RPS and until it stops."""
    cfg = dict(REAL_PLANT)
    cfg.update(plant_kw)
    p = ExtendedMotorPlant(**cfg)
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


def group_stop():
    R = {}
    one_dir = dict(one_direction_only=True)   # the PID can't ask for reverse: it clips to 0
    # 6 -> 0 and then back to 6: the restart shows what the integral left behind.
    sched_60 = [(0.0, 6.0), (2.0, 0.0), (4.0, 6.0)]
    for mode in ("freno", "libre"):
        R[f"{mode}_60"] = run(f"6 → 0 → 6 RPS, modo {mode}", sched_60, 6.0,
                                 plant_kw=dict(stop_mode=mode), pid_kw=one_dir, primary=1)
        R[f"{mode}_63"] = run(f"6 → 3 RPS, modo {mode}", [(0.0, 6.0), (2.0, 3.0)], 4.5,
                                 plant_kw=dict(stop_mode=mode), pid_kw=one_dir, primary=1)
    R["bidir_60"] = run("6 → 0 → 6 RPS, PID bidireccional", sched_60, 6.0, primary=1)
    for k in ("freno_60", "libre_60", "bidir_60", "freno_63", "libre_63"):
        log = R[k]["log"]
        stops = R[k]["schedule"][1][1] == 0.0
        R[k]["t_parado"] = (time_until(log, 2.0, lambda i: log["v_min_periodo"][i] <= 1e-6)
                            if stops else None)
        R[k]["t_a_3"] = time_until(log, 2.0, lambda i: log["speed"][i] <= 3.0 + BAND * 3.0)
        segment = (log["t"] >= 2.0 - 1e-9) & (log["t"] < 4.0 - 1e-9)
        R[k]["pwm_min_despues"] = float(np.min(log["pwm"][segment]))
        R[k]["ciclos_pwm_cero"] = int(np.sum(np.abs(log["pwm"][segment]) < PWM_ZERO))
        end = np.nonzero(segment)[0][-1]
        R[k]["integral_parado"] = float(log["integral"][end])
        R[k]["i_parado"] = float(log["i"][end])
        R[k]["rearranque"] = (time_until(log, 4.0, lambda i: log["speed"][i] > 0.1)
                              if stops else None)

    R["lazo_abierto"] = []
    for label, kw in (
            ("Freno (short brake)", dict(stop_mode="freno")),
            ("Libre, fracción mecánica 0.1", dict(stop_mode="libre", coast_fraction=0.1)),
            ("Libre, fracción mecánica 0.2 (usada)", dict(stop_mode="libre", coast_fraction=0.2)),
            ("Libre, fracción mecánica 0.4", dict(stop_mode="libre", coast_fraction=0.4)),
            (f"Libre + autobloqueo (fricción {SELF_LOCK_FRICTION_PWM:.0f})",
             dict(stop_mode="libre", coast_fraction=0.2, coast_friction_pwm=SELF_LOCK_FRICTION_PWM))):
        t3, t0 = open_loop_deceleration(**kw)
        R["lazo_abierto"].append(dict(modo=label, t3=t3, t0=t0))
    return R


# ---------------------------------------------------------------------------
# GROUP 4: feedforward and battery compensation
# ---------------------------------------------------------------------------
VARIANTS = (
    ("PI", {}),
    ("PI + FF", dict(feedforward=FF_STANDARD)),
    ("PI + comp", dict(compensation=COMP_STANDARD)),
    ("PI + FF + comp", dict(feedforward=FF_STANDARD, compensation=COMP_STANDARD)),
    # Extra (it wasn't on the list): how the feedforward gets fixed.
    ("FF corregido + comp", dict(feedforward=FF_FIXED, compensation=COMP_STANDARD,
                                 reference_filter=TAU)),
)
FF_SCENARIOS = (
    ("arranque", "Arranque 0 → 6 (7.4 V)", [(0.0, 6.0)], 3.0, Battery(7.4), 0),
    ("cambio", "Cambio 6 → 3 (7.4 V)", [(0.0, 6.0), (2.0, 3.0)], 4.0, Battery(7.4), 1),
    ("baja", "Velocidad baja 0.8 (7.4 V)", [(0.0, 0.8)], 4.0, Battery(7.4), 0),
    ("descarga", "Descarga 8.4 → 7.0 V, 6 RPS", [(0.0, 6.0)], 10.0,
     Battery(linear_discharge(8.4, 7.0, 0.0, 10.0)), 0),
)


def group_ff():
    R = {}
    for scen_key, title, sched, dur, bat, primary in FF_SCENARIOS:
        for variant, sim_kw in VARIANTS:
            c = run(f"{title} · {variant}", sched, dur, plant_kw=dict(battery=bat),
                       sim_kw=sim_kw, primary=primary, mostrar_v=(scen_key == "descarga"),
                       escenario=scen_key, variante=variant)
            if scen_key == "descarga":
                c["descarga"] = discharge_analysis(c)
            if scen_key == "baja":
                c["baja"] = evaluate_low(c)
            R[(scen_key, variant)] = c
    return R


# ---------------------------------------------------------------------------
# GROUP 5: loop at 10 ms and x4 encoder
# ---------------------------------------------------------------------------
def resolution(ppr, ts_ms):
    """RPS that one pulse is worth in a ts_ms window."""
    return 1.0 / (ppr * ts_ms / 1000.0)


def group_10ms():
    # "Recomputed" gain: with 10 ms and x4 each pulse is worth fewer RPS, so
    # I can raise Kp until one pulse moves the PWM as much as it does today
    # (Kp * resolution constant). That gives a smaller tau_cl.
    tau_cl_fast = base.DESIRED_TAU_CL * resolution(PPR_X4, 10) / resolution(PPR_X1, TS_MS)
    fast_gains = base.tune_pi_pole_cancellation(K_REF, TAU, tau_cl_fast)
    configs = (
        ("25 ms · x1 (294)", 25, PPR_X1, GAINS),
        ("25 ms · x4 (1176)", 25, PPR_X4, GAINS),
        ("10 ms · x1 (294)", 10, PPR_X1, GAINS),
        ("10 ms · x4 (1176)", 10, PPR_X4, GAINS),
        (f"10 ms · x4, Kp recalculado (τcl {tau_cl_fast:.3f} s)", 10, PPR_X4, fast_gains),
    )
    R = {"tau_cl_rapida": tau_cl_fast, "gan_rapidas": fast_gains, "casos": []}
    for name, ts, ppr, g in configs:
        c = run(name, [(0.0, 6.0), (2.0, 3.0)], 4.0, plant_kw=dict(pulses_per_rev=ppr),
                   ts_ms=ts, gains=g, primary=0, ppr=ppr,
                   res=resolution(ppr, ts), pwm_por_pulso=g[0] * resolution(ppr, ts))
        log = c["log"]
        c["tv_total"] = float(np.sum(np.abs(np.diff(log["pwm"]))))
        c["ruido_medio"] = float(np.mean([m["ruido_pwm"] for m in c["metricas"]]))
        R["casos"].append(c)
    return R


# ---------------------------------------------------------------------------
# Plots (same style as base.plot_results)
# ---------------------------------------------------------------------------
C_FF, C_VBAT = "#7b61c9", "#c0506a"


def _t(v):
    return "—" if v is None else f"{v:.2f} s"


def _metrics_text(sim_case):
    m = m_primary(sim_case)
    pref = "" if len(sim_case["metricas"]) == 1 else f"{m['y0']:.1f}→{m['target']:.1f}: "
    return (f"{pref}sobrepaso {m['overshoot_pct']:.1f} % · establec. {_t(m['settling_time'])}"
            f" · IAE {m['iae']:.3f}")


def plot(cases, path, title, columns=None):
    """One column per case: (a) real speed, measured speed and target (+ V_bat if
    it applies); (b) PWM and the P, I, D terms (+ FF if it applies). If there are
    more cases than columns, they're laid out in several bands."""
    n = len(cases)
    c = min(columns or n, n)
    b = math.ceil(n / c)
    # How many entries the legend will have and how many rows it takes (to leave room for it on top).
    inputs = (7 + any(np.any(k["log"]["ff"] != 0.0) for k in cases)
                + any(k.get("mostrar_v") for k in cases))
    width = 4.7 * c
    ncol = min(inputs, max(3, int(width / 1.7)))
    legend_rows = math.ceil(inputs / ncol)
    height = 6.2 * b + 0.95 + 0.25 * legend_rows
    fig = plt.figure(figsize=(width, height), facecolor=base.SURFACE)
    exterior = fig.add_gridspec(b, 1, hspace=0.24, top=1 - (0.95 + 0.25 * legend_rows) / height,
                                bottom=0.55 / height,
                                left=0.045 if c > 3 else 0.08, right=0.975)
    bands = [exterior[i].subgridspec(2, c, hspace=0.1, wspace=0.26) for i in range(b)]
    legend = {}
    for idx, sim_case in enumerate(cases):
        grid_row, col = divmod(idx, c)
        log = sim_case["log"]
        t = log["t"]
        ax = fig.add_subplot(bands[grid_row][0, col])
        base._style_axis(ax)
        ax.step(t, log["measured"], where="post", color=base.MUTED, linewidth=0.8, alpha=0.7,
                label="Medida por el encoder")
        ax.step(t, log["target"], where="post", color=base.INK, linewidth=1.2,
                linestyle=(0, (4, 3)), label="Target")
        ax.plot(t, log["speed"], color=base.C_SPEED, linewidth=2.0, label="Velocidad real")
        ax.set_title(sim_case["nombre"], loc="left", fontsize=9.5, color=base.INK,
                     fontweight="bold", pad=19)
        ax.text(0.0, 1.025, _metrics_text(sim_case), transform=ax.transAxes, fontsize=7.8,
                color=base.INK_2)
        ax.tick_params(labelbottom=False)
        if col == 0:
            ax.set_ylabel("(a) Velocidad (RPS)", fontsize=9, color=base.INK_2)
        if sim_case.get("mostrar_v"):
            ax2 = ax.twinx()
            ax2.plot(t, log["v_bat"], color=C_VBAT, linewidth=1.1, alpha=0.85, label="V batería")
            vmin, vmax = float(np.min(log["v_bat"])), float(np.max(log["v_bat"]))
            ax2.set_ylim(min(5.5, vmin - 0.3), max(9.0, vmax + 0.3))
            ax2.tick_params(colors=C_VBAT, labelsize=7.5, length=0)
            for side in ("top", "left", "bottom"):
                ax2.spines[side].set_visible(False)
            ax2.spines["right"].set_color(base.AXIS)
            for h, lab in zip(*ax2.get_legend_handles_labels()):
                legend.setdefault(lab, h)

        ax_u = fig.add_subplot(bands[grid_row][1, col], sharex=ax)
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
        g = sim_case["gains"]
        ax_u.text(0.99, 0.03, f"Kp {g[0]:.1f} · Ki {g[1]:.1f} · Ts {sim_case['ts_ms']} ms",
                  transform=ax_u.transAxes, ha="right", fontsize=7.5, color=base.MUTED)
        for a in (ax, ax_u):
            for h, lab in zip(*a.get_legend_handles_labels()):
                legend.setdefault(lab, h)

    leg = fig.legend(list(legend.values()), list(legend.keys()), loc="upper right",
                     ncol=ncol, fontsize=8.5, frameon=False,
                     bbox_to_anchor=(0.975, 1 - 0.45 / height))
    for text in leg.get_texts():
        text.set_color(base.INK_2)
    fig.suptitle(title, x=0.012, y=1 - 0.2 / height, ha="left", va="top", fontsize=13,
                 color=base.INK, fontweight="bold")
    fig.savefig(path, dpi=130, facecolor=base.SURFACE)
    plt.close(fig)


# ---------------------------------------------------------------------------
# Tables
# ---------------------------------------------------------------------------
COLUMNS = ("Caso", "Tramo", "Sobrep. %", "Subida s", "Establec. s", "Error final",
            "Rizado", "PWM máx", "IAE", "TV", "Sat. ms", "Ruido PWM")


def _n(v, fmt="{:.2f}"):
    return "—" if v is None else fmt.format(v)


def rows_of(cases, all_segments=True):
    rows = []
    for sim_case in cases:
        segments = sim_case["metricas"] if all_segments else [m_primary(sim_case)]
        for m in segments:
            rows.append((sim_case["nombre"], f"{m['y0']:.2f}→{m['target']:.2f}",
                          _n(m["overshoot_pct"], "{:.1f}"), _n(m["rise_time"], "{:.3f}"),
                          _n(m["settling_time"], "{:.3f}"), _n(m["ss_error"], "{:+.3f}"),
                          _n(m["ripple_pp"], "{:.3f}"), _n(m["pwm_max"], "{:.0f}"),
                          _n(m["iae"], "{:.3f}"), _n(m["tv"], "{:.0f}"),
                          _n(m["t_sat_ms"], "{:.0f}"), _n(m["ruido_pwm"], "{:.2f}")))
    return rows


def console_table(columns, rows):
    widths = [max(len(str(c)), *(len(str(f[i])) for f in rows)) for i, c in enumerate(columns)]
    line = " | ".join(str(c).ljust(widths[i]) if i == 0 else str(c).rjust(widths[i])
                       for i, c in enumerate(columns))
    print(line)
    print("-" * len(line))
    for f in rows:
        print(" | ".join(str(v).ljust(widths[i]) if i == 0 else str(v).rjust(widths[i])
                         for i, v in enumerate(f)))


def md_table(columns, rows):
    out = ["| " + " | ".join(columns) + " |",
           "|" + "|".join("---" if i == 0 else "---:" for i in range(len(columns))) + "|"]
    for f in rows:
        out.append("| " + " | ".join(str(v) for v in f) + " |")
    return "\n".join(out)


class Report:
    """Prints to the console and builds the Markdown at the same time."""

    def __init__(self):
        self.md = []

    def title(self, text, level=2):
        print("\n" + "=" * 100 + f"\n{text.upper()}\n" + "=" * 100)
        self.md.append(f"\n{'#' * level} {text}\n")

    def text(self, text):
        print(text)
        self.md.append(text + "\n")

    def table(self, columns, rows):
        console_table(columns, rows)
        self.md.append(md_table(columns, rows) + "\n")

    def image(self, path, alt):
        rel = os.path.relpath(path, HERE)
        print(f"  Gráfica: {path}")
        self.md.append(f"![{alt}]({rel})\n")


# ---------------------------------------------------------------------------
# Conclusions (they come out of the numbers)
# ---------------------------------------------------------------------------
def pct(a, b):
    return 100.0 * (a - b) / b if b else float("nan")


def _t_o(v, never="no se recupera en la ventana simulada"):
    return never if v is None else f"{v:.2f} s"


def conclusions(RB, RE, RP, RF, RT):
    c = []
    F = REAL_PLANT["friction_pwm"]

    # 1. Do the 6 V gains work with 2S? ---------------------------------------
    b6, b74, b84 = (m_primary(RB[k]) for k in ("6.0", "7.4", "8.4"))
    ok_2s = all(m["converged"] and m["overshoot_pct"] <= REQ_OVERSHOOT
                and m["settling_time"] is not None and m["settling_time"] <= REQ_SETTLING
                for m in (b74, b84))
    noise_mv = {k: 1000.0 * np.mean([m["ruido_pwm"] for m in RB[k]["metricas"]]) / PWM_MAX * float(k)
                for k in ("6.0", "7.4", "8.4")}
    pwm6 = {k: 6.0 / (K_REF * float(k) / V_REF) + F for k in ("6.0", "7.4", "8.4")}
    tcl = {k: TAU / (GAINS[0] * K_REF * float(k) / V_REF) for k in ("7.4", "8.4")}
    ref, drop, sev = (m_primary(RB[k]) for k in ("caida_ref", "caida", "caida_severa"))
    v_drop = float(np.min(RB["caida"]["log"]["v_bat"]))
    ok_drops = all(m["converged"] and m["overshoot_pct"] <= REQ_OVERSHOOT for m in (drop, sev))
    c.append(
        f"**1. ¿Las ganancias de 6 V sirven con una batería 2S?** {'Sí.' if ok_2s else 'No del todo.'} "
        f"Con 7.4 V y 8.4 V el lazo converge y se establece en {_t(b74['settling_time'])} y "
        f"{_t(b84['settling_time'])} (a 6 V, {_t(b6['settling_time'])}), con sobrepaso de "
        f"{b74['overshoot_pct']:.1f} % y {b84['overshoot_pct']:.1f} %. La batería multiplica la ganancia "
        f"del lazo por V/6 (×{7.4 / V_REF:.2f} y ×{8.4 / V_REF:.2f}). Como el cero del PI sigue "
        f"cancelando el polo del motor, el lazo solo se vuelve más rápido (τcl {tcl['7.4']:.2f} s y "
        f"{tcl['8.4']:.2f} s en vez de {TAU:.2f} s) y no oscila. Sostener 6 RPS pide menos PWM "
        f"({pwm6['6.0']:.0f} → {pwm6['7.4']:.0f} → {pwm6['8.4']:.0f}), así que sobra margen antes de "
        f"saturar. El costo es el ruido en volts que recibe el motor: σ ≈ {noise_mv['6.0']:.0f} / "
        f"{noise_mv['7.4']:.0f} / {noise_mv['8.4']:.0f} mV, porque cada unidad de PWM vale más volts. "
        f"La caída por resistencia interna (mínimo {v_drop:.2f} V) y una caída severa supuesta a "
        f"{7.4 - SEVERE_DROP_V:.1f} V {'no lo desestabilizan' if ok_drops else 'sí lo afectan'}: "
        f"se establece en {_t(drop['settling_time'])} y {_t(sev['settling_time'])} contra "
        f"{_t(ref['settling_time'])} con batería ideal.")

    # 2. Do we need to compensate for the battery? ----------------------------
    dpi, dco = RF[("descarga", "PI")]["descarga"], RF[("descarga", "PI + comp")]["descarga"]
    start_pi, start_co = m_primary(RF[("arranque", "PI")]), m_primary(RF[("arranque", "PI + comp")])
    d_co = m_primary(RF[("descarga", "PI + comp")])
    band = BAND * 6.0
    needed = dpi["peor_error_medio"] > band or not ok_2s
    c.append(
        f"**2. ¿Hace falta compensar la batería?** "
        + ("Sí: sin compensar el error se sale de la banda. "
           if needed else "Para que funcione, no; para que sea predecible, sí conviene. ")
        + f"Durante la descarga de 8.4 a 7.0 V el integral absorbe el cambio solo (el término I pasa "
        f"de {dpi['i_ini']:.0f} a {dpi['i_fin']:.0f} PWM) y el peor error medio es "
        f"{dpi['peor_error_medio']:.3f} RPS, {'dentro' if dpi['peor_error_medio'] <= band else 'fuera'} "
        f"de la banda de ±2 % ({band:.2f} RPS). Ese pequeño error constante es lo esperado: un PI "
        f"sigue una rampa con error ≈ (pendiente de la rampa)·τcl. Compensando, el error baja a "
        f"{dco['peor_error_medio']:.3f} RPS y el integral casi no se mueve ({dco['i_ini']:.0f} → "
        f"{dco['i_fin']:.0f}). Ojo: compensar no hace más rápido al lazo, lo regresa a la τcl de "
        f"diseño. A 7.4 V el arranque se establece en {_t(start_co['settling_time'])} compensando, contra "
        f"{_t(start_pi['settling_time'])} sin compensar; a 8.4 V, en {_t(d_co['settling_time'])}, casi "
        f"igual que a 6 V ({_t(b6['settling_time'])}). Sin compensar, el establecimiento va de "
        f"{_t(b6['settling_time'])} a {_t(b84['settling_time'])} según el voltaje. Recomendación: "
        f"compensar y, si quieres un lazo más rápido, bajar τcl en la sintonía. Así la rapidez la "
        f"decides tú y no el estado de la batería.")

    # 3. Is the feedforward worth it? ------------------------------------------
    detail, wins, worst = [], 0, []
    for scen_key, *_ in FF_SCENARIOS:
        a, f = m_primary(RF[(scen_key, "PI")]), m_primary(RF[(scen_key, "PI + FF")])
        p = pct(f["iae"], a["iae"])
        wins += p < -5
        if p > 5:
            worst.append(scen_key)
        detail.append(f"{scen_key}: IAE {a['iae']:.3f} → {f['iae']:.3f} ({p:+.0f} %), sobrepaso "
                       f"{a['overshoot_pct']:.1f} → {f['overshoot_pct']:.1f} %")
    os_ff = max(m_primary(RF[(k, "PI + FF")])["overshoot_pct"] for k, *_ in FF_SCENARIOS)
    os_ffc = max(m_primary(RF[(k, "PI + FF + comp")])["overshoot_pct"] for k, *_ in FF_SCENARIOS)
    os_fixed = max(m_primary(RF[(k, "FF corregido + comp")])["overshoot_pct"] for k, *_ in FF_SCENARIOS)
    fixed_vs = []
    for scen_key, *_ in FF_SCENARIOS:
        b, k = m_primary(RF[(scen_key, "PI + comp")]), m_primary(RF[(scen_key, "FF corregido + comp")])
        fixed_vs.append(f"{scen_key} {b['iae']:.3f} → {k['iae']:.3f}")
    changes_fixed = {k: pct(m_primary(RF[(k, "FF corregido + comp")])["iae"],
                          m_primary(RF[(k, "PI + comp")])["iae"]) for k, *_ in FF_SCENARIOS}
    iae_fixed = float(np.mean(list(changes_fixed.values())))
    best_fixed = min(changes_fixed, key=changes_fixed.get)
    degree = "claro" if iae_fixed < -20 else ("moderado" if iae_fixed < -5 else "chico")
    worth_it = wins >= 3 and os_ff <= REQ_OVERSHOOT
    c.append(
        f"**3. ¿Conviene el feedforward?** "
        + ("Sí. " if worth_it else "Tal como está planteado, no. ")
        + f"Sumado al PI actual: {'; '.join(detail)}. Mejora el IAE en {wins} de 4 escenarios"
        + (f" y lo empeora en {', '.join(worst)}" if worst else "")
        + f"; el sobrepaso llega a {os_ff:.1f} % ({os_ffc:.1f} % compensando la batería). La causa "
        f"es de diseño. Con la cancelación polo-cero (Kp·K = 1) el término P ya salta justo al PWM de "
        f"estado estable, así que el FF duplica ese salto: en el modelo lineal la respuesta queda "
        f"(2τs+1)/(τs+1)², con {100 * math.exp(-2):.1f} % de sobrepaso aunque el FF sea perfecto. "
        f"A eso se suman dos errores del propio FF: el offset de {FF_STANDARD['offset_pwm']:.0f} PWM "
        f"es la zona muerta, pero en estado estable el motor solo necesita la fricción ({F:.0f} PWM); "
        f"y sin compensar, K cambia con la batería. La variante extra «FF corregido + comp» (offset = "
        f"fricción y el PI recibe la referencia filtrada con τ) baja el sobrepaso máximo a "
        f"{os_fixed:.1f} %, con IAE {'; '.join(fixed_vs)} contra «PI + comp» ({iae_fixed:+.0f} % en "
        f"promedio; donde más ayuda es en «{best_fixed}», {changes_fixed[best_fixed]:+.0f} %). Si usas "
        f"FF, hazlo así. Con esta sintonía el beneficio es {degree}: el FF corregido no acelera el "
        f"lazo (el filtro usa la misma τ), lo que hace es quitarle trabajo al integral, que ya no "
        f"tiene que sostener el PWM. Rinde más si bajas Kp para tener menos ruido o si la referencia "
        f"cambia en rampas.")

    # 4. Brake or coast? -------------------------------------------------------
    f60, l60, b60, f63, l63 = (RP[k] for k in ("freno_60", "libre_60", "bidir_60", "freno_63", "libre_63"))
    open_loop = RP["lazo_abierto"]
    brake = open_loop[0]
    coasting = [r for r in open_loop if "(usada)" in r["modo"]][0]
    auto = [r for r in open_loop if "autobloqueo" in r["modo"]][0]
    brake_wins = (f60["t_parado"] or 99) <= (l60["t_parado"] or 99)
    zone = REAL_PLANT["deadzone_pwm"]
    iae63 = (m_primary(f63)["iae"], m_primary(l63)["iae"])
    c.append(
        f"**4. ¿Freno o modo libre?** {'Freno (short brake).' if brake_wins else 'Libre.'} "
        f"De 6 a 0 RPS, con el PID de una sola dirección, la rueda se detiene en {_t(f60['t_parado'])} "
        f"en freno y en {_t(l60['t_parado'])} en libre. En lazo abierto, el modo libre tarda "
        f"{_t(coasting['t0'])} (o {_t(auto['t0'])} si el autobloqueo del sinfín frena mucho), contra "
        f"{_t(brake['t0'])} en freno. De 6 a 3 RPS el modo "
        + ("no cambia nada" if abs(iae63[0] - iae63[1]) < 0.01 * iae63[0] else "cambia poco")
        + f": el PI nunca baja el PWM a 0 (mínimo {f63['pwm_min_despues']:.0f}) y el IAE es "
        f"{iae63[0]:.3f} contra {iae63[1]:.3f}. Además, el modo libre empeora un error del firmware. "
        f"Con one_direction_only, el anti-windup no ve el recorte a 0, así que mientras la rueda frena "
        f"el integral sigue bajando. En freno el término I queda en {f60['i_parado']:+.0f} PWM y la "
        f"rueda vuelve a moverse {_t(f60['rearranque'])} después de "
        f"pedirle 6 RPS; en libre baja a {l60['i_parado']:+.0f} PWM y tarda {_t(l60['rearranque'])} en "
        f"volver a arrancar. "
        + (f"Con el PID bidireccional el PWM solo llega a {b60['pwm_min_despues']:.0f}, dentro de la "
           f"zona muerta de {zone:.0f}, así que en la práctica también frena en corto: se detiene en "
           f"{_t(b60['t_parado'])}. "
           if abs(b60["pwm_min_despues"]) < zone else
           f"Con el PID bidireccional se usa PWM negativo ({b60['pwm_min_despues']:.0f}) y se detiene en "
           f"{_t(b60['t_parado'])}. ")
        + "Por último, el freno es lo que el TB6612 ya hace en cada fase apagada del PWM, así que el "
          "motor se comporta igual en marcha y al parar.")

    # 5. 10 ms? -----------------------------------------------------------------
    r25x1, r25x4, r10x1, r10x4, r10r = RT["casos"]
    s = {k["nombre"]: m_primary(k)["settling_time"] for k in RT["casos"]}
    faster_same_gains = (s[r10x4["nombre"]] or 9) < 0.9 * (s[r25x1["nombre"]] or 9)
    faster_retuned = (s[r10r["nombre"]] or 9) < 0.9 * (s[r25x1["nombre"]] or 9)
    c.append(
        f"**5. ¿Conviene bajar a 10 ms?** "
        + ("Sí, con el encoder en x4." if faster_same_gains else
           ("Solo si además subes Kp, y siempre con el encoder en x4." if faster_retuned else "No."))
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

    # 6. Delay ------------------------------------------------------------------
    sweep = RE["barrido_retardo"]
    last_ok = max((f["d"] for f in sweep if f["ok"]), default=0)
    failure = RE["retardo_falla"]
    unstable = next((f for f in sweep if f["m1"]["settling_time"] is None), None)
    r0, r1, r2 = (sweep[d]["m1"] for d in (0, 1, 2))
    wc = GAINS[0] * K_REF / TAU
    c.append(
        f"**6. ¿Cuánto retardo aguanta el lazo?** Hasta {last_ok} ciclos ({last_ok * TS_MS} ms) "
        f"de retardo extra cumple sobrepaso ≤ {REQ_OVERSHOOT:.0f} % y converge"
        + (f"; con {failure['d']} ciclos ({failure['ms']} ms) el sobrepaso ya es "
           f"{max(failure['m0']['overshoot_pct'], failure['m1']['overshoot_pct']):.1f} %" if failure else "")
        + (f", y con {unstable['d']} ciclos ({unstable['ms']} ms) oscila tanto que ya no se "
           f"establece en los 3 s simulados" if unstable else "")
        + f". El retardo de 1 o 2 ciclos que puede meter el firmware casi no se nota: en el escalón "
        f"6→3 el sobrepaso es {r0['overshoot_pct']:.1f} / {r1['overshoot_pct']:.1f} / "
        f"{r2['overshoot_pct']:.1f} % y el IAE {r0['iae']:.3f} / {r1['iae']:.3f} / {r2['iae']:.3f} "
        f"(0, 1 y 2 ciclos). La teoría coincide. El lazo cruza ganancia unitaria en ω = 1/τcl = "
        f"{wc:.1f} rad/s, así que cada 25 ms de retardo le quita "
        f"{math.degrees(wc * TS_MS / 1000):.1f}° de margen de fase ({sweep[0]['pm']:.0f}° sin "
        f"retardo extra, {sweep[2]['pm']:.0f}° con 2 ciclos)"
        + (f"; con {failure['pm']:.0f}° de margen el sobrepaso ya pasa de {REQ_OVERSHOOT:.0f} %" if failure else "")
        + f", y el margen llega a 0° cerca de {(math.pi / 2 / wc) / (TS_MS / 1000) - 1:.0f} ciclos. "
        f"El lazo aguanta tanto retardo porque es lento.")

    # 7. Crash ------------------------------------------------------------------
    fw, without, c84 = (RE[k]["choque"] for k in ("choque_fw", "choque_sin", "choque_84"))
    protect = c84["i_motor_bloqueo"] > I_DRIVER_AVG_A
    ifw, isin = RE["inal_fw"], RE["inal_sin"]
    c.append(
        f"**7. ¿Qué pasa en un choque y hay que proteger algo?** Con la rueda trabada 300 ms el PWM se "
        f"queda en 255 durante {fw['sat_bloqueo_ms']:.0f} ms. El anti-windup del firmware detiene el "
        f"integral casi de inmediato: el término I sube de {fw['i_antes']:.0f} a {fw['i_max']:.0f} PWM "
        f"(sin anti-windup llegaría a {without['i_max']:.0f}). Al soltarse, el sobrepaso es "
        f"{fw['sobrepaso_suelta']:.1f} % (pico {fw['v_pico']:.2f} RPS) y se recupera en "
        f"{_t_o(fw['recuperacion'])}, casi lo mismo que un arranque desde 0. Sin anti-windup el "
        f"sobrepaso sería {without['sobrepaso_suelta']:.1f} % (pico {without['v_pico']:.2f} RPS) y "
        f"{'se recuperaría en ' + _t_o(without['recuperacion']) if without['recuperacion'] else 'no se recupera en los 2.2 s simulados'}. "
        f"Con saturación sostenida (target inalcanzable durante 2 s) se ve igual: el término I se "
        f"queda en {ifw['i_max']:.0f} PWM con el anti-windup del firmware y sube a {isin['i_max']:.0f} "
        f"sin él; al pedir después 3 RPS se establece en {_t(m_primary(ifw)['settling_time'])} "
        f"contra {_t_o(m_primary(isin)['settling_time'])} (IAE {m_primary(ifw)['iae']:.3f} contra "
        f"{m_primary(isin)['iae']:.3f}). El anti-windup del firmware funciona; no hay que tocarlo. "
        f"Lo que sí hay que proteger es el motor y el driver. Con la "
        f"corriente de bloqueo supuesta ({I_STALL_REF_A:.1f} A a 6 V), el motor pide "
        f"{fw['i_motor_bloqueo']:.2f} A a 6 V y {c84['i_motor_bloqueo']:.2f} A a 8.4 V, "
        + ("por encima de los 1.2 A promedio del TB6612 (el pico de 3.2 A sí lo aguanta). "
           if protect else "debajo de los 1.2 A promedio del TB6612, pero sin margen. ")
        + "Conviene detectar el bloqueo (PWM ≥ ~200 y velocidad medida ≈ 0 durante más de ~200 ms) y, "
          "en ese caso, limitar el PWM y congelar o reiniciar el integral.")
    return c


# ---------------------------------------------------------------------------
# Main program
# ---------------------------------------------------------------------------
def unique_path(folder, name, ext, stamp):
    """graficas/<name>_<stamp>.<ext>; if it already exists, I add _2, _3, ... (never overwrites)."""
    os.makedirs(folder, exist_ok=True)
    path = os.path.join(folder, f"{name}_{stamp}.{ext}")
    k = 2
    while os.path.exists(path):
        path = os.path.join(folder, f"{name}_{stamp}_{k}.{ext}")
        k += 1
    return path


def main():
    stamp = datetime.now().strftime("%Y-%m-%d_%H%M")
    rep = Report()
    kp, ki, kd = GAINS
    print("=== ESCENARIOS EXTRA DEL PID DE VELOCIDAD (VSS) ===")
    print(f"Base: {base.__name__}.py  ·  Kp = {kp:.2f}, Ki = {ki:.2f}, Kd = {kd:g}, Ts = {TS_MS} ms")
    equivalence = check_equivalence()
    print(f"Comprobación: sin efectos nuevos la simulación es {equivalence}.")

    rep.md.append(f"# Resultados de escenarios del PID de velocidad (VSS)\n\n"
                  f"Generado por `pid_vss_escenarios.py` el {datetime.now():%Y-%m-%d %H:%M}. "
                  f"Base: `{base.__name__}.py` (sin modificar).\n\n"
                  f"Ganancias: Kp = {kp:.2f}, Ki = {ki:.2f}, Kd = {kd:g}, lazo de {TS_MS} ms, "
                  f"PWM ±{PWM_MAX:.0f}. K = {K_REF:.4f} RPS/PWM a {V_REF:g} V, τ = {TAU} s.\n\n"
                  f"Comprobación: sin efectos nuevos la simulación es {equivalence}.\n")
    rep.title("Supuestos")
    for s in (
            f"Planta realista del base: zona muerta {REAL_PLANT['deadzone_pwm']:.0f} PWM, fricción "
            f"{REAL_PLANT['friction_pwm']:.0f} PWM, ruido {REAL_PLANT['noise_std']} RPS, encoder "
            f"{REAL_PLANT['pulses_per_rev']} pulsos/vuelta (x1), semilla {REAL_PLANT['seed']}.",
            f"Batería: K_real = K_{V_REF:g}V × V_bat/{V_REF:g}. La zona muerta es un voltaje "
            f"({REAL_PLANT['deadzone_pwm'] / PWM_MAX * V_REF:.2f} V), así que en PWM vale "
            f"{REAL_PLANT['deadzone_pwm']:.0f}×{V_REF:g}/V_bat. La fricción es un par y no cambia.",
            f"Caída al arrancar: resistencia interna equivalente {INTERNAL_R_DROP_OHM} Ω (batería + "
            f"cables + switch, pesimista), {N_MOTORS} motores arrancando juntos, corriente de "
            f"bloqueo {I_STALL_REF_A} A a 6 V (supuesto: hay que medirla). Además, una caída severa "
            f"supuesta: 7.4 V que caen {SEVERE_DROP_V} V al arrancar y se recuperan con τ = "
            f"{SEVERE_DROP_TAU * 1000:.0f} ms (prueba de esfuerzo).",
            "Descarga de 8.4 a 7.0 V en 10 s: lineal y exagerada a propósito (una LiPo real tarda "
            "minutos); sirve como prueba de esfuerzo.",
            f"Modo freno: short brake, bornes en corto; frena con la τ = {TAU} s normal (es lo que ya "
            f"hacía MotorPlant). Modo libre: salidas en alta impedancia; sin par eléctrico, solo la "
            f"parte mecánica: τ·dv/dt = −{COAST_FRACTION}·v − K·F·signo(v). "
            f"{COAST_FRACTION} = fracción del amortiguamiento que es mecánica (supuesto). Solo aplica "
            f"cuando |PWM| < {PWM_ZERO} (el registro de 8 bits queda en 0).",
            "Retardo: el PWM calculado en el ciclo k se aplica en el ciclo k + d. El lazo base ya "
            "tiene ~1 ciclo de retardo efectivo (medio ciclo por el retenedor del PWM y medio por "
            "la ventana del encoder).",
            f"Feedforward: PWM_ff = target/{K_REF:.4f} + signo(target)×{FF_STANDARD['offset_pwm']:.0f}, "
            f"sumado a la salida del PI (el anti-windup del PI no lo ve). Variante extra «FF corregido»: "
            f"offset = fricción ({FF_FIXED['offset_pwm']:.0f}) y el PI recibe el target filtrado "
            f"con τ = {TAU} s.",
            "Saturación: el escalón al 95 % casi no satura con esta sintonía (Kp·K = 1 pide desde el "
            "inicio el PWM de estado estable), así que también se prueba un target inalcanzable "
            "(110 %). «Sin anti-windup» = el PID sin límites internos (max_output = 0) y el ±255 "
            "aplicado afuera.",
            "Freno vs. libre con el PID en una sola dirección (one_direction_only = True), que es "
            "cuando el PID recorta el PWM a 0; con el PID bidireccional el PWM casi nunca es 0 exacto.",
            f"Compensación: comando × {V_REF:g}/max(V_medido, {V_MIN_SAFETY} V), con ruido del ADC "
            f"σ = {SIGMA_ADC_V} V.",
            "Choque: velocidad real = 0 sin importar el PWM durante 300 ms (de 1.5 a 1.8 s).",
            "Escenarios de feedforward con batería de 7.4 V (2S nominal), salvo el de descarga.",
            "Lazo a 10 ms y encoder x4 a 6 V para aislar el efecto del muestreo.",
    ):
        rep.text(f"- {s}")

    # ---------------- Group 1 ----------------
    RB = group_battery()
    rep.title("1. Batería")
    rep.text("Ganancia del lazo y constante de tiempo esperada (con cancelación polo-cero el lazo "
              "cerrado es de primer orden: τcl = τ/(Kp·K_real)).")
    rows = []
    for v in (6.0, 7.4, 8.4):
        kr = K_REF * v / V_REF
        rows.append((f"{v:.1f} V", f"{kr:.4f}", f"{kp * kr:.2f}", f"{TAU / (kp * kr):.3f}",
                      f"{ExtendedMotorPlant(battery=Battery(v), **REAL_PLANT).max_speed(PWM_MAX):.2f}",
                      f"{6.0 / kr + REAL_PLANT['friction_pwm']:.0f}",
                      f"{REAL_PLANT['deadzone_pwm'] * V_REF / v:.1f}"))
    rep.table(("Batería", "K real", "Kp·K", "τcl teórica s", "V máx RPS", "PWM para 6 RPS",
               "Zona muerta PWM"), rows)
    cases = [RB["6.0"], RB["7.4"], RB["8.4"], RB["descarga"], RB["caida"], RB["caida_severa"]]
    path = unique_path(PLOTS_FOLDER, "bateria", "png", stamp)
    plot(cases, path, f"Batería: ganancias de 6 V con 6.0, 7.4 y 8.4 V, descarga y caídas al "
                          f"arrancar (Kp {kp:.1f}, Ki {ki:.1f}, Ts {TS_MS} ms)", columns=3)
    rep.image(path, "Batería")
    rep.table(COLUMNS, rows_of(cases + [RB["caida_ref"]]))
    d = discharge_analysis(RB["descarga"])
    rep.text(f"\nDescarga: el término I pasa de {d['i_ini']:.0f} a {d['i_fin']:.0f} PWM y el PWM de "
              f"{d['pwm_ini']:.0f} a {d['pwm_fin']:.0f} para sostener 6 RPS; peor error medio en "
              f"ventanas de 0.5 s: {d['peor_error_medio']:.3f} RPS.")
    for k, label in (("caida", "Caída por resistencia interna"), ("caida_severa", "Caída severa supuesta")):
        lc = RB[k]["log"]
        below7 = float(np.sum(lc["v_bat"] < 7.0) * TS_MS)
        rep.text(f"{label}: el voltaje baja a {np.min(lc['v_bat']):.2f} V y pasa {below7:.0f} ms por "
                  f"debajo de 7.0 V. Establecimiento {_t(m_primary(RB[k])['settling_time'])} contra "
                  f"{_t(m_primary(RB['caida_ref'])['settling_time'])} con batería ideal; IAE "
                  f"{m_primary(RB[k])['iae']:.3f} contra {m_primary(RB['caida_ref'])['iae']:.3f}.")

    # ---------------- Group 2 ----------------
    RE = group_scenarios()
    rep.title("2. Escenarios que faltaban")
    cases = [RE["reversa"], RE["baja_0.5"], RE["baja_0.8"], RE["baja_1.0"], RE["sat_fw"],
             RE["inal_fw"], RE["inal_sin"], RE["choque_fw"], RE["choque_sin"], RE["retardo_0"],
             RE["retardo_1"], RE["retardo_2"]]
    if RE["retardo_falla"] is not None:
        cases.append(RE["retardo_falla"]["caso"])
    path = unique_path(PLOTS_FOLDER, "escenarios_faltantes", "png", stamp)
    plot(cases, path, f"Escenarios: reversa, velocidad baja, saturación, choque y retardo "
                          f"(Kp {kp:.1f}, Ki {ki:.1f}, Ts {TS_MS} ms, 6 V)", columns=5)
    rep.image(path, "Escenarios faltantes")
    rep.table(COLUMNS, rows_of(cases + [RE["sat_sin"], RE["choque_84"]]))

    rep.title("2a. Velocidad baja: barrido", level=3)
    vmin_theory = ExtendedMotorPlant(**REAL_PLANT).min_sustained_speed()
    rep.table(("Target RPS", "¿Gira sin pararse?", f"¿Estable (rizado ≤ {STABLE_RIPPLE:.0%})?",
               "Periodos parada", "Error medio", "Rizado RPS", "Rizado %", "V mín"),
              [(f"{r['objetivo']:.2f}", "sí" if r["gira"] else "no", "sí" if r["sostiene"] else "no",
                r["paradas"], f"{r['error_medio']:+.3f}", f"{r['rizado']:.3f}",
                f"{r['rizado_pct']:.0f}", f"{r['v_min']:.3f}")
               for r in RE["barrido_baja"]])
    rep.text(f"\nCriterio (últimos 2 s): «gira» = la rueda nunca toca 0 y el error medio es ≤ 5 %; "
              f"«estable» = además el rizado pico a pico es ≤ {STABLE_RIPPLE:.0%} del target. "
              f"Gira sin pararse desde {_n(RE['v_min_gira'], '{:.2f} RPS')}; es estable desde "
              f"{_n(RE['v_min_estable'], '{:.2f} RPS')}. Teórica por zona muerta y fricción: "
              f"K·(zona muerta − fricción) = {vmin_theory:.2f} RPS. Debajo de eso el PI entra en un ciclo "
              f"límite: empuja por encima de la zona muerta, la rueda se pasa, el PWM baja de la zona "
              f"muerta y la rueda frena; el promedio da el target, pero oscilando.")

    rep.title("2b. Saturación y anti-windup", level=3)
    for k in ("sat_fw", "sat_sin", "inal_fw", "inal_sin"):
        cs = RE[k]
        m0, m1 = cs["metricas"]
        rep.text(f"- {cs['nombre']}: {m0['t_sat_ms']:.0f} ms saturado en el primer tramo, integral máx "
                  f"{cs['integral_max']:.3f} RPS·s (I máx {cs['i_max']:.0f} PWM). Al pedir 3 RPS: "
                  f"subida {_t(m1['rise_time'])}, establecimiento {_t(m1['settling_time'])}, sobrepaso "
                  f"{m1['overshoot_pct']:.1f} %, IAE {m1['iae']:.3f}.")

    rep.title("2c. Choque (rueda trabada 300 ms)", level=3)
    rows = []
    for k in ("choque_fw", "choque_sin", "choque_84"):
        ch = RE[k]["choque"]
        rows.append((RE[k]["nombre"], f"{ch['integral_antes']:.3f}", f"{ch['integral_max']:.3f}",
                      f"{ch['i_antes']:.0f}", f"{ch['i_max']:.0f}", f"{ch['sobrepaso_suelta']:.1f}",
                      f"{ch['v_pico']:.2f}", _n(ch["recuperacion"], "{:.3f}"),
                      f"{ch['sat_bloqueo_ms']:.0f}", f"{ch['i_motor_bloqueo']:.2f}"))
    rep.table(("Caso", "Integral antes", "Integral máx", "I antes", "I máx", "Sobrep. al soltar %",
               "V pico", "Recuperación s", "Sat. ms", "I motor A"), rows)

    rep.title("2d. Retardo: barrido", level=3)
    rep.table(("Retardo", "ms", "Margen fase teórico °", "Sobrep. 0→6 %", "Sobrep. 6→3 %",
               "Establec. 6→3 s", "IAE 6→3", "Ruido PWM", "Cumple"),
              [(f["d"], f["ms"], f"{f['pm']:.0f}", f"{f['m0']['overshoot_pct']:.1f}",
                f"{f['m1']['overshoot_pct']:.1f}", _n(f["m1"]["settling_time"], "{:.3f}"),
                f"{f['m1']['iae']:.3f}", f"{f['m1']['ruido_pwm']:.2f}", "sí" if f["ok"] else "no")
               for f in RE["barrido_retardo"]])

    # ---------------- Group 3 ----------------
    RP = group_stop()
    rep.title("3. Modo freno vs. modo libre (TB6612FNG)")
    rep.text("Tabla de verdad del datasheet (Toshiba TB6612FNG, rev. 2007-06-30, pág. 4): con "
              "IN1/IN2 en una dirección y PWM = L las salidas quedan L/L, «short brake»; con "
              "IN1 = IN2 = L y PWM = H quedan en alta impedancia, «stop» (motor libre); IN1 = IN2 = H "
              "también es short brake; STBY = L es standby. En cada fase apagada del PWM el driver pasa "
              "por un tiempo muerto y luego a short brake (los dos MOSFET de abajo encendidos).")
    cases = [RP["freno_60"], RP["libre_60"], RP["freno_63"], RP["libre_63"], RP["bidir_60"]]
    path = unique_path(PLOTS_FOLDER, "freno_vs_libre", "png", stamp)
    plot(cases, path, f"TB6612FNG: freno (short brake) vs. libre (stop) con PWM = 0 "
                          f"(PID de una dirección, Kp {kp:.1f}, Ki {ki:.1f})")
    rep.image(path, "Freno vs libre")
    rep.table(COLUMNS, rows_of(cases))
    rep.table(("Caso", "Tiempo a parar s", "Tiempo a 3 RPS s", "PWM mín (2-4 s)",
               "Ciclos con PWM 0", "Integral al parar", "I al parar", "Re-arranque s"),
              [(RP[k]["nombre"], _n(RP[k]["t_parado"], "{:.3f}"), _n(RP[k]["t_a_3"], "{:.3f}"),
                f"{RP[k]['pwm_min_despues']:.0f}", RP[k]["ciclos_pwm_cero"],
                f"{RP[k]['integral_parado']:+.3f}", f"{RP[k]['i_parado']:+.0f}",
                _n(RP[k]["rearranque"], "{:.3f}"))
               for k in ("freno_60", "libre_60", "bidir_60", "freno_63", "libre_63")])
    rep.text("\n«Re-arranque» = tiempo desde que se vuelve a pedir 6 RPS (t = 4 s) hasta que la rueda "
              "pasa de 0.1 RPS. Si el integral quedó negativo, el PID primero tiene que «pagar esa "
              "deuda» antes de dar PWM positivo.")
    rep.text("\nLazo abierto (PWM = 0 de golpe desde 6 RPS):")
    rep.table(("Modo", "6 → 3 RPS s", "6 → 0 RPS s"),
              [(r["modo"], _n(r["t3"], "{:.3f}"), _n(r["t0"], "{:.3f}")) for r in RP["lazo_abierto"]])

    # ---------------- Group 4 ----------------
    RF = group_ff()
    rep.title("4. Feedforward y compensación de batería")
    cases = [RF[(scen_key, v)] for scen_key, *_ in FF_SCENARIOS for v, _ in VARIANTS]
    path = unique_path(PLOTS_FOLDER, "feedforward_compensacion", "png", stamp)
    plot(cases, path, f"Feedforward y compensación de batería: {len(VARIANTS)} variantes × "
                          f"{len(FF_SCENARIOS)} escenarios (Kp {kp:.1f}, Ki {ki:.1f}, Ts {TS_MS} ms)",
             columns=len(VARIANTS))
    rep.image(path, "Feedforward y compensación")
    rep.text("Las primeras cuatro variantes son las pedidas; «FF corregido + comp» es extra para "
              "mostrar cómo se arregla el feedforward.")
    rep.table(COLUMNS, rows_of(cases, all_segments=False))
    rows = []
    for v, _ in VARIANTS:
        dd = RF[("descarga", v)]["descarga"]
        bb = RF[("baja", v)]["baja"]
        rows.append((v, f"{dd['peor_error_medio']:.3f}", f"{dd['i_ini']:.0f} → {dd['i_fin']:.0f}",
                      f"{bb['rizado']:.3f}", bb["paradas"], "sí" if bb["sostiene"] else "no"))
    rep.table(("Variante", "Descarga: peor error medio", "Descarga: I", "0.8 RPS: rizado",
               "0.8 RPS: periodos parada", "0.8 RPS: ¿estable?"), rows)

    # ---------------- Group 5 ----------------
    RT = group_10ms()
    rep.title("5. Lazo a 10 ms y encoder x4")
    rep.text("El firmware integra con el dt real (integral += error·dt), así que Kp y Ki NO cambian "
              "al pasar a 10 ms. Si integrara por muestra (integral += error) habría que multiplicar Ki "
              "por Ts. La columna «Kp recalculado» sube Kp hasta que un pulso del encoder mueva el PWM "
              "lo mismo que hoy con 25 ms y x1.")
    rep.table(("Configuración", "RPS por pulso", "PWM por pulso", "Subida s", "Establec. 0→6 s",
               "Sobrep. %", "Establec. 6→3 s", "Ruido PWM", "TV total", "Sat. ms"),
              [(cs["nombre"], f"{cs['res']:.3f}", f"{cs['pwm_por_pulso']:.2f}",
                _n(cs["metricas"][0]["rise_time"], "{:.3f}"),
                _n(cs["metricas"][0]["settling_time"], "{:.3f}"),
                f"{cs['metricas'][0]['overshoot_pct']:.1f}",
                _n(cs["metricas"][1]["settling_time"], "{:.3f}"), f"{cs['ruido_medio']:.2f}",
                f"{cs['tv_total']:.0f}", f"{sum(m['t_sat_ms'] for m in cs['metricas']):.0f}")
               for cs in RT["casos"]])
    path = unique_path(PLOTS_FOLDER, "lazo_10ms_encoder_x4", "png", stamp)
    plot(RT["casos"], path, "Periodo del lazo y resolución del encoder: 25 ms vs 10 ms, x1 vs x4 (6 V)")
    rep.image(path, "10 ms y x4")
    rep.table(COLUMNS, rows_of(RT["casos"]))

    # ---------------- Conclusions ----------------
    rep.title("Conclusiones (generadas a partir de los números)")
    for paragraph in conclusions(RB, RE, RP, RF, RT):
        rep.text("\n" + paragraph)

    md_path = unique_path(HERE, "resultados_escenarios", "md", stamp)
    with open(md_path, "w", encoding="utf-8") as f:
        f.write("\n".join(rep.md))
    print(f"\nReporte guardado en: {md_path}")


if __name__ == "__main__":
    main()
