"""MVP: simulation of the speed PID of one wheel of the VSS robot (closed loop).

The controller is a line-by-line port of PID::compute / PID::reset (pid.cpp),
so what I test here is literally the same algorithm that runs on the Arduino
every 25 ms. The plant is a first-order motor with optional extras to make it
more realistic: dead zone, Coulomb friction, noise and encoder quantization.

Output: table + metrics in the console and respuesta_pid.png next to this file.
"""

import math
import os

import matplotlib

matplotlib.use("Agg")  # I only save the PNG, no window opens
import matplotlib.pyplot as plt
import numpy as np

# System parameters (the basics)
SAMPLE_TIME_MS = 25      # how often the loop runs in the firmware
MAX_PWM = 255.0          # cap on the PID output (max_output)

# --- Real motor data (datasheet) ------------------------------------------
# E-S Motor 1220WG-N20VA-42-EN 6VB45 ("Micro DC Worm Gear Motor w/ Encoder
# - 6V 530RPM"). The values below are the manufacturer's; whatever is marked
# ASSUMED has to be confirmed with the mentors or measured.
MOTOR_RATED_V = 6.0          # motor's rated voltage (V)
MOTOR_NO_LOAD_RPM = 530.0    # no-load RPM at the wheel, at MOTOR_RATED_V
GEAR_RATIO = 42              # gearbox reduction (1:42)
ENCODER_PPR_MOTOR = 7        # pulses per turn of the MOTOR SHAFT (before the gearbox)
SUPPLY_V = 6.0               # ASSUMED: voltage the motor gets with PWM = 255
ENCODER_EDGES = 1            # ASSUMED: 1 = one channel, rising edge;
                             #          2 = one channel, both edges; 4 = quadrature

# --- Step 1: K (plant gain) -----------------------------------------------
# Maximum wheel speed in RPS, corrected for the real voltage:
#   RPS_max = (no-load RPM / 60) * (V_supply / V_nominal) = 530/60 * 1 = 8.83
# K = how many RPS each unit of PWM gives:
#   K = RPS_max / 255 = 8.83 / 255 = 0.0346
MAX_WHEEL_RPS = MOTOR_NO_LOAD_RPM / 60.0 * (SUPPLY_V / MOTOR_RATED_V)
PLANT_GAIN = MAX_WHEEL_RPS / MAX_PWM

# --- Step 2: tau (how "slow" the motor is) --------------------------------
# It's NOT in the datasheet. 0.25 s is a reasonable ASSUMPTION for an N20
# with wheel and robot; pruebas_pid.py sweeps it from 0.1 to 0.4 s. The real value
# comes from the step test (63 % of the final speed = tau).
PLANT_TAU = 0.25

# --- Step 3: encoder resolution at the wheel ------------------------------
#   pulses per wheel turn = 7 * 42 * ENCODER_EDGES = 294 (with x1)
WHEEL_PULSES_PER_REV = ENCODER_PPR_MOTOR * GEAR_RATIO * ENCODER_EDGES

SETTLING_BAND = 0.02     # settling band: ±2 % of the step
STEADY_WINDOW_S = 0.5    # window at the end I use for the steady-state error
REQ_SETTLING_S = 2.0     # what scenario 1 has to meet
REQ_OVERSHOOT_PCT = 10.0  # scenario 1 requirement

# --- Step 4: Tuning: PI with pole-zero cancellation (the math part) -------

# Plant:        P(s) = K / (tau*s + 1)            K = 0.0346 RPS/PWM, tau = 0.25 s
# Controller:   C(s) = Kp + Ki/s = Kp*(s + Ki/Kp)/s
#
# The idea: I put the PI's zero right on top of the plant's pole
# (Ki/Kp = 1/tau) and they cancel out. What's left is L(s) = Kp*K/(tau*s), and the
# closed loop turns into a first order, super simple:
#
#     T(s) = 1 / (tau_cl*s + 1),   tau_cl = tau / (Kp*K)
#
# A first order has no overshoot (it doesn't go past the target, zero drama);
# t_rise(10-90 %) = 2.2*tau_cl and t_settling(2 %) = 3.9*tau_cl.
# I pick tau_cl = 0.25 s and get:
#
#     Kp = tau / (K*tau_cl) = 0.25 / (0.0346*0.25) = 28.9
#     Ki = Kp / tau         = 28.9 / 0.25          = 115.5
#     Kd = 0   (with a first-order plant the D only amplifies the encoder noise)
#
# Prediction: t_rise ~ 0.55 s, t_settling ~ 1.0 s, overshoot 0 %.
# Since Kp*K = 1, the ideal PWM stays constant (target/K = 173 for 6 RPS) and it
# doesn't saturate. And it isn't worth making it faster: the initial kick is
# Kp*target and it already saturates if Kp > 255/6 = 42.5 (for 6 RPS); also every
# encoder pulse moves the PWM Kp/(N*Ts). More aggressive = more PWM noise, not worth it.
# (Heads up: the numbers in this comment are for the data above; if you change
# SUPPLY_V or PLANT_TAU, the program recomputes and prints the new values.)
DESIRED_TAU_CL = 0.25


def tune_pi_pole_cancellation(gain, tau, tau_cl):
    """Gives you (kp, ki, kd) of the PI whose zero cancels the pole of K/(tau*s+1).

    kp = tau/(gain*tau_cl), ki = kp/tau, kd = 0. tau_cl is the time constant
    you want in closed loop (continuous model, it doesn't correct for the
    25 ms sampling).
    """
    kp = tau / (gain * tau_cl)
    return kp, kp / tau, 0.0



# Controller (port of pid.h / pid.cpp, as is)
PID_ACCEPT_POSITIVES_ONLY = True
PID_ACCEPT_NEGATIVES_ONLY = False


def _clamp(v, lo, hi):
    """Same as pid.cpp's clamp, same order of comparisons."""
    return lo if v < lo else (hi if hi < v else v)


class PIDController:
    """Port of PID::PidParameters + PID::compute + PID::reset (pid.cpp).

    The attributes named like the firmware's (kp, ki, kd, max_output,
    min_output, error_threshold, integral_error, previous_error,
    last_iteration_ms, first_run, target, error, output, one_direction_only,
    accept_type, reset_within_threshold) do the same as in the C++ struct.

    I copied it as is, quirks and all:
      * first_run: it doesn't integrate; the output is kp*error clipped to
        [-max_output, min_output] (yes, the upper limit is min_output, that's
        how pid.cpp has it; with min_output = 0 a positive error comes out as 0).
      * Integral: it doesn't accumulate if |error| <= error_threshold, or if the
        PREVIOUS cycle's output was saturated and the error pushes the same way.
        What was already accumulated is never undone.
      * The derivative is on the error.
      * min_output > 0: if |output| < min_output, it's forced to 0.
      * reset_within_threshold: if |error| < error_threshold in ONE single cycle
        (there's no cycle counter), it calls reset(), which clears the integral,
        previous_error, error, target and also output (that cycle outputs 0), and
        leaves first_run = True for the next cycle.

    There are two flags that DON'T exist in the firmware. They come off so they
    don't change the algorithm we're validating:
      * derivative_on_measurement: D = -kd * d(measurement)/dt instead of
        kd * d(error)/dt (so there's no derivative kick when the target changes).
      * fix_first_run_clamp: uses max_output as the upper limit in first_run.

    p_term, i_term, d_term, was_reset and reset_count are only for diagnostics.
    """

    def __init__(self, kp, ki, kd, max_output=0.0, min_output=0.0,
                 error_threshold=0.0, one_direction_only=False,
                 accept_type=PID_ACCEPT_POSITIVES_ONLY,
                 reset_within_threshold=False,
                 derivative_on_measurement=False, fix_first_run_clamp=False):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.max_output = max_output
        self.min_output = min_output
        self.error_threshold = error_threshold
        self.one_direction_only = one_direction_only
        self.accept_type = accept_type
        self.reset_within_threshold = reset_within_threshold
        self.derivative_on_measurement = derivative_on_measurement
        self.fix_first_run_clamp = fix_first_run_clamp

        self.integral_error = 0.0
        self.previous_error = 0.0
        self.last_iteration_ms = 0
        self.first_run = True
        self.target = 0.0
        self.error = 0.0
        self.output = 0.0

        self._previous_measurement = 0.0
        self.p_term = 0.0
        self.i_term = 0.0
        self.d_term = 0.0
        self.was_reset = False
        self.reset_count = 0

    def reset(self):
        """Same as PID::reset: zeroes the state and re-arms first_run.

        It doesn't touch gains or limits. Heads up: it also clears target and
        output, just like the firmware.
        """
        self.integral_error = 0.0
        self.previous_error = 0.0
        self.output = 0.0
        self.error = 0.0
        self.target = 0.0
        self.last_iteration_ms = 0
        self.first_run = True

    def compute(self, current_time_ms):
        """Same as PID::compute. It reads self.error (the caller sets it) and
        updates self.output. current_time_ms plays the role of millis().
        Returns self.output."""
        self.was_reset = False
        measurement = self.target - self.error

        if self.first_run:
            self.last_iteration_ms = current_time_ms
            self.previous_error = self.error
            self._previous_measurement = measurement
            self.first_run = False

            initial_output = self.kp * self.error
            self.p_term, self.i_term, self.d_term = initial_output, 0.0, 0.0

            if self.min_output > 0.0 and abs(initial_output) < self.min_output:
                initial_output = 0.0

            if self.max_output > 0.0:
                # pid.cpp: clamp(initial_output, -pid.max_output, pid.min_output)
                upper = self.max_output if self.fix_first_run_clamp else self.min_output
                self.output = _clamp(initial_output, -self.max_output, upper)
            else:
                self.output = initial_output
            return self.output

        delta_time_ms = current_time_ms - self.last_iteration_ms
        if delta_time_ms == 0:
            return self.output
        delta_time_s = delta_time_ms / 1000.0

        p_term = self.kp * self.error
        integrate = True

        if abs(self.error) <= self.error_threshold:
            integrate = False

        if self.max_output > 0.0:
            # Anti-windup: it looks at the previous cycle's output.
            if ((self.output >= self.max_output and self.error > 0)
                    or (self.output <= -self.max_output and self.error < 0)):
                integrate = False

        if integrate:
            self.integral_error += self.error * delta_time_s

        i_term = self.ki * self.integral_error

        if self.derivative_on_measurement:
            d_term = -self.kd * (measurement - self._previous_measurement) / delta_time_s
        else:
            d_term = self.kd * (self.error - self.previous_error) / delta_time_s

        calculate_output = p_term + i_term + d_term
        self.p_term, self.i_term, self.d_term = p_term, i_term, d_term

        if self.min_output > 0.0 and abs(calculate_output) < self.min_output:
            calculate_output = 0.0

        if self.max_output > 0.0:
            self.output = _clamp(calculate_output, -self.max_output, self.max_output)
        else:
            self.output = calculate_output

        if self.one_direction_only:
            if self.accept_type == PID_ACCEPT_POSITIVES_ONLY and self.output < 0:
                self.output = 0.0
            if self.accept_type == PID_ACCEPT_NEGATIVES_ONLY and self.output > 0:
                self.output = 0.0

        if self.reset_within_threshold and abs(self.error) < self.error_threshold:
            self.reset()
            self.was_reset = True
            self.reset_count += 1
        else:
            self.previous_error = self.error
            self._previous_measurement = measurement
            self.last_iteration_ms = current_time_ms

        return self.output

    def update(self, target, measurement, current_time_ms):
        """What I assume the Arduino loop does every cycle: it writes target and
        error = target - measurement, calls compute() and uses output as the PWM.
        (I didn't see the code that calls PID::compute; if the robot writes the
        target only once, reset() leaves it at 0, watch out for that.)
        """
        self.target = target
        self.error = target - measurement
        return self.compute(current_time_ms)


# Plant
class MotorPlant:
    """Motor + wheel as a first-order system: tau * dv/dt = K*pwm - v.

    speed is the real speed (RPS) and position the accumulated angle (turns).
    The effects are optional and each one turns off with the value it says:

      * deadzone_pwm (0 = no dead zone): if |pwm| < deadzone_pwm the motor gets
        no push (effective pwm = 0). If it was already spinning, it slows down
        by inertia, it doesn't stop dead.
      * friction_pwm (0 = no friction): Coulomb friction in PWM units. It always
        opposes the motion with the same magnitude and, at rest, it stays put
        as long as the push doesn't beat it.
      * pulses_per_rev (None = no quantization): the encoder counts whole
        pulses; the measurement is (pulses in the last window) / (N * sample_time).
        Without quantization you measure the instantaneous speed.
      * noise_std (0 = no noise): standard deviation (RPS) of the Gaussian noise
        added to the measurement.

    It does NOT model inductance, mechanical backlash, battery sag or compute
    delay. The PWM stays constant during each control period.
    """

    def __init__(self, gain=PLANT_GAIN, tau=PLANT_TAU, deadzone_pwm=0.0,
                 friction_pwm=0.0, noise_std=0.0, pulses_per_rev=None,
                 sample_time=SAMPLE_TIME_MS / 1000.0, physics_dt=0.001, seed=0):
        self.gain = gain
        self.tau = tau
        self.deadzone_pwm = deadzone_pwm
        self.friction_pwm = friction_pwm
        self.noise_std = noise_std
        self.pulses_per_rev = pulses_per_rev
        self.sample_time = sample_time
        self.physics_dt = physics_dt
        self.rng = np.random.default_rng(seed)

        self.speed = 0.0
        self.position = 0.0
        self._last_count = 0

    def max_speed(self, max_pwm):
        """Steady-state speed with |pwm| = max_pwm (RPS), that is, the ceiling."""
        if max_pwm < self.deadzone_pwm:
            return 0.0
        return max(0.0, self.gain * (max_pwm - self.friction_pwm))

    def min_sustained_speed(self):
        """The lowest speed (other than 0) that a constant PWM can hold: the one
        a PWM exactly equal to the dead zone gives. 0 if there's no dead zone."""
        if self.deadzone_pwm <= 0.0:
            return 0.0
        return max(0.0, self.gain * (self.deadzone_pwm - self.friction_pwm))

    def encoder_resolution(self):
        """How many RPS one pulse is worth in a window (0 if there's no quantization)."""
        if not self.pulses_per_rev:
            return 0.0
        return 1.0 / (self.pulses_per_rev * self.sample_time)

    def step(self, pwm, duration):
        """Advances the physics `duration` seconds with a constant PWM (Euler with
        step physics_dt). Returns the real speed at the end."""
        effective = 0.0 if abs(pwm) < self.deadzone_pwm else pwm
        drive = self.gain * effective          # speed the PWM pushes towards
        friction = self.gain * self.friction_pwm
        n = max(1, int(round(duration / self.physics_dt)))
        h = duration / n
        for _ in range(n):
            if abs(self.speed) > 1e-9:
                opposing = math.copysign(friction, self.speed)
                new_speed = self.speed + h * (drive - self.speed - opposing) / self.tau
                if new_speed * self.speed < 0 and abs(drive) <= friction:
                    new_speed = 0.0            # friction brakes, it doesn't make it spin backwards
            elif abs(drive) <= friction:
                new_speed = 0.0                # still, and not enough push
            else:
                new_speed = h * (drive - math.copysign(friction, drive)) / self.tau
            self.position += 0.5 * (self.speed + new_speed) * h
            self.speed = new_speed
        return self.speed

    def read_encoder(self):
        """Speed measurement (RPS) the way the firmware would see it.

        Call it once per control period: with quantization, every call closes
        the counting window and opens the next one.
        """
        if self.pulses_per_rev:
            count = math.floor(self.position * self.pulses_per_rev)
            measured = (count - self._last_count) / (self.pulses_per_rev * self.sample_time)
            self._last_count = count
        else:
            measured = self.speed
        if self.noise_std > 0.0:
            measured += self.rng.normal(0.0, self.noise_std)
        return measured


# Simulation and metrics

def target_at(schedule, t):
    """Which target applies at instant t, given a list [(t_start, target), ...]."""
    current = schedule[0][1]
    for start, value in schedule:
        if t >= start - 1e-9:
            current = value
    return current


def validate_target(target, plant, max_output):
    """Warns on the console if the target can't be held with this plant.

    Returns True if |target| <= the plant's maximum speed with max_output.
    """
    vmax = plant.max_speed(max_output)
    vmin = plant.min_sustained_speed()
    if abs(target) > vmax:
        print(f"  ADVERTENCIA: target {target:.2f} RPS > velocidad máxima de la planta "
              f"({vmax:.2f} RPS con PWM {max_output:.0f}). Es inalcanzable.")
        return False
    if 0.0 < abs(target) < vmin:
        print(f"  ADVERTENCIA: target {target:.2f} RPS por debajo de {vmin:.2f} RPS, "
              f"la mínima sostenible con la zona muerta; el motor oscilará.")
    else:
        print(f"  Target {target:.2f} RPS alcanzable (máximo de la planta: {vmax:.2f} RPS).")
    return True


def simulate(pid, plant, schedule, duration_s):
    """Runs the closed loop and returns a dict of arrays, one entry per cycle.

    Each cycle goes in the same order as in the firmware: read the encoder,
    compute the PID, apply the PWM for the next 25 ms. `speed` is the plant's
    real speed at sampling time; `measured` is what the PID sees.
    """
    n = int(round(duration_s * 1000 / SAMPLE_TIME_MS))
    keys = ("t", "target", "speed", "measured", "error", "pwm", "p", "i", "d", "reset")
    log = {k: np.zeros(n) for k in keys}
    for k in range(n):
        now_ms = k * SAMPLE_TIME_MS            # fake millis()
        t = now_ms / 1000.0
        target = target_at(schedule, t)
        measured = plant.read_encoder()
        pwm = pid.update(target, measured, now_ms)
        row = (t, target, plant.speed, measured, target - measured, pwm,
               pid.p_term, pid.i_term, pid.d_term, float(pid.was_reset))
        for key, value in zip(keys, row):
            log[key][k] = value
        plant.step(pwm, SAMPLE_TIME_MS / 1000.0)
    return log


def _first_crossing(ts, progress, level):
    """First (interpolated) instant where progress >= level; None if it never gets there."""
    idx = np.nonzero(progress >= level)[0]
    if idx.size == 0:
        return None
    i = idx[0]
    if i == 0:
        return float(ts[0])
    frac = (level - progress[i - 1]) / (progress[i] - progress[i - 1])
    return float(ts[i - 1] + frac * (ts[i] - ts[i - 1]))


def step_metrics(log, t_start, t_end, target):
    """Step metrics, computed on the plant's REAL speed (not what the encoder
    measures).

    The step goes from the speed at t_start to `target`, and the times are
    counted from t_start. The settling band is ±2 % of the step's amplitude.
    The steady-state error is the mean of (target - speed) over the last
    STEADY_WINDOW_S; the ripple is the peak-to-peak in that window. If a time
    isn't reached within the segment, it comes out as None.
    """
    mask = (log["t"] >= t_start - 1e-9) & (log["t"] < t_end - 1e-9)
    ts = log["t"][mask] - t_start
    ys = log["speed"][mask]
    y0 = ys[0]
    amplitude = target - y0
    band = SETTLING_BAND * abs(amplitude)
    progress = (ys - y0) / amplitude

    t10 = _first_crossing(ts, progress, 0.1)
    t90 = _first_crossing(ts, progress, 0.9)
    rise = (t90 - t10) if (t10 is not None and t90 is not None) else None

    outside = np.nonzero(np.abs(ys - target) > band)[0]
    if outside.size == 0:
        settling = 0.0
    elif outside[-1] == len(ys) - 1:
        settling = None
    else:
        settling = float(ts[outside[-1] + 1])

    tail = ys[ts >= ts[-1] - STEADY_WINDOW_S + 1e-9]
    ss_error = float(target - tail.mean())
    return {
        "t_start": t_start, "target": target, "y0": float(y0),
        "amplitude": float(amplitude), "band": float(band),
        "overshoot_pct": float(max(0.0, (progress.max() - 1.0) * 100.0)),
        "rise_time": rise, "settling_time": settling, "ss_error": ss_error,
        "ripple_pp": float(tail.max() - tail.min()),
        "pwm_max": float(np.abs(log["pwm"][mask]).max()),
        "converged": settling is not None and abs(ss_error) <= band,
    }


def _fmt_time(value):
    return "no se alcanza" if value is None else f"{value:.3f} s"


def print_table(log, every_s=0.1):
    """Summary table: one row every `every_s` seconds, not every cycle (otherwise it'd never end)."""
    stride = max(1, int(round(every_s * 1000 / SAMPLE_TIME_MS)))
    header = (f"{'t (s)':>6} | {'Target':>6} | {'Real':>6} | {'Medida':>6} | "
              f"{'Error':>6} | {'PWM':>7} | {'P':>7} | {'I':>7} | {'D':>6}")
    print(header)
    print("-" * len(header))
    for k in range(0, len(log["t"]), stride):
        print(f"{log['t'][k]:>6.2f} | {log['target'][k]:>6.2f} | {log['speed'][k]:>6.2f} | "
              f"{log['measured'][k]:>6.2f} | {log['error'][k]:>6.2f} | {log['pwm'][k]:>7.1f} | "
              f"{log['p'][k]:>7.1f} | {log['i'][k]:>7.1f} | {log['d'][k] + 0.0:>6.1f}")


def print_metrics(m):
    print(f"  Escalón {m['y0']:.2f} -> {m['target']:.2f} RPS (desde t = {m['t_start']:.2f} s)")
    print(f"    Sobrepaso:                 {m['overshoot_pct']:.2f} %")
    print(f"    Tiempo de subida (10-90%): {_fmt_time(m['rise_time'])}")
    print(f"    Tiempo de establec. (2%):  {_fmt_time(m['settling_time'])}")
    print(f"    Error en estado estable:   {m['ss_error']:+.4f} RPS "
          f"(rizado pico a pico {m['ripple_pp']:.4f} RPS)")
    print(f"    PWM máximo usado:          {m['pwm_max']:.1f} de {MAX_PWM:.0f}")


# Plot
INK, INK_2, MUTED = "#0b0b0b", "#52514e", "#898781"
GRID, AXIS, SURFACE = "#e1e0d9", "#c3c2b7", "#fcfcfb"
C_SPEED, C_P, C_I, C_D = "#2a78d6", "#eb6834", "#1baf7a", "#eda100"


def _style_axis(ax):
    ax.set_facecolor(SURFACE)
    ax.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(AXIS)
    ax.tick_params(colors=MUTED, labelsize=9, length=0)


def plot_results(results, path):
    """Saves the figure: one column per scenario. Row (a): real speed, measured
    speed and target. Row (b): applied PWM and the P, I, D terms with the
    saturation line."""
    n = len(results)
    fig, axes = plt.subplots(2, n, figsize=(4.7 * n, 7.6), squeeze=False,
                             sharey="row", facecolor=SURFACE)
    for col, res in enumerate(results):
        log, plant = res["log"], res["plant"]
        t = log["t"]
        noisy = bool(plant.pulses_per_rev) or plant.noise_std > 0.0

        ax = axes[0][col]
        _style_axis(ax)
        if noisy:
            ax.step(t, log["measured"], where="post", color=MUTED, linewidth=0.8,
                    alpha=0.7, label="Medida por el encoder")
        ax.step(t, log["target"], where="post", color=INK, linewidth=1.2,
                linestyle=(0, (4, 3)), label="Target")
        ax.plot(t, log["speed"], color=C_SPEED, linewidth=2.0, label="Velocidad real")
        ax.set_title(f"Escenario {res['key']}: {res['short']}", loc="left",
                     fontsize=10, color=INK, fontweight="bold", pad=22)
        m = res["metrics"][-1]             # if there are several steps, the last one
        prefix = "" if len(res["metrics"]) == 1 else f"{m['y0']:.0f}→{m['target']:.0f} RPS: "
        ax.text(0.0, 1.03,
                f"{prefix}sobrepaso {m['overshoot_pct']:.1f} %  ·  subida "
                f"{_fmt_time(m['rise_time'])}  ·  establec. {_fmt_time(m['settling_time'])}",
                transform=ax.transAxes, fontsize=8.5, color=INK_2)

        ax = axes[1][col]
        _style_axis(ax)
        ax.axhline(MAX_PWM, color=INK_2, linewidth=1.0, linestyle=(0, (2, 2)))
        ax.axhline(-MAX_PWM, color=INK_2, linewidth=1.0, linestyle=(0, (2, 2)))
        ax.step(t, log["p"], where="post", color=C_P, linewidth=1.4, label="Término P")
        ax.step(t, log["i"], where="post", color=C_I, linewidth=1.4, label="Término I")
        ax.step(t, log["d"], where="post", color=C_D, linewidth=1.4, label="Término D")
        ax.step(t, log["pwm"], where="post", color=INK, linewidth=2.0, label="PWM aplicado")
        ax.set_xlabel("Tiempo (s)", fontsize=9.5, color=INK_2)
        if col == 0:
            ax.text(0.99, MAX_PWM, "saturación +255 ", ha="right", va="bottom",
                    transform=ax.get_yaxis_transform(), fontsize=8.5, color=INK_2)
            ax.text(0.99, -MAX_PWM, "saturación −255 ", ha="right", va="bottom",
                    transform=ax.get_yaxis_transform(), fontsize=8.5, color=INK_2)

    axes[0][0].set_ylabel("(a) Velocidad (RPS)", fontsize=9.5, color=INK_2)
    axes[1][0].set_ylabel("(b) PWM y términos del PID", fontsize=9.5, color=INK_2)
    axes[1][0].set_ylim(-MAX_PWM * 1.15, MAX_PWM * 1.15)
    for row, ref in ((0, 1 if n > 1 else 0), (1, 0)):
        legend = axes[row][ref].legend(loc="lower right" if row == 0 else "center right",
                                       fontsize=8.5, frameon=True, facecolor=SURFACE,
                                       edgecolor=GRID, framealpha=0.95)
        for text in legend.get_texts():
            text.set_color(INK_2)

    pid = results[0]["pid"]
    fig.suptitle(f"PID de velocidad VSS: respuesta simulada  (Kp = {pid.kp:g}, "
                 f"Ki = {pid.ki:g}, Kd = {pid.kd:g}, Ts = {SAMPLE_TIME_MS} ms)",
                 x=0.012, ha="left", fontsize=13, color=INK, fontweight="bold")
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(path, dpi=150, facecolor=SURFACE)
    plt.close(fig)


# Scenarios (they all come together here)
REALISTIC_PLANT = dict(
    deadzone_pwm=30.0,      # ASSUMED: with |PWM| < 30 the motor doesn't even notice (measure it; the worm gear may need more)
    friction_pwm=10.0,      # ASSUMED: Coulomb friction, in PWM units
    noise_std=0.02,         # ASSUMED: measurement noise, in RPS
    pulses_per_rev=WHEEL_PULSES_PER_REV,   # 7 * 42 * ENCODER_EDGES (from the datasheet)
    seed=7,
)
RESET_THRESHOLD_RPS = 0.1   # scenario 4's error_threshold

TARGET_RPS = 6.0            # test speed (motor maximum: ~8.8 RPS at 6 V)
TARGET_2_RPS = 3.0          # scenario 3's second target

SCENARIOS = [
    dict(key="1", title="planta ideal",
         plant={}, pid={}, schedule=[(0.0, TARGET_RPS)], duration=3.0),
    dict(key="2", title="zona muerta, fricción, ruido y cuantización",
         short="zona muerta + ruido + cuantización", plant=REALISTIC_PLANT, pid={},
         schedule=[(0.0, TARGET_RPS)], duration=3.0),
    dict(key="3", title=f"cambio de target {TARGET_RPS} a {TARGET_2_RPS} RPS",
         plant=REALISTIC_PLANT, pid={},
         schedule=[(0.0, TARGET_RPS), (2.0, TARGET_2_RPS)], duration=4.0),
    # Extra: the same plant as scenario 2 but with the firmware flag on.
    dict(key="4", title="como el 2, con reset_within_threshold",
         short="el 2 con reset_within_threshold", plant=REALISTIC_PLANT,
         pid=dict(error_threshold=RESET_THRESHOLD_RPS, reset_within_threshold=True),
         schedule=[(0.0, TARGET_RPS)], duration=3.0),
]


def run_scenario(cfg, gains):
    kp, ki, kd = gains
    plant = MotorPlant(**cfg["plant"])
    pid = PIDController(kp, ki, kd, max_output=MAX_PWM, **cfg["pid"])

    print("\n" + "=" * 78)
    print(f"ESCENARIO {cfg['key']}: {cfg['title']}")
    print("=" * 78)
    if plant.pulses_per_rev:
        print(f"  Encoder: {plant.pulses_per_rev} pulsos/vuelta -> "
              f"{plant.encoder_resolution():.3f} RPS por pulso en {SAMPLE_TIME_MS} ms")
    if pid.reset_within_threshold:
        print(f"  reset_within_threshold = True, error_threshold = {pid.error_threshold} RPS")
    for _, target in cfg["schedule"]:
        validate_target(target, plant, pid.max_output)
    print()

    log = simulate(pid, plant, cfg["schedule"], cfg["duration"])
    print_table(log)

    starts = [s for s, _ in cfg["schedule"]] + [cfg["duration"]]
    metrics = [step_metrics(log, starts[i], starts[i + 1], cfg["schedule"][i][1])
               for i in range(len(cfg["schedule"]))]
    print()
    for m in metrics:
        print_metrics(m)
    if log["pwm"][0] != log["p"][0]:
        print(f"  Nota: en el primer ciclo P = {log['p'][0]:.1f} pero el PWM aplicado fue "
              f"{log['pwm'][0]:.1f} (clamp de first_run en pid.cpp).")
    if pid.reset_within_threshold:
        print(f"  reset() se ejecutó {pid.reset_count} veces en {cfg['duration']:.1f} s.")
    return dict(key=cfg["key"], title=cfg["title"], short=cfg.get("short", cfg["title"]),
                log=log, metrics=metrics, plant=plant, pid=pid)


def print_conclusion(results):
    """The conclusion comes from the metrics that came out, it isn't fixed text."""
    print("\n" + "=" * 78)
    print("CONCLUSIÓN")
    print("=" * 78)
    by_key = {r["key"]: r for r in results}
    for res in results:
        for m in res["metrics"]:
            tag = f"Escenario {res['key']} ({m['y0']:.1f} -> {m['target']:.1f} RPS)"
            if m["converged"]:
                print(f"- {tag}: CONVERGE. Entra a ±2 % en {m['settling_time']:.2f} s, "
                      f"sobrepaso {m['overshoot_pct']:.1f} %, error estable "
                      f"{abs(m['ss_error']):.3f} RPS "
                      f"({abs(m['ss_error']) / abs(m['target']) * 100:.2f} % del target).")
            else:
                print(f"- {tag}: NO CONVERGE a ±2 % en la ventana simulada. Error medio "
                      f"final {m['ss_error']:+.3f} RPS, rizado {m['ripple_pp']:.3f} RPS "
                      f"pico a pico.")

    m1 = by_key["1"]["metrics"][0]
    ok = (m1["settling_time"] is not None and m1["settling_time"] < REQ_SETTLING_S
          and m1["overshoot_pct"] <= REQ_OVERSHOOT_PCT)
    print(f"\nRequisito del escenario 1 (±2 % en < {REQ_SETTLING_S:.0f} s y sobrepaso "
          f"<= {REQ_OVERSHOOT_PCT:.0f} %): {'SE CUMPLE' if ok else 'NO SE CUMPLE'} "
          f"({_fmt_time(m1['settling_time'])}, {m1['overshoot_pct']:.1f} %).")

    if "2" in by_key and "4" in by_key:
        m2, m4 = by_key["2"]["metrics"][0], by_key["4"]["metrics"][0]
        resets = by_key["4"]["pid"].reset_count
        if not m4["converged"] and m2["converged"]:
            print(f"\nreset_within_threshold: con la bandera activa el lazo de velocidad NO "
                  f"converge ({resets} resets, rizado {m4['ripple_pp']:.2f} RPS frente a "
                  f"{m2['ripple_pp']:.3f} RPS sin ella). Cada reset pone el PWM en 0 y borra "
                  f"el integral, que es justo lo que sostiene la velocidad.")
        elif m4["ripple_pp"] > 2.0 * m2["ripple_pp"]:
            print(f"\nreset_within_threshold: converge, pero el rizado sube de "
                  f"{m2['ripple_pp']:.3f} a {m4['ripple_pp']:.3f} RPS ({resets} resets).")
        else:
            print(f"\nreset_within_threshold: sin degradación medible ({resets} resets, "
                  f"rizado {m4['ripple_pp']:.3f} RPS frente a {m2['ripple_pp']:.3f} RPS).")

    required = [m for r in results if r["key"] in ("1", "2", "3") for m in r["metrics"]]
    passed = sum(m["converged"] for m in required)
    worst = max(abs(m["ss_error"]) for m in required)
    pid = results[0]["pid"]
    if passed == len(required):
        print(f"\nResultado: con Kp = {pid.kp:g}, Ki = {pid.ki:g}, Kd = {pid.kd:g} el PID "
              f"converge en los {len(required)} escalones de los escenarios 1 a 3, con "
              f"error en estado estable < {worst + 0.0005:.3f} RPS.")
    else:
        print(f"\nResultado: con Kp = {pid.kp:g}, Ki = {pid.ki:g}, Kd = {pid.kd:g} el PID "
              f"converge solo en {passed} de {len(required)} escalones de los escenarios "
              f"1 a 3. Hay que revisar la sintonía antes de pasarla al robot.")


def main():
    gains = tune_pi_pole_cancellation(PLANT_GAIN, PLANT_TAU, DESIRED_TAU_CL)
    kp, ki, kd = gains
    print("=== MVP: SIMULACIÓN DEL PID DE VELOCIDAD (VSS) ===")
    print(f"Motor: {MOTOR_NO_LOAD_RPM:g} RPM sin carga a {MOTOR_RATED_V:g} V, reducción 1:{GEAR_RATIO}, "
          f"encoder {ENCODER_PPR_MOTOR} PPR, alimentado a {SUPPLY_V:g} V.")
    print(f"  Paso 1  K   = ({MOTOR_NO_LOAD_RPM:g}/60) * ({SUPPLY_V:g}/{MOTOR_RATED_V:g}) / {MAX_PWM:.0f}"
          f" = {MAX_WHEEL_RPS:.2f} / {MAX_PWM:.0f} = {PLANT_GAIN:.4f} RPS/PWM")
    print(f"  Paso 2  tau = {PLANT_TAU} s (supuesto)")
    print(f"  Paso 3  encoder en la rueda = {ENCODER_PPR_MOTOR} x {GEAR_RATIO} x {ENCODER_EDGES}"
          f" = {WHEEL_PULSES_PER_REV} pulsos/vuelta")
    print(f"  Paso 4  Kp  = tau/(K*tau_cl) = {PLANT_TAU}/({PLANT_GAIN:.4f}*{DESIRED_TAU_CL}) = {kp:.2f}")
    print(f"          Ki  = Kp/tau = {kp:.2f}/{PLANT_TAU} = {ki:.2f}")
    print(f"          Kd  = {kd:g}")
    kick = kp * TARGET_RPS
    print(f"  Golpe inicial Kp*target = {kp:.1f}*{TARGET_RPS:g} = {kick:.0f} "
          f"({'cabe en' if kick <= MAX_PWM else 'SATURA'} {MAX_PWM:.0f})")
    print(f"Predicción del modelo: subida ~{2.2 * DESIRED_TAU_CL:.2f} s, "
          f"establecimiento ~{3.9 * DESIRED_TAU_CL:.2f} s, sin sobrepaso.")
    print("\nValidación de los targets:")
    validate_target(TARGET_RPS, MotorPlant(), MAX_PWM)
    validate_target(10.0, MotorPlant(), MAX_PWM)

    results = [run_scenario(cfg, gains) for cfg in SCENARIOS]

    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "respuesta_pid.png")
    plot_results(results, path)
    print_conclusion(results)
    print(f"\nGráfica guardada en: {path}")


if __name__ == "__main__":
    main()