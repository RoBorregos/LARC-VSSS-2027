"""Generates example CSVs with YOUR simulator and analyzes them, no board needed.

I use it to check that the analysis works before we have the motor.
The CSVs come out in the same format as the test firmware, and I save them in
tools/ejemplos/ (not in datos/, so they don't get mixed with real measurements).

The example's "real motor" is your MotorPlant with the dead zone and the
friction from REALISTIC_PLANT, fed 7.4 V (the PCB battery) instead of 6 V,
plus a 15 ms delay. On top of that I imitate how the firmware measures:
x1 encoder read every 10 ms, an exponential filter of 0.3 and control every
25 ms. That way the analysis has to deal with the same things as on the robot.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

TOOLS_FOLDER = Path(__file__).resolve().parent
sys.path.insert(0, str(TOOLS_FOLDER))

# I import it by its plain name: the line above already put tools/ on sys.path.
# The old package path (control_vsss2.test_pid_motor...) only existed in the old repo.
import analisis  # noqa: E402

sim = analisis.sim

FOLDER = TOOLS_FOLDER / "ejemplos"
MODEL = FOLDER / "modelo_ejemplo.json"

# The example's motor (what in real life we don't know and want to measure).
# With 7.4 V instead of 6 V the motor gives more RPS per unit of PWM.
VOLTAGE = 7.4
PLANT = dict(gain=sim.PLANT_GAIN * VOLTAGE / sim.MOTOR_RATED_V, tau=sim.PLANT_TAU,
              deadzone_pwm=sim.REALISTIC_PLANT["deadzone_pwm"],
              friction_pwm=sim.REALISTIC_PLANT["friction_pwm"])
DELAY_S = 0.015

# The same values the firmware's config.h has.
PPR = 294.0
ALPHA = 0.3
PWM_MAX = 180
BEFORE_MS, AFTER_MS = 300, 500
STEP_MS = 5   # the physics advances 5 ms at a time (10 and 25 are multiples)


class SimulatedFirmware:
    """Imitates the test firmware's loop() with your MotorPlant as the motor."""

    def __init__(self):
        self.plant = sim.MotorPlant(**PLANT)
        self.queue = [0] * round(DELAY_S * 1000 / STEP_MS)   # the motor's delay
        self.pwm = 0
        self.direction = 1
        self.rps = 0.0              # what the PID sees (filtered)
        self.distance = 0.0        # turns traveled, unsigned (one channel, x1)
        self.previous_count = 0
        self.cycle_pulses = 0
        self.total_pulses = 0
        self.lines = []

    def apply(self, pwm):
        """Motor::set_pwm(): limit, sign for the encoder and PWM to the motor."""
        self.direction = 1 if pwm >= 0 else -1
        self.pwm = max(-PWM_MAX, min(PWM_MAX, int(pwm)))

    def _encoder(self, dt):
        """Encoder::update(): whole pulses in the window + filter."""
        count = math.floor(self.distance * PPR)
        pulses = count - self.previous_count
        self.previous_count = count
        raw = pulses / (PPR * dt) * self.direction
        self.rps = ALPHA * raw + (1 - ALPHA) * self.rps
        self.cycle_pulses += pulses
        self.total_pulses += pulses

    def run(self, mode, control, config, max_ms=60000):
        """control(t_ms) returns (target, p, i, d), or None when the test ends."""
        self.lines += [config, "# EJEMPLO generado con el simulador, NO es una medición real",
                        f"# INICIO modo={mode}",
                        "tiempo_ms,modo,target_rps,pulsos,rps_medida,pwm,p,i,d"]
        for step in range(max_ms // STEP_MS):
            t = step * STEP_MS
            if t > 0 and t % 10 == 0:
                self._encoder(0.010)
            if t % 25 == 0:
                row = control(t)
                if row is None:
                    break
                target, p, i, d = row
                self.lines.append(f"{t},{mode},{target:.3f},{self.cycle_pulses},{self.rps:.4f},"
                                   f"{self.pwm},{p:.2f},{i:.2f},{d:.2f}")
                self.cycle_pulses = 0
            self.queue.append(self.pwm)
            u = self.queue.pop(0)
            before = self.plant.position
            self.plant.step(u, STEP_MS / 1000.0)
            self.distance += abs(self.plant.position - before)
        self.apply(0)

    def finish(self, mode, resets=0):
        self.lines.append(f"# FIN modo={mode} motivo=fin pulsos_totales={self.total_pulses} "
                           f"resets_pid={resets}")


def config_line(kp=28.9, ki=115.5, kd=0.0, max_output=PWM_MAX, reset=0, threshold=0.0,
                 fix_clamp=0, fix_reset=0):
    return (f"# CONFIG rueda=A ppr={PPR:.1f} alpha={ALPHA:.3f} pwm_max={PWM_MAX} kp={kp:.4f} "
            f"ki={ki:.4f} kd={kd:.4f} max_output={max_output:.1f} min_output=0.0 "
            f"error_threshold={threshold:.4f} reset_within_threshold={reset} one_direction_only=1 "
            f"fix_clamp={fix_clamp} fix_reset={fix_reset} periodo_ms=25 periodo_encoder_ms=10 "
            f"watchdog_ms=2000 pwm_trabado=100 voltaje=7.4")


def example_step(pwm=150, ms=3000):
    fw = SimulatedFirmware()

    def control(t):
        if t < BEFORE_MS:
            fw.apply(0)
        elif t < BEFORE_MS + ms:
            fw.apply(pwm)
        elif t < BEFORE_MS + ms + AFTER_MS:
            fw.apply(0)
        else:
            return None
        return 0.0, 0.0, 0.0, 0.0

    fw.run("escalon", control, config_line())
    fw.finish("escalon")
    return fw.lines


def example_dead_zone(step=2, step_ms=200):
    """The same state machine as the firmware's tickDeadZone()."""
    fw = SimulatedFirmware()
    z = dict(pwm=step, fase=0, t_cambio=0, pulsos=0)

    def control(t):
        in_step = t - z["t_cambio"]
        if z["fase"] != 2 or in_step >= step_ms // 2:   # on the way down, only the 2nd half
            z["pulsos"] += fw.cycle_pulses
        if z["fase"] == 1:
            if in_step >= 500:
                z.update(fase=2, t_cambio=t, pulsos=0)
            fw.apply(z["pwm"])
            return 0.0, 0.0, 0.0, 0.0
        if in_step < step_ms:
            fw.apply(z["pwm"])
            return 0.0, 0.0, 0.0, 0.0
        spins = z["pulsos"] >= 3
        if z["fase"] == 0:
            if spins:
                fw.lines.append(f"# ZONA arranque_pwm={z['pwm']}")
                z["fase"] = 1
            else:
                z["pwm"] += step
        else:
            if not spins:
                fw.lines.append(f"# ZONA paro_pwm={z['pwm']} ultimo_girando={z['pwm'] + step}")
                return None
            z["pwm"] -= step
        z.update(t_cambio=t, pulsos=0)
        fw.apply(z["pwm"])
        return 0.0, 0.0, 0.0, 0.0

    fw.run("zona", control, config_line())
    fw.finish("zona")
    return fw.lines


def example_pid(kp=28.9, ki=115.5, kd=0.0, t1=6.0, t2=3.0, ms1=3000, ms2=3000):
    """Closed loop with your PIDController as is (with bug 1 not fixed)."""
    fw = SimulatedFirmware()
    pid = sim.PIDController(kp, ki, kd, max_output=PWM_MAX, one_direction_only=True)
    resets = [0]

    def control(t):
        end1 = BEFORE_MS + ms1
        end2 = end1 + ms2
        if t < BEFORE_MS:
            target = 0.0
        elif t < end1:
            target = t1
        elif t < end2:
            target = t2
        elif t < end2 + AFTER_MS:
            target = 0.0
        else:
            return None
        # Motor::move()
        if abs(target) <= 0.01:
            fw.apply(0)
            pid.reset()
            return target, 0.0, 0.0, 0.0
        pid.accept_type = target > 0
        output = pid.update(target, fw.rps, t)
        if pid.was_reset:
            resets[0] += 1
            fw.apply(0)
            return target, 0.0, 0.0, 0.0
        fw.apply(math.trunc(max(-32000, min(32000, output))))
        return target, pid.p_term, pid.i_term, pid.d_term

    fw.run("pid", control, config_line(kp, ki, kd))
    fw.finish("pid", resets[0])
    return fw.lines


def main(show=False):
    FOLDER.mkdir(parents=True, exist_ok=True)
    if MODEL.exists():
        MODEL.unlink()   # I start from zero

    files = {
        "escalon": example_step(),
        "zona": example_dead_zone(),
        "pid": example_pid(),
    }
    paths = {}
    for name, lines in files.items():
        path = FOLDER / f"ejemplo_{name}.csv"
        path.write_text("\n".join(lines) + "\n", encoding="utf-8")
        paths[name] = path
        print(f"Generado: {path}")

    print("\n" + "=" * 78)
    print("Valores VERDADEROS del motor del ejemplo (para comparar con lo que mide el análisis):")
    k_secant = PLANT["gain"] * (150 - PLANT["friction_pwm"]) / 150
    print(f"  K = {PLANT['gain']:.4f} RPS/PWM (a {VOLTAGE:g} V), pero con fricción de "
          f"{PLANT['friction_pwm']:.0f} PWM, a PWM 150 el K promedio es {k_secant:.4f}")
    print(f"  τ = {PLANT['tau']:.3f} s, retardo = {DELAY_S * 1000:.0f} ms "
          f"(+ el filtro del encoder, que agrega retardo y suaviza)")
    print(f"  zona muerta = {PLANT['deadzone_pwm']:.0f} PWM")
    print("=" * 78)

    for name in ("escalon", "zona", "pid"):
        print()
        analisis.analyze_file(paths[name], show=show, model_path=MODEL)


if __name__ == "__main__":
    main(show="--mostrar" in sys.argv)
