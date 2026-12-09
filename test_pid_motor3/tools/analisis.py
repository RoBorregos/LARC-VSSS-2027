"""Analysis of the motor tests (the CSVs the test firmware sends).

What it does:
  * Open-loop step: I fit a first-order-plus-dead-time model
        y(t) = y0 + K·ΔPWM·(1 - e^(-(t-θ)/τ))   for t >= θ
    and with K, τ and θ I compute Kp and Ki with your formula
    (tune_pi_pole_cancellation) and with SIMC, and I say which one saturates the PWM.
  * Closed loop (PID): overshoot, rise time, settling time (2 %), steady-state
    error, IAE and total variation of the PWM. I plot the real response next to
    what your simulator predicts with the measured K and τ.
  * Dead zone and turns: I read the results the firmware prints.

I reuse your simulator (control_simulation/simulador_motor_pid.py) instead of
copying it: the metrics (step_metrics), the PID (PIDController), the plant
(MotorPlant) and the tuning (tune_pi_pole_cancellation) are literally the same functions.
"""

from __future__ import annotations

import importlib.util
import json
import math
from datetime import datetime
from pathlib import Path

import matplotlib
import numpy as np
from scipy.optimize import curve_fit

# Your simulator puts matplotlib in "Agg" mode (PNG only) when it's imported.
# I keep the backend from before so I can still open windows when asked to.
_ORIGINAL_BACKEND = matplotlib.get_backend()

TOOLS_FOLDER = Path(__file__).resolve().parent
PROJECT_FOLDER = TOOLS_FOLDER.parent
DATA_FOLDER = PROJECT_FOLDER / "datos"
LATEST_MODEL = DATA_FOLDER / "modelo_ultimo.json"

# What your simulator can be called, relative to each folder I check.
# I put the LARC-VSSS-2027 location first: that's where the simulator lives now.
# The other names stay so the tool still works if you run it from the old repo.
SIMULATOR_NAMES = [
    Path("control_simulation") / "simulador_motor_pid.py",
    Path("control_sim") / "pid_vss_mvp.py",
    Path("control_vsss2") / "simultator_motor.py",
    Path("pid_vss_mvp.py"),
    Path("simultator_motor.py"),
]


def simulator_paths():
    """Looks for the simulator going up one folder at a time from test_pid_motor/.
    That way it still works if you move test_pid_motor/ somewhere else in the repo."""
    for base in PROJECT_FOLDER.parents:
        for name in SIMULATOR_NAMES:
            yield base / name
        if (base / ".git").exists():   # I reached the root of the repo
            break


def load_simulator():
    """Imports your simulator from its file, without copying it."""
    checked = []
    for path in simulator_paths():
        checked.append(path)
        if path.exists():
            spec = importlib.util.spec_from_file_location("simulador_vss", path)
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            module.PATH = path
            return module
    listing = "\n  ".join(str(r) for r in checked)
    raise FileNotFoundError(f"No encontré el simulador. Lo busqué en:\n  {listing}")


sim = load_simulator()
import matplotlib.pyplot as plt  # noqa: E402  (after the simulator, on purpose)

TS = sim.SAMPLE_TIME_MS / 1000.0   # 25 ms, the firmware's default control period

# Colors: the same ones your simulator uses.
INK, INK_2, MUTED = sim.INK, sim.INK_2, sim.MUTED
GRID, SURFACE = sim.GRID, sim.SURFACE
C_REAL = sim.C_SPEED      # blue: what the robot measured
C_SIM = sim.C_P           # orange: what the simulator / the model predicts
C_P_TERM = sim.C_I        # aqua: P term
C_I_TERM = sim.C_D        # yellow: I term


# ============================================================================
# Reading the CSV
# ============================================================================

def _value(text):
    """'1.5' → 1.5, '1' → 1.0, 'A' → 'A'."""
    try:
        return float(text)
    except ValueError:
        return text


def parse_pairs(line):
    """'# CONFIG kp=28.9 ki=115.5' → {'kp': 28.9, 'ki': 115.5}"""
    pairs = {}
    for token in line.lstrip("#").split():
        if "=" in token:
            key, value = token.split("=", 1)
            pairs[key] = _value(value)
    return pairs


class Test:
    """What's in a CSV: the configuration, the data and the '#' messages."""

    def __init__(self, path):
        self.path = Path(path)
        self.config = {}
        self.messages = []
        header = None
        rows = []
        for line in self.path.read_text(encoding="utf-8", errors="replace").splitlines():
            line = line.strip()
            if not line:
                continue
            if line.startswith("#"):
                self.messages.append(line)
                if line.startswith("# CONFIG"):
                    self.config = parse_pairs(line)
                continue
            if line.startswith("tiempo_ms"):
                header = line.split(",")
                continue
            parts = line.split(",")
            if header and len(parts) == len(header):
                rows.append(parts)
        if not header or not rows:
            raise ValueError(f"{self.path.name}: no tiene datos CSV")

        columns = list(zip(*rows))
        self.data = {}
        for name, values in zip(header, columns):
            if name == "modo":
                self.data[name] = np.array(values)
            else:
                self.data[name] = np.array([float(v) for v in values])
        self.t = self.data["tiempo_ms"] / 1000.0
        self.mode = str(self.data["modo"][0])

    def message(self, prefix):
        """key=value pairs of the first message that starts with `prefix`, or None."""
        for m in self.messages:
            if m.startswith(prefix):
                return parse_pairs(m)
        return None

    def cfg(self, key, default=0.0):
        return self.config.get(key, default)

    @property
    def simulated(self):
        """True if the CSV came from the simulated board (pio run -e sim, --sim)."""
        return (self.message("# AJUSTES") or {}).get("placa") == "simulada"

    @property
    def real(self):
        """How I label the measured data: 'Real', or 'Firmware sim' for --sim runs,
        so a simulated run can never pass for a real one in a table or a plot."""
        return "Firmware sim" if self.simulated else "Real"

    @property
    def ts(self):
        """Control period of THIS test in seconds ('periodo 10' → 0.010).
        Old CSVs don't have periodo_ms: those ran at 25 ms."""
        return float(self.cfg("periodo_ms", TS * 1000.0)) / 1000.0


# ============================================================================
# Saved model (K, τ, θ and dead zone)
# ============================================================================

def read_model(path=None):
    path = Path(path) if path else LATEST_MODEL
    if path.exists():
        return json.loads(path.read_text(encoding="utf-8")), path
    return None, path


def save_model(changes, path=None):
    model, path = read_model(path)
    model = model or {}
    model.update(changes)
    model["actualizado"] = datetime.now().isoformat(timespec="seconds")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(model, indent=2, ensure_ascii=False), encoding="utf-8")
    return path


# ============================================================================
# Simulating with your simulator (with optional delay)
# ============================================================================

def predict(K, tau, theta, gains, schedule, duration_s, cfg_pid, pwm_max,
             dead_zone=0.0, ts=TS):
    """Runs your PIDController against your MotorPlant with the measured K and τ.

    It's the same loop as sim.simulate(), with three extras so it looks more
    like the robot:
      * Delay θ: the PWM reaches the motor θ seconds later. With θ = 0 it gives
        exactly the same as sim.simulate().
      * Target ~0 → PWM 0 and reset(), like Motor::move().
      * The PWM is truncated to an integer and limited to ±pwm_max, like Motor::set_pwm().
    """
    kp, ki, kd = gains
    plant = sim.MotorPlant(gain=K, tau=tau, deadzone_pwm=dead_zone)
    pid = sim.PIDController(kp, ki, kd, **cfg_pid)

    delay_cycles, fraction = divmod(max(theta, 0.0), ts)
    delay_cycles = int(delay_cycles)
    history = [0.0] * (delay_cycles + 2)   # PWM of the previous cycles

    n = int(round(duration_s / ts))
    keys = ("t", "target", "speed", "pwm", "p", "i", "d")
    log = {c: np.zeros(n) for c in keys}
    for k in range(n):
        now_ms = k * ts * 1000.0
        t = now_ms / 1000.0
        target = sim.target_at(schedule, t)
        meas = plant.read_encoder()
        if abs(target) <= 0.01:
            pid.reset()
            pid.p_term = pid.i_term = pid.d_term = 0.0
            output = 0.0
        else:
            pid.accept_type = target > 0
            output = pid.update(target, meas, now_ms)
        pwm = max(-pwm_max, min(pwm_max, math.trunc(output)))
        for key, value in zip(keys, (t, target, plant.speed, pwm,
                                         pid.p_term, pid.i_term, pid.d_term)):
            log[key][k] = value

        # During this period the motor gets the PWM from θ seconds ago.
        history.append(pwm)
        old_pwm = history[-(delay_cycles + 2)]
        new_pwm = history[-(delay_cycles + 1)]
        if fraction > 1e-9:
            plant.step(old_pwm, fraction)
        if ts - fraction > 1e-9:
            plant.step(new_pwm, ts - fraction)
    return log


def pid_config_of(test):
    """Turns the CSV's # CONFIG into the arguments of sim.PIDController."""
    reset = bool(test.cfg("reset_within_threshold")) and not bool(test.cfg("fix_reset"))
    return dict(
        max_output=test.cfg("max_output"),
        min_output=test.cfg("min_output"),
        error_threshold=test.cfg("error_threshold"),
        one_direction_only=bool(test.cfg("one_direction_only", 1)),
        # fix_reset = don't call reset(); that's the same as turning the flag off.
        reset_within_threshold=reset,
        fix_first_run_clamp=bool(test.cfg("fix_clamp")),
    )


# ============================================================================
# Plots
# ============================================================================

def _style(ax):
    sim._style_axis(ax)


def _legend(ax, loc="best"):
    legend = ax.legend(loc=loc, fontsize=8.5, frameon=True, facecolor=SURFACE,
                        edgecolor=GRID, framealpha=0.95)
    for text in legend.get_texts():
        text.set_color(INK_2)


def sim_mark(test):
    """Tag for titles, so a simulated run is obvious even in a lone PNG."""
    return "  [PLACA SIMULADA]" if test.simulated else ""


def _title(fig, title, subtitle):
    # Positions in inches from the top, so they don't overlap no matter
    # how tall the figure is.
    height = fig.get_figheight()
    fig.text(0.012, 1 - 0.15 / height, title, ha="left", va="top",
             fontsize=13, color=INK, fontweight="bold")
    fig.text(0.012, 1 - 0.45 / height, subtitle, ha="left", va="top", fontsize=9.5, color=INK_2)


def _finish_figure(fig, png_path, show):
    fig.tight_layout(rect=(0, 0, 1, 1 - 0.75 / fig.get_figheight()))
    fig.savefig(png_path, dpi=150, facecolor=SURFACE)
    print(f"\nGráfica guardada en: {png_path}")
    if show:
        plt.switch_backend(_ORIGINAL_BACKEND)
        img = plt.imread(png_path)
        plt.figure(figsize=(img.shape[1] / 150, img.shape[0] / 150), facecolor=SURFACE)
        plt.imshow(img)
        plt.axis("off")
        plt.tight_layout(pad=0)
        plt.show()
    plt.close("all")


# ============================================================================
# 1) Open-loop step → K, τ, θ
# ============================================================================

def fopdt_model(t, y0, du, K, tau, theta):
    """First order with dead time. Nothing happens before θ."""
    return y0 + K * du * (1.0 - np.exp(-np.maximum(t - theta, 0.0) / tau))


def fit_step(test):
    """Fits K, τ and θ to the stretch where the PWM is on."""
    pwm = test.data["pwm"]
    y = test.data["rps_medida"]
    on_idx = np.nonzero(pwm != 0)[0]
    if on_idx.size < 10:
        raise ValueError("Casi no hay datos con el PWM prendido; ¿se cortó la prueba?")
    i0, i1 = on_idx[0], on_idx[-1]
    du = float(pwm[i0])
    t_step = test.t[i0]
    y0 = float(y[:i0].mean()) if i0 > 0 else 0.0

    tt = test.t[i0:i1 + 1] - t_step
    yy = y[i0:i1 + 1]

    # Starting values "by eye" so the fit starts close.
    queue = max(5, len(yy) // 5)
    y_final = float(yy[-queue:].mean())
    K0 = (y_final - y0) / du
    progress = (yy - y0) / (y_final - y0) if y_final != y0 else np.zeros_like(yy)
    theta0 = float(tt[np.argmax(progress > 0.05)]) if np.any(progress > 0.05) else 0.0
    t63 = float(tt[np.argmax(progress > 0.632)]) if np.any(progress > 0.632) else 0.25
    tau0 = max(t63 - theta0, 0.02)

    def f(t, K, tau, theta):
        return fopdt_model(t, y0, du, K, tau, theta)

    (K, tau, theta), _ = curve_fit(
        f, tt, yy, p0=[K0, tau0, min(theta0, 0.2)],
        bounds=([1e-6, 0.005, 0.0], [1.0, 5.0, 0.5]), maxfev=20000)
    residuals = yy - f(tt, K, tau, theta)
    r2 = 1.0 - np.sum(residuals ** 2) / max(np.sum((yy - yy.mean()) ** 2), 1e-12)
    return dict(K=float(K), tau=float(tau), theta=float(theta), y0=y0, du=du,
                y_final=y_final, r2=float(r2), t_escalon=float(t_step),
                t_fin=float(test.t[i1]))


def tunings(K, tau, theta, tau_cl, pwm_max, target, dead_zone=0.0, ts=TS):
    """Kp and Ki with your formula and with SIMC. I simulate each one with your
    simulator to see whether it saturates the PWM.

    SIMC (Skogestad, 2003) for a PI with plant K·e^(-θs)/(τs+1):
        Kc = τ / (K·(τc + θ))      τI = min(τ, 4·(τc + θ))      Ki = Kc/τI
    Since the control is digital, I add Ts/2 to the delay (the PWM stays fixed
    for the whole cycle, and that behaves like half a cycle of delay).
    """
    theta_eff = theta + ts / 2.0
    rows = []

    kp, ki, _ = sim.tune_pi_pole_cancellation(K, tau, tau_cl)
    rows.append(("Polo-cero (tu fórmula)", f"τcl = {tau_cl:.3f} s", kp, ki))

    for name, tau_c in (("SIMC rápido", theta_eff), ("SIMC suave", tau_cl)):
        kc = tau / (K * (tau_c + theta_eff))
        ti = min(tau, 4.0 * (tau_c + theta_eff))
        rows.append((name, f"τc = {tau_c:.3f} s", kc, kc / ti))

    results = []
    # I fix bug 1 so I'm judging the gains, not the bug.
    cfg = dict(max_output=pwm_max, one_direction_only=True, fix_first_run_clamp=True)
    for name, parameter, kp, ki in rows:
        log = predict(K, tau, theta, (kp, ki, 0.0), [(0.0, target)], 3.0, cfg,
                       pwm_max, dead_zone, ts=ts)
        m = sim.step_metrics(log, 0.0, 3.0, target)
        peak_pwm = float(np.abs(log["pwm"]).max())
        results.append(dict(
            metodo=name, parametro=parameter, kp=kp, ki=ki,
            golpe=kp * target, pwm_pico=peak_pwm,
            satura=peak_pwm >= pwm_max - 0.5,
            t_est=m["settling_time"], sobrepaso=m["overshoot_pct"]))
    return results, theta_eff


def warn_if_unreachable(target, K, pwm_max, indent=""):
    """With the model, how much PWM does it take to hold that target?"""
    needed = abs(target) / K
    if needed > pwm_max:
        print(f"{indent}¡OJO! Para sostener {target:g} RPS hace falta PWM ≈ {needed:.0f} y el "
              f"tope es {pwm_max}. Ese target es inalcanzable: cualquier sintonía va a saturar. "
              f"Baja el target (--target / --t1) o sube --pwm-max.")
        return True
    return False


def analyze_step(test, show, tau_cl, model_path=None, target=6.0):
    a = fit_step(test)
    K, tau, theta = a["K"], a["tau"], a["theta"]
    pwm_max = int(test.cfg("pwm_max", 180))
    ppr = test.cfg("ppr", 294)

    print("\n=== ESCALÓN EN LAZO ABIERTO ===")
    print(f"PWM 0 → {a['du']:.0f}   (ppr = {ppr:g}, filtro alpha = {test.cfg('alpha', 0.3):g})")
    print(f"Velocidad inicial {a['y0']:.3f} RPS, final {a['y_final']:.3f} RPS")
    print("\nModelo de primer orden con retardo ajustado a rps_medida:")
    print(f"  K     = {K:.5f} RPS/PWM   (tu simulador supone {sim.PLANT_GAIN:.5f})")
    print(f"  τ     = {tau:.3f} s         (tu simulador supone {sim.PLANT_TAU:.3f})")
    print(f"  θ     = {theta * 1000:.1f} ms")
    print(f"  R²    = {a['r2']:.4f}   (1 = ajuste perfecto; menos de 0.95, revisa la gráfica)")
    print(f"  Velocidad máxima estimada con PWM 255: {K * 255:.2f} RPS")
    print("  Ojo: θ y τ incluyen el filtro del encoder (alpha) y el muestreo, porque")
    print("  ajustamos lo mismo que ve el PID. Si hay zona muerta, K es el promedio")
    print("  desde 0 hasta este PWM; repite con otro PWM para ver si cambia.")

    previous_model, _ = read_model(model_path)
    zone = float((previous_model or {}).get("zona_muerta_pwm", 0.0))
    # I tune for the control period the step ran with ("periodo 10" → Ts = 10 ms).
    rows, theta_eff = tunings(K, tau, theta, tau_cl, pwm_max, target, zone, ts=test.ts)

    print(f"\nSintonía para un escalón de 0 → {target:g} RPS, PWM máximo {pwm_max} "
          f"(Ts = {test.ts * 1000:.0f} ms, θ efectivo = θ + Ts/2 = {theta_eff * 1000:.1f} ms)"
          + (f", zona muerta {zone:.0f}" if zone else "") + ":")
    warn_if_unreachable(target, K, pwm_max, "  ")
    print(f"  {'Método':<24}{'Parámetro':<16}{'Kp':>8}{'Ki':>9}{'Kp·target':>11}"
          f"{'PWM pico':>10}  {'¿Satura?':<9}{'t_est 2%':>10}{'Sobrepaso':>11}")
    for r in rows:
        t_settle = "no llega" if r["t_est"] is None else f"{r['t_est']:.2f} s"
        print(f"  {r['metodo']:<24}{r['parametro']:<16}{r['kp']:>8.2f}{r['ki']:>9.2f}"
              f"{r['golpe']:>11.0f}{r['pwm_pico']:>10.0f}  {'SÍ' if r['satura'] else 'no':<9}"
              f"{t_settle:>10}{r['sobrepaso']:>10.1f}%")
    print("  (Simulado con tu PIDController y tu MotorPlant usando K, τ y θ medidos,"
          " con el error 1 corregido.)")
    print("  Si satura, el arranque va a ser igual de rápido con cualquier ganancia más"
          " alta: el motor ya está dando todo.")

    path = save_model(dict(K=K, tau=tau, theta=theta, pwm_escalon=a["du"],
                               r2=a["r2"], ppr=ppr, csv_escalon=str(test.path)),
                          model_path)
    print(f"\nModelo guardado en {path} (lo usa el análisis del PID).")

    # --- Plot ---
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9, 6.6), sharex=True, facecolor=SURFACE,
                                   gridspec_kw=dict(height_ratios=[3, 1.4]))
    t = test.t
    tt = np.linspace(0, a["t_fin"] - a["t_escalon"], 400)
    _style(ax1)
    ax1.plot(t, test.data["rps_medida"], color=C_REAL, linewidth=1.6,
             label="Medida (rps_medida)")
    ax1.plot(tt + a["t_escalon"], fopdt_model(tt, a["y0"], a["du"], K, tau, theta),
             color=C_SIM, linewidth=1.6, linestyle=(0, (5, 3)), label="Modelo ajustado")
    y63 = a["y0"] + 0.632 * K * a["du"]
    t63 = a["t_escalon"] + theta + tau
    ax1.axvline(a["t_escalon"] + theta, color=MUTED, linewidth=0.9, linestyle=(0, (2, 2)))
    ax1.axvline(t63, color=MUTED, linewidth=0.9, linestyle=(0, (2, 2)))
    ax1.plot([t63], [y63], marker="o", markersize=6, color=C_SIM,
             markeredgecolor=SURFACE, markeredgewidth=1.5)
    ax1.annotate(f"63 % en θ+τ = {(theta + tau) * 1000:.0f} ms", (t63, y63),
                 xytext=(10, -14), textcoords="offset points", fontsize=8.5, color=INK_2)
    ax1.set_ylabel("Velocidad (RPS)", fontsize=9.5, color=INK_2)
    _legend(ax1, "lower right")

    _style(ax2)
    ax2.step(t, test.data["pwm"], where="post", color=INK, linewidth=1.6)
    ax2.set_ylabel("PWM", fontsize=9.5, color=INK_2)
    ax2.set_xlabel("Tiempo (s)", fontsize=9.5, color=INK_2)
    _title(fig, f"Escalón en lazo abierto: PWM 0 → {a['du']:.0f}" + sim_mark(test),
            f"K = {K:.4f} RPS/PWM  ·  τ = {tau * 1000:.0f} ms  ·  θ = {theta * 1000:.0f} ms"
            f"  ·  R² = {a['r2']:.3f}")
    _finish_figure(fig, test.path.with_suffix(".png"), show)
    return a, rows


# ============================================================================
# 2) Closed-loop PID → metrics and comparison with the simulator
# ============================================================================

def segments(test):
    """Stretches with a constant, nonzero target: [(t_start, t_end, target)]."""
    r = test.data["target_rps"]
    t = test.t
    cuts = [0] + [k for k in range(1, len(r)) if r[k] != r[k - 1]] + [len(r)]
    output = []
    for a, b in zip(cuts[:-1], cuts[1:]):
        if abs(r[a]) > 0.01:
            t_end = t[b] if b < len(t) else t[-1] + test.ts
            output.append((float(t[a]), float(t_end), float(r[a])))
    return output


def metrics(log, t0, t1, target):
    """Your simulator's step_metrics + IAE and total variation of the PWM."""
    m = sim.step_metrics(log, t0, t1, target)
    mask = (log["t"] >= t0 - 1e-9) & (log["t"] < t1 - 1e-9)
    t = log["t"][mask]
    error = np.abs(target - log["speed"][mask])
    step = float(np.median(np.diff(log["t"]))) if len(log["t"]) > 1 else TS
    dt = np.diff(t, append=t[-1] + step)
    m["iae"] = float(np.sum(error * dt))
    # Total variation: how much the PWM moved overall (sum of the jumps).
    k = np.nonzero(mask)[0]
    since = max(k[0] - 1, 0)
    m["tv_pwm"] = float(np.sum(np.abs(np.diff(log["pwm"][since:k[-1] + 1]))))
    return m


def _fmt(value, unit="s", decimals=3):
    return "no llega" if value is None else f"{value:.{decimals}f} {unit}"


def analyze_pid(test, show, model_path=None, dead_zone=None):
    print("\n=== PID EN LAZO CERRADO ===")
    c = test.config
    print(f"Kp = {c.get('kp')}, Ki = {c.get('ki')}, Kd = {c.get('kd')}, "
          f"max_output = {c.get('max_output')}, pwm_max = {c.get('pwm_max')}")
    print(f"reset_within_threshold = {int(c.get('reset_within_threshold', 0))} "
          f"(umbral {c.get('error_threshold', 0)} RPS), fix_clamp = {int(c.get('fix_clamp', 0))}, "
          f"fix_reset = {int(c.get('fix_reset', 0))}")
    end = test.message("# FIN")
    if end:
        print(f"La prueba terminó por: {end.get('motivo')}   (resets del PID: "
              f"{end.get('resets_pid', 0):.0f})")
        if end.get("motivo") != "fin":
            print("  ¡OJO! No terminó normal; las métricas pueden no servir.")

    real = {"t": test.t, "speed": test.data["rps_medida"], "pwm": test.data["pwm"]}
    pieces = segments(test)
    if not pieces:
        raise ValueError("No hay ningún tramo con target distinto de 0.")

    # --- Simulator prediction with the measured K, τ, θ ---
    model, path = read_model(model_path)
    if model:
        K, tau, theta = model["K"], model["tau"], model["theta"]
        origin = f"medidos ({path.name})"
    else:
        K, tau, theta = sim.PLANT_GAIN, sim.PLANT_TAU, 0.0
        origin = "los SUPUESTOS del simulador (todavía no hay escalón medido)"
    if dead_zone is None:
        dead_zone = float((model or {}).get("zona_muerta_pwm", 0.0))
    pwm_max = int(test.cfg("pwm_max", 180))
    schedule = [(0.0, 0.0)]
    r = test.data["target_rps"]
    for k in range(1, len(r)):
        if r[k] != r[k - 1]:
            schedule.append((float(test.t[k]), float(r[k])))
    gains = (test.cfg("kp"), test.cfg("ki"), test.cfg("kd"))
    pred = predict(K, tau, theta, gains, schedule, float(test.t[-1]) + test.ts,
                    pid_config_of(test), pwm_max, dead_zone, ts=test.ts)
    print(f"Simulador con K = {K:.4f}, τ = {tau:.3f} s, θ = {theta * 1000:.0f} ms, "
          f"zona muerta = {dead_zone:.0f}, Ts = {test.ts * 1000:.0f} ms: {origin}")

    # --- Metrics ---
    for t0, t1, target in pieces:
        mr = metrics(real, t0, t1, target)
        ms = metrics(pred, t0, t1, target)
        print(f"\nEscalón {mr['y0']:.2f} → {target:.2f} RPS (desde t = {t0:.2f} s)")
        warn_if_unreachable(target, K, pwm_max, "  ")
        print(f"  {'':<30}{test.real:>14}{'Simulador':>14}")
        rows = [
            ("Sobrepaso", f"{mr['overshoot_pct']:.1f} %", f"{ms['overshoot_pct']:.1f} %"),
            ("Tiempo de subida (10-90 %)", _fmt(mr["rise_time"]), _fmt(ms["rise_time"])),
            ("Tiempo de establec. (2 %)", _fmt(mr["settling_time"]), _fmt(ms["settling_time"])),
            ("Error en estado estable", f"{mr['ss_error']:+.3f} RPS", f"{ms['ss_error']:+.3f} RPS"),
            ("IAE", f"{mr['iae']:.3f} RPS·s", f"{ms['iae']:.3f} RPS·s"),
            ("Variación total del PWM", f"{mr['tv_pwm']:.0f}", f"{ms['tv_pwm']:.0f}"),
            ("PWM máximo", f"{mr['pwm_max']:.0f}", f"{ms['pwm_max']:.0f}"),
            ("Rizado pico a pico (final)", f"{mr['ripple_pp']:.3f} RPS", f"{ms['ripple_pp']:.3f} RPS"),
        ]
        for name, a, b in rows:
            print(f"  {name:<30}{a:>14}{b:>14}")
        if mr["ripple_pp"] > mr["band"]:
            print(f"  Nota: la banda de ±2 % mide ±{mr['band']:.3f} RPS y el rizado de la medición es "
                  f"de {mr['ripple_pp']:.3f} RPS pico a pico, o sea que ocupa buena parte de la banda. "
                  f"El tiempo de establecimiento depende del ruido del encoder, no solo del PID.")

    # --- Plot ---
    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(9, 8.4), sharex=True, facecolor=SURFACE,
                                        gridspec_kw=dict(height_ratios=[3, 1.6, 1.6]))
    t = test.t
    _style(ax1)
    ax1.step(t, r, where="post", color=INK, linewidth=1.2, linestyle=(0, (4, 3)), label="Target")
    ax1.plot(t, test.data["rps_medida"], color=C_REAL, linewidth=1.6, label=f"{test.real} (medida)")
    ax1.plot(pred["t"], pred["speed"], color=C_SIM, linewidth=1.6, label="Simulador")
    ax1.set_ylabel("Velocidad (RPS)", fontsize=9.5, color=INK_2)
    _legend(ax1, "lower right")

    _style(ax2)
    ax2.axhline(pwm_max, color=INK_2, linewidth=1.0, linestyle=(0, (2, 2)))
    ax2.text(0.995, pwm_max, f"pwm_max {pwm_max} ", ha="right", va="bottom",
             transform=ax2.get_yaxis_transform(), fontsize=8.5, color=INK_2)
    ax2.step(t, test.data["pwm"], where="post", color=C_REAL, linewidth=1.6, label=f"PWM {test.real.lower()}")
    ax2.step(pred["t"], pred["pwm"], where="post", color=C_SIM, linewidth=1.6,
             label="PWM simulador")
    ax2.set_ylabel("PWM", fontsize=9.5, color=INK_2)
    _legend(ax2, "lower right")

    _style(ax3)
    ax3.step(t, test.data["p"], where="post", color=C_P_TERM, linewidth=1.6, label="Término P")
    ax3.step(t, test.data["i"], where="post", color=C_I_TERM, linewidth=1.6, label="Término I")
    ax3.set_ylabel(f"Términos ({test.real.lower()})", fontsize=9.5, color=INK_2)
    ax3.set_xlabel("Tiempo (s)", fontsize=9.5, color=INK_2)
    _legend(ax3, "upper right")

    title = " → ".join(f"{p[2]:g}" for p in pieces)
    _title(fig, f"PID de velocidad: escalones 0 → {title} RPS" + sim_mark(test),
            f"Kp = {test.cfg('kp'):g}  ·  Ki = {test.cfg('ki'):g}  ·  Kd = {test.cfg('kd'):g}"
            f"  ·  simulador con K = {K:.4f}, τ = {tau * 1000:.0f} ms, θ = {theta * 1000:.0f} ms")
    _finish_figure(fig, test.path.with_suffix(".png"), show)
    return pred


# ============================================================================
# 3) Dead zone and 4) turns
# ============================================================================

def analyze_dead_zone(test, show, model_path=None):
    print("\n=== ZONA MUERTA ===")
    startup = test.message("# ZONA arranque_pwm")
    stop = test.message("# ZONA paro_pwm")
    end = test.message("# FIN") or {}
    if startup:
        print(f"Empieza a girar con PWM = {startup['arranque_pwm']:.0f}")
    else:
        print(f"No arrancó (la prueba terminó por: {end.get('motivo', '?')}).")
    if stop:
        print(f"Ya girando, se sostiene hasta PWM = {stop['ultimo_girando']:.0f} y se para "
              f"con {stop['paro_pwm']:.0f}")
    if startup:
        changes = dict(zona_muerta_pwm=startup["arranque_pwm"], csv_zona=str(test.path))
        if stop:
            changes["zona_sostiene_pwm"] = stop["ultimo_girando"]
        path = save_model(changes, model_path)
        print(f"Guardado en {path}.")
        print("Para el PID: por debajo de este PWM el motor no se mueve, así que con targets "
              "muy chicos el integral tiene que \"cargar\" hasta ahí antes de que pase algo.")

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9, 5.8), sharex=True, facecolor=SURFACE)
    t = test.t
    _style(ax1)
    ax1.plot(t, test.data["rps_medida"], color=C_REAL, linewidth=1.6)
    ax1.set_ylabel("Velocidad (RPS)", fontsize=9.5, color=INK_2)
    _style(ax2)
    ax2.step(t, test.data["pwm"], where="post", color=INK, linewidth=1.6)
    if startup:
        ax2.axhline(startup["arranque_pwm"], color=C_SIM, linewidth=1.0, linestyle=(0, (2, 2)))
        ax2.text(0.005, startup["arranque_pwm"], f" arranca con {startup['arranque_pwm']:.0f}",
                 va="bottom", transform=ax2.get_yaxis_transform(), fontsize=8.5, color=INK_2)
    ax2.set_ylabel("PWM", fontsize=9.5, color=INK_2)
    ax2.set_xlabel("Tiempo (s)", fontsize=9.5, color=INK_2)
    sub = (f"Arranca con PWM {startup['arranque_pwm']:.0f}" if startup else "No arrancó")
    if stop:
        sub += f"  ·  se sostiene hasta {stop['ultimo_girando']:.0f}"
    _title(fig, "Barrido de zona muerta" + sim_mark(test), sub)
    _finish_figure(fig, test.path.with_suffix(".png"), show)


def analyze_turns(test, real_turns=None):
    print("\n=== VUELTAS (revisar pulsos por vuelta) ===")
    v = test.message("# VUELTAS")
    if not v:
        end = test.message("# FIN") or {}
        print(f"No llegó a la meta (terminó por: {end.get('motivo', '?')}).")
        return
    requested, pulses, ppr = v["vueltas_pedidas"], v["pulsos"], v["ppr"]
    print(f"Contó {pulses:.0f} pulsos (meta {v['meta']:.0f}) con ppr = {ppr:g}.")
    print(f"Si la rueda dio exactamente {requested:g} vueltas, el ppr está bien.")
    print(f"  Si en realidad dio N vueltas, el ppr real es {pulses:.0f} / N.")
    print(f"  Referencias: con 294 hubiera dado {pulses / 294:.2f} vueltas; "
          f"con 826, {pulses / 826:.2f}.")
    if real_turns:
        print(f"Con {real_turns:g} vueltas reales → ppr = {pulses / real_turns:.1f}")


# ============================================================================
# Main entry point
# ============================================================================

def analyze_file(path, show=True, tau_cl=None, model_path=None,
                     dead_zone=None, real_turns=None, target=6.0):
    test = Test(path)
    tau_cl = sim.DESIRED_TAU_CL if tau_cl is None else tau_cl
    print(f"Archivo: {test.path}")
    if test.simulated:
        print("OJO: este CSV salió de la placa SIMULADA (--sim), no de un motor de verdad.")
    print(f"Simulador: {sim.PATH}")
    if test.mode == "escalon":
        return analyze_step(test, show, tau_cl, model_path, target)
    if test.mode == "pid":
        return analyze_pid(test, show, model_path, dead_zone)
    if test.mode == "zona":
        return analyze_dead_zone(test, show, model_path)
    if test.mode == "vueltas":
        return analyze_turns(test, real_turns)
    raise ValueError(f"No sé analizar el modo '{test.mode}'")
