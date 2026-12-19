"""Pruebas de las TRES ruedas (cinemática omni) desde la compu.

Ejemplos:
    python prueba_omni.py rueda 0 2.0            # solo la rueda 0 a +2 RPS: confirma su sentido
    python prueba_omni.py omni 0.3 0 0           # adelante a 0.3 m/s, 2 s
    python prueba_omni.py omni 0 0 6 --ms 1500   # girar en su lugar, antihorario
    python prueba_omni.py secuencia              # el recorrido completo (8 movimientos)
    python prueba_omni.py omni 0.3 0 0 --encoder x4 --periodo 10 --compensar --bateria 8.1
    python prueba_omni.py analizar ../datos/2026-12-07_18-00-00_omni.csv
    python prueba_omni.py ejemplo                # sin placa: simula la secuencia y la analiza
    python prueba_omni.py leer-eeprom --placa mega   # lo que guardó la Mega con 'auto ...' (luego 'volcar')
    python prueba_omni.py leer-eeprom --placa esp32s3   # lo mismo en una ESP32 (el registro está en LittleFS)
    python prueba_omni.py secuencia --sim        # sin placa: el firmware DE VERDAD en la compu,
                                                 # con motores simulados (pio run -e sim)
    python prueba_omni.py rueda 1 2 --sim --sim-al-reves 1   # ¿qué se ve con un motor al revés?

Convenciones (las de robot.py): x = frente del robot, y = su izquierda,
w positivo = antihorario. vx, vy en m/s y w en rad/s.

Qué guarda (en test_pid_motor/datos/, con fecha y hora en el nombre):
  *.csv            todo lo que mandó la placa, renglones '#' incluidos
  *_ruedas.png     por rueda: target contra medida, y el PWM
  *_robot.png      el robot: vx, vy, w pedidos contra los reconstruidos con los encoders
  *_metricas.md    sobreimpulso, establecimiento, error final, IAE y variación total
                   del PWM por rueda; error de vx, vy, w y "se tuerce" por movimiento
Con --sim va a datos/sim/ y el nombre termina en _sim.

Ojo: vx, vy, w "medidos" salen de los encoders con la cinemática directa. Si una
rueda patina, los encoders no se enteran. Para ver eso hace falta la IMU o la cámara.

Antes de correr 'omni' o 'secuencia' en el piso, revisa la lista de seguridad del
README (una rueda al aire, luego las tres al aire, luego el piso).
"""

from __future__ import annotations

import argparse
import math
import sys
from datetime import datetime
from pathlib import Path

import numpy as np

TOOLS_FOLDER = Path(__file__).resolve().parent
sys.path.insert(0, str(TOOLS_FOLDER))

import analisis  # noqa: E402  (also loads your simulator and matplotlib)
import placa_simulada  # noqa: E402
import prueba_pid  # noqa: E402
import verificar_cinematica  # noqa: E402

sim = analisis.sim
plt = analisis.plt

NUM_WHEELS = 3
WHEEL_NAMES = ["0 · A izquierda (90°)", "1 · B atrás (180°)", "2 · C derecha (270°)"]
C_WHEEL = [sim.C_SPEED, sim.C_P, sim.C_I]

# Below this |target| I treat a wheel as "should be still" in a segment.
TARGET_MIN_RPS = 0.05
# A robot that turns more than this without being asked to is "twisting".
TWIST_DEG = 5.0

# Defaults that must match src/config.h (only used by the simulated example).
OMNI_MAX_RPS = 4.0
PWM_MAX = 180
KP, KI = 28.9, 115.5
ALPHA = 0.3
BEFORE_MS, AFTER_MS = 300, 500
SEQUENCE = [  # name, vx, vy, w: the same list as SEQUENCE[] in config.h
    ("adelante", 0.3, 0.0, 0.0),
    ("atras", -0.3, 0.0, 0.0),
    ("izquierda", 0.0, 0.3, 0.0),
    ("derecha", 0.0, -0.3, 0.0),
    ("diagonal", 0.2, 0.2, 0.0),
    ("giro_antihorario", 0.0, 0.0, 6.0),
    ("giro_horario", 0.0, 0.0, -6.0),
    ("saturacion", 0.5, 0.0, 8.0),
]
SEQUENCE_STEP_MS, SEQUENCE_PAUSE_MS = 1500, 1000


# ============================================================================
# Kinematics in Python, straight from robot.py (only for the simulated example
# and to double-check the CSV)
# ============================================================================

class KinematicsPy:
    def __init__(self, robot_py_path=verificar_cinematica.ROBOT_PY_REFERENCE):
        self.robot = verificar_cinematica.load_robot_py(robot_py_path)
        a = np.radians(np.array(self.robot.ANGLES_OMNI, dtype=float))
        L = self.robot.CENTRAL_DIST_WHEEL
        self.R = self.robot.WHEEL_RADIUS
        # Rim speed of wheel i = A[i] · (vx, vy, w)  (robot.py's formula, as a matrix)
        self.A = np.column_stack([-np.sin(a), np.cos(a), np.full(3, L)])
        self.A_inv = np.linalg.inv(self.A)

    def inverse(self, vx, vy, w, max_rad_s):
        """robot.omni_wheels(), with the firmware's cap (min of omnimax and 440 RPM)."""
        saved = self.robot.MAX_W_WHEEL
        self.robot.MAX_W_WHEEL = max_rad_s
        try:
            wheels = self.robot.omni_wheels(vx, vy, w)
        finally:
            self.robot.MAX_W_WHEEL = saved
        raw_speeds = self.A @ np.array([vx, vy, w]) / self.R
        maximum = float(np.max(np.abs(raw_speeds)))
        factor = max_rad_s / maximum if maximum > max_rad_s else 1.0
        return np.array(wheels), factor

    def forward(self, wheels_rad_s):
        return self.A_inv @ (np.asarray(wheels_rad_s) * self.R)


# ============================================================================
# Reading an omni CSV
# ============================================================================

class OmniTest:
    def __init__(self, path):
        self.p = analisis.Test(path)
        d = self.p.data
        if "target0" not in d:
            raise ValueError(f"{Path(path).name} no es una prueba de tres ruedas "
                             "(para escalon/zona/pid/vueltas usa prueba_pid.py analizar)")
        self.path = Path(path)
        self.t = self.p.t
        self.mode = self.p.mode
        self.d = d
        self.step = d["paso"].astype(int)
        self.factor = d["factor_sat"]
        # What the robot should do after the scaling: ref * factor.
        self.expected = np.column_stack([d["vx_ref"], d["vy_ref"], d["w_ref"]]) * self.factor[:, None]
        self.measured = np.column_stack([d["vx_med"], d["vy_med"], d["w_med"]])

    def wheel(self, k):
        return {"target": self.d[f"target{k}"], "medida": self.d[f"medida{k}"],
                "pwm": self.d[f"pwm{k}"], "p": self.d[f"p{k}"], "i": self.d[f"i{k}"],
                "banderas": self.d[f"banderas{k}"].astype(int)}

    def segments(self):
        """[(t0, t1, n_step)] for every stretch where the 'paso' column is constant and > 0."""
        cuts = [0] + [k for k in range(1, len(self.step)) if self.step[k] != self.step[k - 1]]
        cuts.append(len(self.step))
        dt_fin = float(np.median(np.diff(self.t))) if len(self.t) > 1 else 0.025
        output = []
        for a, b in zip(cuts[:-1], cuts[1:]):
            if self.step[a] > 0 and b - a >= 4:
                t1 = float(self.t[b]) if b < len(self.t) else float(self.t[-1]) + dt_fin
                output.append((float(self.t[a]), t1, int(self.step[a])))
        return output

    def step_name(self, n):
        for m in self.p.messages:
            if m.startswith("# PASO"):
                pairs = analisis.parse_pairs(m)
                if int(pairs.get("n", -1)) == n:
                    return str(pairs.get("nombre", f"paso {n}"))
        if self.mode == "rueda":
            ok = self.p.message("# OK rueda")
            return f"rueda {int(ok['i'])} a {ok['rps']:+.2f} RPS" if ok else "rueda"
        return self.mode


# ============================================================================
# Metrics
# ============================================================================

def wheel_metrics(t, wheel, t0, t1):
    """Step metrics of one wheel in one segment, with your simulator's step_metrics."""
    m = (t >= t0 - 1e-9) & (t < t1 - 1e-9)
    if m.sum() < 4:
        return None
    target = float(np.median(wheel["target"][m]))
    meas = wheel["medida"][m]
    tt = t[m]
    dt = np.diff(tt, append=tt[-1] + (tt[-1] - tt[-2]))
    iae = float(np.sum(np.abs(target - meas) * dt))
    k = np.nonzero(m)[0]
    since = max(k[0] - 1, 0)
    tv = float(np.sum(np.abs(np.diff(wheel["pwm"][since:k[-1] + 1]))))
    if abs(target) < TARGET_MIN_RPS:
        # A wheel that should be still: how much did it move anyway?
        return {"target": target, "quieta": True, "max_abs": float(np.max(np.abs(meas))),
                "iae": iae, "tv_pwm": tv, "pwm_max": float(np.max(np.abs(wheel["pwm"][m])))}
    log = {"t": t, "speed": wheel["medida"], "pwm": wheel["pwm"]}
    r = sim.step_metrics(log, t0, t1, target)
    r.update({"quieta": False, "iae": iae, "tv_pwm": tv,
              "satura": bool(np.any(wheel["banderas"][m] & 8))})
    return r


def robot_metrics(test, t0, t1):
    """How well the whole robot did in one segment, from the encoders."""
    t = test.t
    m = (t >= t0 - 1e-9) & (t < t1 - 1e-9)
    tt = t[m]
    exp_v = test.expected[m]
    meas_v = test.measured[m]
    dt = np.diff(tt, append=tt[-1] + (tt[-1] - tt[-2]))
    # Steady part: the second half of the segment.
    steady = tt >= tt[0] + 0.5 * (tt[-1] - tt[0])
    err = (exp_v[steady] - meas_v[steady]).mean(axis=0)
    wants_turn = bool(np.any(np.abs(exp_v[:, 2]) > 0.05))
    wants_motion = bool(np.any(np.hypot(exp_v[:, 0], exp_v[:, 1]) > 0.02))
    # How much it turned, against how much it was asked to (whole segment, start-up
    # included). Without a spin request, every degree here is "twisting".
    measured_turn = float(np.degrees(np.sum(meas_v[:, 2] * dt)))
    requested_turn = float(np.degrees(np.sum(exp_v[:, 2] * dt)))
    # Direction error of the translation, in the steady part.
    ve, vm = exp_v[steady, :2].mean(axis=0), meas_v[steady, :2].mean(axis=0)
    if wants_motion and np.hypot(*vm) > 0.02:
        ang = math.degrees(math.atan2(ve[0] * vm[1] - ve[1] * vm[0], float(ve @ vm)))
    else:
        ang = None
    speed_ratio = float(np.hypot(*vm) / np.hypot(*ve)) if wants_motion else None
    # Spinning in place: how far did the center wander? The robot frame turns with
    # the robot, so I rotate each velocity by the heading so far before adding it up.
    drift_cm = None
    if not wants_motion:
        heading = np.cumsum(meas_v[:, 2] * dt) - meas_v[:, 2] * dt
        c, s_ = np.cos(heading), np.sin(heading)
        vx_field = c * meas_v[:, 0] - s_ * meas_v[:, 1]
        vy_field = s_ * meas_v[:, 0] + c * meas_v[:, 1]
        drift_cm = float(100 * np.hypot(np.sum(vx_field * dt), np.sum(vy_field * dt)))
    twists = ((not wants_turn and abs(measured_turn) > TWIST_DEG) or
                 (ang is not None and abs(ang) > TWIST_DEG))
    return {
        "esperado": exp_v[steady].mean(axis=0), "medido": meas_v[steady].mean(axis=0),
        "err_vx": float(err[0]), "err_vy": float(err[1]), "err_w": float(err[2]),
        "pide_giro": wants_turn, "giro_medido_deg": measured_turn, "giro_pedido_deg": requested_turn,
        "angulo_deg": ang, "rapidez": speed_ratio, "deriva_cm": drift_cm, "se_tuerce": twists,
        "factor": float(np.median(test.factor[m])),
    }


def _f(v, fmt="{:.3f}", nothing="—"):
    return nothing if v is None else fmt.format(v)


def report(test):
    """Prints the metrics and writes them to a .md next to the CSV."""
    lines = [f"# Métricas: {test.path.name}", ""]
    if test.p.simulated:
        lines += ["**Placa simulada (--sim):** el firmware real con motores de mentiritas. "
                   "Sirve para revisar la lógica, no los números del motor.", ""]
    cfg = test.p.config
    settings = test.p.message("# AJUSTES") or {}
    lines.append(
        f"modo `{test.mode}` · kp {_f(cfg.get('kp'), '{:g}')} · ki {_f(cfg.get('ki'), '{:g}')} · "
        f"max_output {_f(cfg.get('max_output'), '{:g}')} · encoder {settings.get('encoder', '?')} · "
        f"periodo {_f(cfg.get('periodo_ms'), '{:g}')} ms · vbat {_f(settings.get('vbat'), '{:.2f}')} V "
        f"({settings.get('vbat_fuente', '?')}) · compensar {settings.get('compensar', '?')} · "
        f"omni_max_rps {settings.get('omni_max_rps', '?')}")
    lines.append("")
    end = test.p.message("# FIN")
    if end and end.get("motivo") != "fin":
        lines += [f"**La prueba terminó antes de tiempo: motivo = {end.get('motivo')}**", ""]

    segments = test.segments()
    if not segments:
        lines.append("No hay tramos con movimiento.")
    for t0, t1, n in segments:
        name = test.step_name(n)
        lines += [f"## {n}. {name}  ({t0:.2f}–{t1:.2f} s)", ""]
        lines += ["| rueda | target (RPS) | sobreimpulso | establecimiento | error final | IAE | TV PWM | PWM máx |",
                   "|---|---|---|---|---|---|---|---|"]
        for k in range(NUM_WHEELS):
            r = wheel_metrics(test.t, test.wheel(k), t0, t1)
            if r is None:
                continue
            if r["quieta"]:
                lines.append(f"| {WHEEL_NAMES[k]} | 0 (quieta) | — | — | se movió hasta "
                              f"{r['max_abs']:.2f} RPS | {r['iae']:.3f} | {r['tv_pwm']:.0f} | "
                              f"{r['pwm_max']:.0f} |")
            else:
                sat = " (satura)" if r["satura"] else ""
                lines.append(
                    f"| {WHEEL_NAMES[k]} | {r['target']:+.2f} | {r['overshoot_pct']:.1f} % | "
                    f"{_f(r['settling_time'], '{:.2f} s', 'no llega')} | {r['ss_error']:+.3f} | "
                    f"{r['iae']:.3f} | {r['tv_pwm']:.0f} | {r['pwm_max']:.0f}{sat} |")
        rb = robot_metrics(test, t0, t1)
        if test.mode != "rueda":
            e, m = rb["esperado"], rb["medido"]
            lines += [
                "",
                f"Robot (factor de escala {rb['factor']:.3f}; promedio de la segunda mitad del tramo):",
                "",
                "| | vx (m/s) | vy (m/s) | w (rad/s) |",
                "|---|---|---|---|",
                f"| pedido × factor | {e[0]:+.3f} | {e[1]:+.3f} | {e[2]:+.2f} |",
                f"| reconstruido (encoders) | {m[0]:+.3f} | {m[1]:+.3f} | {m[2]:+.2f} |",
                f"| error | {rb['err_vx']:+.3f} | {rb['err_vy']:+.3f} | {rb['err_w']:+.2f} |",
                "",
            ]
            if rb["pide_giro"]:
                lines.append(f"- Giró {rb['giro_medido_deg']:+.0f}° de {rb['giro_pedido_deg']:+.0f}° "
                              "pedidos en el tramo (la diferencia es sobre todo el arranque).")
            else:
                lines.append(f"- Giro que nadie pidió: {rb['giro_medido_deg']:+.1f}° en el tramo.")
            if rb["angulo_deg"] is not None:
                lines.append(f"- Dirección de avance: {rb['angulo_deg']:+.1f}° respecto a la pedida; "
                              f"rapidez {rb['rapidez']:.0%} de la pedida.")
            if rb["deriva_cm"] is not None:
                lines.append(f"- El centro se movió {rb['deriva_cm']:.1f} cm mientras giraba en su lugar.")
            lines.append(f"- **{'SE TUERCE' if rb['se_tuerce'] else 'no se tuerce'}** "
                          f"(umbral ±{TWIST_DEG:.0f}°).")
        lines.append("")

    warns = [m for m in test.p.messages if m.startswith(("# AVISO", "# INFO"))]
    if warns:
        lines += ["## Avisos de la placa", ""] + [f"- `{a}`" for a in warns] + [""]
    lines += [
        "Notas:",
        "- Sobreimpulso, establecimiento (banda ±2 %) y error final (promedio de los últimos 0.5 s) "
        "salen de `step_metrics` de tu simulador, con la velocidad MEDIDA.",
        "- IAE = ∫|target − medida| dt. TV PWM = suma de los saltos del PWM (qué tanto se sacude).",
        "- vx, vy, w medidos vienen de los encoders: si una rueda patina, aquí no se ve.",
    ]
    text = "\n".join(lines) + "\n"
    print("\n" + text)
    md_path = test.path.with_name(test.path.stem + "_metricas.md")
    md_path.write_text(text, encoding="utf-8")
    print(f"Métricas guardadas en: {md_path}")
    return md_path


# ============================================================================
# Plots
# ============================================================================

def _shade_segments(ax, test):
    for t0, t1, _ in test.segments():
        ax.axvspan(t0, t1, color=analisis.GRID, alpha=0.35, linewidth=0)


def plot_wheels(test, show):
    fig, axes = plt.subplots(NUM_WHEELS, 1, figsize=(11, 8.6), sharex=True, facecolor=analisis.SURFACE)
    for k, ax in enumerate(axes):
        r = test.wheel(k)
        _shade_segments(ax, test)
        ax.plot(test.t, r["target"], color=analisis.INK_2, linewidth=1.2, linestyle="--",
                label="target")
        ax.plot(test.t, r["medida"], color=C_WHEEL[k], linewidth=1.8, label="medida (encoder)")
        ax.set_ylabel("RPS")
        ax.set_title(f"Rueda {WHEEL_NAMES[k]}", loc="left", fontsize=10, color=analisis.INK)
        analisis._style(ax)
        ax2 = ax.twinx()
        ax2.plot(test.t, r["pwm"], color=analisis.MUTED, linewidth=0.9, alpha=0.8, label="PWM")
        ax2.set_ylabel("PWM", color=analisis.MUTED)
        ax2.tick_params(colors=analisis.MUTED, labelsize=8)
        for side in ("top", "left", "bottom"):
            ax2.spines[side].set_visible(False)
        lines = ax.get_lines() + ax2.get_lines()
        ax.legend(lines, [l.get_label() for l in lines], loc="upper right", fontsize=8,
                  frameon=True, facecolor=analisis.SURFACE, edgecolor=analisis.GRID)
    axes[-1].set_xlabel("tiempo (s)")
    settings = test.p.message("# AJUSTES") or {}
    analisis._title(fig, f"Tres ruedas · {test.mode}" + analisis.sim_mark(test.p),
                     f"{test.path.name} · encoder {settings.get('encoder', '?')} · "
                     f"vbat {settings.get('vbat', '?')} V · sombreado = tramos con movimiento")
    path = test.path.with_name(test.path.stem + "_ruedas.png")
    analisis._finish_figure(fig, path, show)
    return path


def plot_robot(test, show):
    labels = [("vx", "m/s"), ("vy", "m/s"), ("w", "rad/s")]
    fig, axes = plt.subplots(3, 1, figsize=(11, 8.0), sharex=True, facecolor=analisis.SURFACE)
    for k, ax in enumerate(axes):
        _shade_segments(ax, test)
        ax.plot(test.t, test.expected[:, k], color=analisis.INK_2, linestyle="--", linewidth=1.2,
                label="pedido × factor de escala")
        ax.plot(test.t, test.measured[:, k], color=C_WHEEL[k], linewidth=1.8,
                label="reconstruido con los encoders")
        name, unit = labels[k]
        ax.set_ylabel(f"{name} ({unit})")
        analisis._style(ax)
        analisis._legend(ax, loc="upper right")
    axes[-1].set_xlabel("tiempo (s)")
    analisis._title(fig, f"Robot completo · {test.mode}" + analisis.sim_mark(test.p),
                     "x = frente, y = izquierda, w + = antihorario · lo medido sale de la "
                     "cinemática directa (no ve si una rueda patina)")
    path = test.path.with_name(test.path.stem + "_robot.png")
    analisis._finish_figure(fig, path, show)
    return path


def analyze(path, show=True):
    test = OmniTest(path)
    report(test)
    plot_wheels(test, show)
    if test.mode != "rueda":
        plot_robot(test, show)


# ============================================================================
# Running on the board
# ============================================================================

def config_commands(args):
    cmds = ["defecto"]
    if args.robot:
        cmds.append("robot")
    if args.kp is not None:
        cmds.append(f"kp {args.kp}")
    if args.ki is not None:
        cmds.append(f"ki {args.ki}")
    if args.antiwindup is not None:
        cmds.append(f"antiwindup {args.antiwindup}")
    if args.fix_one_dir:
        cmds.append("fixunadir 1")
    if args.pwm_max is not None:
        cmds.append(f"pwmmax {args.pwm_max}")
    if args.encoder:
        cmds.append(f"encoder {args.encoder}")
    if args.period:
        cmds.append(f"periodo {args.period}")
    if args.brake:
        cmds.append("freno 1")
    if args.zero_sign:
        cmds.append("signocero 1")
    if args.battery is not None:
        cmds.append(f"bateria {args.battery}")
    if args.compensate:
        cmds.append("compensar 1")
    if args.omnimax is not None:
        cmds.append(f"omnimax {args.omnimax}")
    if args.stall_action:
        cmds.append(f"trabadoaccion {args.stall_action}")
    return cmds


def run(args):
    if args.action == "rueda":
        test = f"rueda {args.i} {args.rps} {args.ms}"
        duration_ms = BEFORE_MS + args.ms + AFTER_MS
    elif args.action == "omni":
        test = f"omni {args.vx} {args.vy} {args.w} {args.ms}"
        duration_ms = BEFORE_MS + args.ms + AFTER_MS
    else:
        test = "secuencia"
        duration_ms = BEFORE_MS + len(SEQUENCE) * (SEQUENCE_STEP_MS + SEQUENCE_PAUSE_MS) + AFTER_MS

    board = prueba_pid.open_board(args)
    try:
        print("Configurando:")
        for cmd in config_commands(args):
            board.command(cmd)
        print(f"Corriendo: {test}")
        lines = board.run(test, duration_ms / 1000 + 8)
    finally:
        board.close()

    if not any(l and not l.startswith("#") and not l.startswith("tiempo_ms") for l in lines):
        sys.exit("No llegaron datos.")
    path = prueba_pid.save(lines, args.action, sim=args.sim)
    analyze(path, show=not args.no_show)


# ============================================================================
# Simulated example (no board): your simulator's MotorPlant ×3 + the same PI
# ============================================================================

def simulate(steps, period_ms=25, plant_gains=(1.0, 0.9, 1.08), seed=7):
    """The firmware's omni path, cycle by cycle:
    robot.py kinematics → RPS → PID per wheel (PID.cpp logic, from your simulator)
    → int PWM capped at 180 → motor model → quantized encoder (x1) → EMA filter.
    The three motors get slightly different gains on purpose (no two N20s are equal),
    so the example shows what an unbalanced robot looks like."""
    kin = KinematicsPy()
    dt = period_ms / 1000.0
    max_rad_s = min(OMNI_MAX_RPS * 2 * math.pi, kin.robot.MAX_W_WHEEL)
    base = dict(sim.REALISTIC_PLANT)
    plants, pids = [], []
    for k in range(NUM_WHEELS):
        cfg = dict(base, seed=seed + k)
        plants.append(sim.MotorPlant(gain=sim.PLANT_GAIN * plant_gains[k],
                                      sample_time=dt, **cfg))
        pids.append(sim.PIDController(KP, KI, 0.0, max_output=PWM_MAX, one_direction_only=True))
    filtered = [0.0] * NUM_WHEELS

    lines = [
        f"# CONFIG modo_prueba=simulado kp={KP} ki={KI} kd=0 max_output={PWM_MAX} pwm_max={PWM_MAX} "
        f"periodo_ms={period_ms} ppr=294 alpha={ALPHA}",
        f"# AJUSTES placa=simulada encoder=x1 dir=pwm vbat=6.00 vbat_fuente=supuesto compensar=0 "
        f"omni_max_rps={OMNI_MAX_RPS}",
        "# INICIO modo=secuencia",
        "tiempo_ms,modo,paso,vx_ref,vy_ref,w_ref,factor_sat,target0,medida0,pwm0,p0,i0,target1,"
        "medida1,pwm1,p1,i1,target2,medida2,pwm2,p2,i2,vbat,vx_med,vy_med,w_med,"
        "banderas0,banderas1,banderas2",
    ]
    t_ms = 0
    total_ms = BEFORE_MS + sum(ms + pause for _, _, _, _, ms, pause in steps) + AFTER_MS
    last_step = 0
    while t_ms < total_ms:
        # Which step are we in?
        ref, n_step, name = (0.0, 0.0, 0.0), 0, None
        rel = t_ms - BEFORE_MS
        if rel >= 0:
            accumulated = 0
            for n, (nm, vx, vy, w, ms, pause) in enumerate(steps, start=1):
                if accumulated <= rel < accumulated + ms:
                    ref, n_step, name = (vx, vy, w), n, nm
                    break
                accumulated += ms + pause
        wheels, factor = kin.inverse(*ref, max_rad_s)
        if n_step and n_step != last_step:
            lines.append(f"# PASO n={n_step} nombre={name} vx={ref[0]:.3f} vy={ref[1]:.3f} "
                          f"w={ref[2]:.3f} factor={factor:.4f}")
            last_step = n_step
        targets = wheels / (2 * math.pi)

        row = [str(t_ms), "secuencia", str(n_step), f"{ref[0]:.3f}", f"{ref[1]:.3f}",
                f"{ref[2]:.3f}", f"{factor:.4f}"]
        flags = []
        for k in range(NUM_WHEELS):
            meas = plants[k].read_encoder()
            filtered[k] = ALPHA * meas + (1 - ALPHA) * filtered[k]
            pid = pids[k]
            if abs(targets[k]) <= 0.01:
                pwm = 0
                pid.reset()
                pid.p_term = pid.i_term = 0.0
            else:
                pid.accept_type = targets[k] > 0
                output = pid.update(float(targets[k]), filtered[k], t_ms)
                pwm = int(max(-PWM_MAX, min(PWM_MAX, int(output))))
            plants[k].step(pwm, dt)
            row += [f"{targets[k]:.3f}", f"{filtered[k]:.4f}", str(pwm),
                     f"{pid.p_term:.2f}", f"{pid.i_term:.2f}"]
            flags.append(8 if abs(pwm) >= PWM_MAX else 0)
        v = kin.forward(np.array(filtered) * 2 * math.pi)
        row += ["6.00", f"{v[0]:.4f}", f"{v[1]:.4f}", f"{v[2]:.4f}"] + [str(b) for b in flags]
        lines.append(",".join(row))
        t_ms += period_ms
    lines.append("# FIN modo=secuencia motivo=fin pulsos_totales=0 resets_pid=0")
    return lines


def example(args):
    steps = [(nm, vx, vy, w, SEQUENCE_STEP_MS, SEQUENCE_PAUSE_MS)
             for nm, vx, vy, w in SEQUENCE]
    lines = simulate(steps, period_ms=args.period or 25)
    folder = TOOLS_FOLDER / "ejemplos"
    folder.mkdir(exist_ok=True)
    path = folder / "ejemplo_secuencia_omni.csv"
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"Simulación guardada en: {path}  (motores con ganancias 1.00 / 0.90 / 1.08 a propósito)")
    analyze(path, show=not args.no_show)


# ============================================================================
# Command line
# ============================================================================

def main():
    p = argparse.ArgumentParser(
        description="Pruebas de las tres ruedas del robot omni (test_pid_motor).",
        formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    sub = p.add_subparsers(dest="action", required=True)

    show = argparse.ArgumentParser(add_help=False)
    show.add_argument("--no-mostrar", dest="no_show", action="store_true", help="solo guardar las gráficas")

    board = argparse.ArgumentParser(add_help=False, parents=[show])
    board.add_argument("--puerto", dest="port", metavar="PUERTO", help="ej. /dev/cu.usbserial-0001 o COM5 (si no, lo busca solo)")
    prueba_pid.add_board_option(board)
    board.add_argument("--robot", action="store_true",
                       help="ganancias del robot (kp 10, ki por rueda, sin anti-windup)")
    board.add_argument("--kp", type=float)
    board.add_argument("--ki", type=float)
    board.add_argument("--antiwindup", type=int, choices=(0, 1))
    board.add_argument("--fixunadir", dest="fix_one_dir", action="store_true")
    board.add_argument("--pwm-max", type=int, help="tope del PWM (por defecto 180)")
    board.add_argument("--encoder", choices=("x1", "x2", "x4"))
    board.add_argument("--periodo", dest="period", type=int, choices=range(2, 51), metavar="MS", help="periodo de control en ms")
    board.add_argument("--freno", dest="brake", action="store_true", help="frenar (no dejar libre) con PWM 0")
    board.add_argument("--signocero", dest="zero_sign", action="store_true",
                       help="en x1, con PWM 0 conservar el último signo (si no, se lee '+', como el robot)")
    board.add_argument("--bateria", dest="battery", metavar="BATERIA", type=float, help="voltaje medido con el multímetro")
    board.add_argument("--compensar", dest="compensate", action="store_true", help="compensar el PWM por la batería")
    board.add_argument("--omnimax", type=float, help="RPS máximas por rueda al escalar (por defecto 4)")
    board.add_argument("--trabado-accion", dest="stall_action", choices=("apagar", "limitar"))
    placa_simulada.add_arguments(board)

    r = sub.add_parser("rueda", parents=[board], help="una sola rueda a una velocidad")
    r.add_argument("i", type=int, choices=(0, 1, 2), help="0 = A izquierda, 1 = B atrás, 2 = C derecha")
    r.add_argument("rps", type=float, help="positivo = empuja al robot en sentido antihorario")
    r.add_argument("--ms", type=int, default=3000)

    o = sub.add_parser("omni", parents=[board], help="el robot a una velocidad (vx, vy, w)")
    o.add_argument("vx", type=float, help="m/s hacia el frente (máx 0.5 en esta prueba)")
    o.add_argument("vy", type=float, help="m/s hacia la izquierda (máx 0.5)")
    o.add_argument("w", type=float, help="rad/s, + = antihorario (máx 8)")
    o.add_argument("--ms", type=int, default=2000)

    sub.add_parser("secuencia", parents=[board], help="adelante, atrás, lados, diagonal, giros")

    a = sub.add_parser("analizar", parents=[show], help="analizar un CSV guardado")
    a.add_argument("csv")

    e = sub.add_parser("ejemplo", parents=[show], help="sin placa: simular la secuencia")
    e.add_argument("--periodo", dest="period", type=int, choices=range(2, 51), metavar="MS")

    le = sub.add_parser("leer-eeprom", parents=[show],
                        help="baja lo que guardó una prueba autónoma ('auto ...' + 'volcar') y lo analiza (Mega o ESP32)")
    le.add_argument("--puerto", dest="port", metavar="PUERTO", help="ej. /dev/cu.usbserial-0001 o COM5 (si no, lo busca solo)")
    prueba_pid.add_board_option(le)
    le.set_defaults(board="mega")
    # Same options the analysis of a normal run has, so read_eeprom() can use one code path.
    le.set_defaults(tau_cl=None, model=None, target=6.0)

    args = p.parse_args()
    if args.action == "analizar":
        analyze(args.csv, show=not args.no_show)
    elif args.action == "ejemplo":
        example(args)
    elif args.action == "leer-eeprom":
        prueba_pid.read_eeprom(args, omni_analyze=analyze)
    else:
        run(args)


if __name__ == "__main__":
    main()
