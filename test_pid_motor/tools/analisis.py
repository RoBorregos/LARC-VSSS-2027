"""Análisis de las pruebas del motor (los CSV que manda el firmware de prueba).

Lo que hace:
  * Escalón en lazo abierto: ajusta un modelo de primer orden con retardo
        y(t) = y0 + K·ΔPWM·(1 - e^(-(t-θ)/τ))   para t >= θ
    y con K, τ y θ calcula Kp y Ki con tu fórmula (tune_pi_pole_cancellation)
    y con SIMC, y dice cuál satura el PWM.
  * Lazo cerrado (PID): sobrepaso, tiempo de subida, tiempo de establecimiento
    (2 %), error en estado estable, IAE y variación total del PWM. Grafica la
    respuesta real junto a lo que predice tu simulador con los K y τ medidos.
  * Zona muerta y vueltas: lee los resultados que imprime el firmware.

Reusa tu simulador (control_vsss2/simultator_motor.py) en vez de copiarlo:
las métricas (step_metrics), el PID (PIDController), la planta (MotorPlant) y la
sintonía (tune_pi_pole_cancellation) son literalmente las mismas funciones.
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

# Tu simulador pone matplotlib en modo "Agg" (solo guarda PNG) al importarlo.
# Guardamos el backend de antes para poder abrir ventanas si se pide.
_BACKEND_ORIGINAL = matplotlib.get_backend()

CARPETA_TOOLS = Path(__file__).resolve().parent
CARPETA_PROYECTO = CARPETA_TOOLS.parent
CARPETA_DATOS = CARPETA_PROYECTO / "datos"
MODELO_ULTIMO = CARPETA_DATOS / "modelo_ultimo.json"

# Cómo se puede llamar tu simulador, relativo a cada carpeta que revisamos.
NOMBRES_SIMULADOR = [
    Path("control_sim") / "pid_vss_mvp.py",
    Path("control_vsss2") / "simultator_motor.py",
    Path("pid_vss_mvp.py"),
    Path("simultator_motor.py"),
]


def rutas_simulador():
    """Busca el simulador subiendo de carpeta en carpeta desde test_pid_motor/.
    Así funciona aunque muevas test_pid_motor/ a otro lado del repo."""
    for base in CARPETA_PROYECTO.parents:
        for nombre in NOMBRES_SIMULADOR:
            yield base / nombre
        if (base / ".git").exists():   # llegamos a la raíz del repo
            break


def cargar_simulador():
    """Importa tu simulador desde su archivo, sin copiarlo."""
    revisadas = []
    for ruta in rutas_simulador():
        revisadas.append(ruta)
        if ruta.exists():
            spec = importlib.util.spec_from_file_location("simulador_vss", ruta)
            modulo = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(modulo)
            modulo.RUTA = ruta
            return modulo
    lista = "\n  ".join(str(r) for r in revisadas)
    raise FileNotFoundError(f"No encontré el simulador. Lo busqué en:\n  {lista}")


sim = cargar_simulador()
import matplotlib.pyplot as plt  # noqa: E402  (después del simulador, a propósito)

TS = sim.SAMPLE_TIME_MS / 1000.0   # 25 ms, igual que el firmware

# Colores: los mismos de tu simulador.
INK, INK_2, MUTED = sim.INK, sim.INK_2, sim.MUTED
GRID, SURFACE = sim.GRID, sim.SURFACE
C_REAL = sim.C_SPEED      # azul: lo que midió el robot
C_SIM = sim.C_P           # naranja: lo que predice el simulador / el modelo
C_P_TERM = sim.C_I        # aqua: término P
C_I_TERM = sim.C_D        # amarillo: término I


# ============================================================================
# Leer el CSV
# ============================================================================

def _valor(texto):
    """'1.5' → 1.5, '1' → 1.0, 'A' → 'A'."""
    try:
        return float(texto)
    except ValueError:
        return texto


def parsear_pares(linea):
    """'# CONFIG kp=28.9 ki=115.5' → {'kp': 28.9, 'ki': 115.5}"""
    pares = {}
    for token in linea.lstrip("#").split():
        if "=" in token:
            clave, valor = token.split("=", 1)
            pares[clave] = _valor(valor)
    return pares


class Prueba:
    """Lo que hay en un CSV: la configuración, los datos y los mensajes '#'."""

    def __init__(self, ruta):
        self.ruta = Path(ruta)
        self.config = {}
        self.mensajes = []
        encabezado = None
        filas = []
        for linea in self.ruta.read_text(encoding="utf-8", errors="replace").splitlines():
            linea = linea.strip()
            if not linea:
                continue
            if linea.startswith("#"):
                self.mensajes.append(linea)
                if linea.startswith("# CONFIG"):
                    self.config = parsear_pares(linea)
                continue
            if linea.startswith("tiempo_ms"):
                encabezado = linea.split(",")
                continue
            partes = linea.split(",")
            if encabezado and len(partes) == len(encabezado):
                filas.append(partes)
        if not encabezado or not filas:
            raise ValueError(f"{self.ruta.name}: no tiene datos CSV")

        columnas = list(zip(*filas))
        self.datos = {}
        for nombre, valores in zip(encabezado, columnas):
            if nombre == "modo":
                self.datos[nombre] = np.array(valores)
            else:
                self.datos[nombre] = np.array([float(v) for v in valores])
        self.t = self.datos["tiempo_ms"] / 1000.0
        self.modo = str(self.datos["modo"][0])

    def mensaje(self, prefijo):
        """Pares clave=valor del primer mensaje que empieza con `prefijo`, o None."""
        for m in self.mensajes:
            if m.startswith(prefijo):
                return parsear_pares(m)
        return None

    def cfg(self, clave, defecto=0.0):
        return self.config.get(clave, defecto)


# ============================================================================
# Modelo guardado (K, τ, θ y zona muerta)
# ============================================================================

def leer_modelo(ruta=None):
    ruta = Path(ruta) if ruta else MODELO_ULTIMO
    if ruta.exists():
        return json.loads(ruta.read_text(encoding="utf-8")), ruta
    return None, ruta


def guardar_modelo(cambios, ruta=None):
    modelo, ruta = leer_modelo(ruta)
    modelo = modelo or {}
    modelo.update(cambios)
    modelo["actualizado"] = datetime.now().isoformat(timespec="seconds")
    ruta.parent.mkdir(parents=True, exist_ok=True)
    ruta.write_text(json.dumps(modelo, indent=2, ensure_ascii=False), encoding="utf-8")
    return ruta


# ============================================================================
# Simular con tu simulador (con retardo opcional)
# ============================================================================

def predecir(K, tau, theta, ganancias, horario, duracion_s, cfg_pid, pwm_max,
             zona_muerta=0.0):
    """Corre tu PIDController contra tu MotorPlant con los K y τ medidos.

    Es el mismo lazo que sim.simulate(), con tres cosas extra para parecerse
    al robot:
      * Retardo θ: el PWM le llega al motor θ segundos después. Con θ = 0
        da exactamente lo mismo que sim.simulate().
      * Target ~0 → PWM 0 y reset(), como Motor::move().
      * El PWM se trunca a entero y se limita a ±pwm_max, como Motor::set_pwm().
    """
    kp, ki, kd = ganancias
    planta = sim.MotorPlant(gain=K, tau=tau, deadzone_pwm=zona_muerta)
    pid = sim.PIDController(kp, ki, kd, **cfg_pid)

    ciclos_retardo, fraccion = divmod(max(theta, 0.0), TS)
    ciclos_retardo = int(ciclos_retardo)
    historial = [0.0] * (ciclos_retardo + 2)   # PWM de los ciclos anteriores

    n = int(round(duracion_s / TS))
    claves = ("t", "target", "speed", "pwm", "p", "i", "d")
    log = {c: np.zeros(n) for c in claves}
    for k in range(n):
        ahora_ms = k * sim.SAMPLE_TIME_MS
        t = ahora_ms / 1000.0
        target = sim.target_at(horario, t)
        medida = planta.read_encoder()
        if abs(target) <= 0.01:
            pid.reset()
            pid.p_term = pid.i_term = pid.d_term = 0.0
            salida = 0.0
        else:
            pid.accept_type = target > 0
            salida = pid.update(target, medida, ahora_ms)
        pwm = max(-pwm_max, min(pwm_max, math.trunc(salida)))
        for clave, valor in zip(claves, (t, target, planta.speed, pwm,
                                         pid.p_term, pid.i_term, pid.d_term)):
            log[clave][k] = valor

        # Durante este periodo, el motor recibe el PWM de hace θ segundos.
        historial.append(pwm)
        pwm_viejo = historial[-(ciclos_retardo + 2)]
        pwm_nuevo = historial[-(ciclos_retardo + 1)]
        if fraccion > 1e-9:
            planta.step(pwm_viejo, fraccion)
        if TS - fraccion > 1e-9:
            planta.step(pwm_nuevo, TS - fraccion)
    return log


def config_pid_de(prueba):
    """Traduce el # CONFIG del CSV a los argumentos de sim.PIDController."""
    reset = bool(prueba.cfg("reset_within_threshold")) and not bool(prueba.cfg("fix_reset"))
    return dict(
        max_output=prueba.cfg("max_output"),
        min_output=prueba.cfg("min_output"),
        error_threshold=prueba.cfg("error_threshold"),
        one_direction_only=bool(prueba.cfg("one_direction_only", 1)),
        # fix_reset = no llamar a reset(); eso es lo mismo que apagar la bandera.
        reset_within_threshold=reset,
        fix_first_run_clamp=bool(prueba.cfg("fix_clamp")),
    )


# ============================================================================
# Gráficas
# ============================================================================

def _estilo(ax):
    sim._style_axis(ax)


def _leyenda(ax, loc="best"):
    leyenda = ax.legend(loc=loc, fontsize=8.5, frameon=True, facecolor=SURFACE,
                        edgecolor=GRID, framealpha=0.95)
    for texto in leyenda.get_texts():
        texto.set_color(INK_2)


def _titulo(fig, titulo, subtitulo):
    # Posiciones en pulgadas desde arriba, para que no se encimen sin importar
    # qué tan alta sea la figura.
    alto = fig.get_figheight()
    fig.text(0.012, 1 - 0.15 / alto, titulo, ha="left", va="top",
             fontsize=13, color=INK, fontweight="bold")
    fig.text(0.012, 1 - 0.45 / alto, subtitulo, ha="left", va="top", fontsize=9.5, color=INK_2)


def _terminar_figura(fig, ruta_png, mostrar):
    fig.tight_layout(rect=(0, 0, 1, 1 - 0.75 / fig.get_figheight()))
    fig.savefig(ruta_png, dpi=150, facecolor=SURFACE)
    print(f"\nGráfica guardada en: {ruta_png}")
    if mostrar:
        plt.switch_backend(_BACKEND_ORIGINAL)
        img = plt.imread(ruta_png)
        plt.figure(figsize=(img.shape[1] / 150, img.shape[0] / 150), facecolor=SURFACE)
        plt.imshow(img)
        plt.axis("off")
        plt.tight_layout(pad=0)
        plt.show()
    plt.close("all")


# ============================================================================
# 1) Escalón en lazo abierto → K, τ, θ
# ============================================================================

def modelo_fopdt(t, y0, du, K, tau, theta):
    """Primer orden con retardo. Antes de θ no pasa nada."""
    return y0 + K * du * (1.0 - np.exp(-np.maximum(t - theta, 0.0) / tau))


def ajustar_escalon(prueba):
    """Ajusta K, τ y θ al tramo donde el PWM está prendido."""
    pwm = prueba.datos["pwm"]
    y = prueba.datos["rps_medida"]
    prendido = np.nonzero(pwm != 0)[0]
    if prendido.size < 10:
        raise ValueError("Casi no hay datos con el PWM prendido; ¿se cortó la prueba?")
    i0, i1 = prendido[0], prendido[-1]
    du = float(pwm[i0])
    t_escalon = prueba.t[i0]
    y0 = float(y[:i0].mean()) if i0 > 0 else 0.0

    tt = prueba.t[i0:i1 + 1] - t_escalon
    yy = y[i0:i1 + 1]

    # Valores iniciales "a ojo" para que el ajuste arranque cerca.
    cola = max(5, len(yy) // 5)
    y_final = float(yy[-cola:].mean())
    K0 = (y_final - y0) / du
    avance = (yy - y0) / (y_final - y0) if y_final != y0 else np.zeros_like(yy)
    theta0 = float(tt[np.argmax(avance > 0.05)]) if np.any(avance > 0.05) else 0.0
    t63 = float(tt[np.argmax(avance > 0.632)]) if np.any(avance > 0.632) else 0.25
    tau0 = max(t63 - theta0, 0.02)

    def f(t, K, tau, theta):
        return modelo_fopdt(t, y0, du, K, tau, theta)

    (K, tau, theta), _ = curve_fit(
        f, tt, yy, p0=[K0, tau0, min(theta0, 0.2)],
        bounds=([1e-6, 0.005, 0.0], [1.0, 5.0, 0.5]), maxfev=20000)
    residuos = yy - f(tt, K, tau, theta)
    r2 = 1.0 - np.sum(residuos ** 2) / max(np.sum((yy - yy.mean()) ** 2), 1e-12)
    return dict(K=float(K), tau=float(tau), theta=float(theta), y0=y0, du=du,
                y_final=y_final, r2=float(r2), t_escalon=float(t_escalon),
                t_fin=float(prueba.t[i1]))


def sintonias(K, tau, theta, tau_cl, pwm_max, target, zona_muerta=0.0):
    """Kp y Ki con tu fórmula y con SIMC. Simula cada una con tu simulador
    para ver si satura el PWM.

    SIMC (Skogestad, 2003) para un PI con planta K·e^(-θs)/(τs+1):
        Kc = τ / (K·(τc + θ))      τI = min(τ, 4·(τc + θ))      Ki = Kc/τI
    Como el control es digital, al retardo le sumamos Ts/2 (el PWM se queda
    fijo durante todo el ciclo, y eso se porta como medio ciclo de retardo).
    """
    theta_ef = theta + TS / 2.0
    filas = []

    kp, ki, _ = sim.tune_pi_pole_cancellation(K, tau, tau_cl)
    filas.append(("Polo-cero (tu fórmula)", f"τcl = {tau_cl:.3f} s", kp, ki))

    for nombre, tau_c in (("SIMC rápido", theta_ef), ("SIMC suave", tau_cl)):
        kc = tau / (K * (tau_c + theta_ef))
        ti = min(tau, 4.0 * (tau_c + theta_ef))
        filas.append((nombre, f"τc = {tau_c:.3f} s", kc, kc / ti))

    resultados = []
    # Corrige el error 1 para evaluar las ganancias, no el bug.
    cfg = dict(max_output=pwm_max, one_direction_only=True, fix_first_run_clamp=True)
    for nombre, parametro, kp, ki in filas:
        log = predecir(K, tau, theta, (kp, ki, 0.0), [(0.0, target)], 3.0, cfg,
                       pwm_max, zona_muerta)
        m = sim.step_metrics(log, 0.0, 3.0, target)
        pwm_pico = float(np.abs(log["pwm"]).max())
        resultados.append(dict(
            metodo=nombre, parametro=parametro, kp=kp, ki=ki,
            golpe=kp * target, pwm_pico=pwm_pico,
            satura=pwm_pico >= pwm_max - 0.5,
            t_est=m["settling_time"], sobrepaso=m["overshoot_pct"]))
    return resultados, theta_ef


def avisar_si_inalcanzable(target, K, pwm_max, sangria=""):
    """Con el modelo, ¿cuánto PWM hace falta para sostener ese target?"""
    necesario = abs(target) / K
    if necesario > pwm_max:
        print(f"{sangria}¡OJO! Para sostener {target:g} RPS hace falta PWM ≈ {necesario:.0f} y el "
              f"tope es {pwm_max}. Ese target es inalcanzable: cualquier sintonía va a saturar. "
              f"Baja el target (--target / --t1) o sube --pwm-max.")
        return True
    return False


def analizar_escalon(prueba, mostrar, tau_cl, ruta_modelo=None, target=6.0):
    a = ajustar_escalon(prueba)
    K, tau, theta = a["K"], a["tau"], a["theta"]
    pwm_max = int(prueba.cfg("pwm_max", 180))
    ppr = prueba.cfg("ppr", 294)

    print("\n=== ESCALÓN EN LAZO ABIERTO ===")
    print(f"PWM 0 → {a['du']:.0f}   (ppr = {ppr:g}, filtro alpha = {prueba.cfg('alpha', 0.3):g})")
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

    modelo_previo, _ = leer_modelo(ruta_modelo)
    zona = float((modelo_previo or {}).get("zona_muerta_pwm", 0.0))
    filas, theta_ef = sintonias(K, tau, theta, tau_cl, pwm_max, target, zona)

    print(f"\nSintonía para un escalón de 0 → {target:g} RPS, PWM máximo {pwm_max} "
          f"(θ efectivo = θ + Ts/2 = {theta_ef * 1000:.1f} ms)"
          + (f", zona muerta {zona:.0f}" if zona else "") + ":")
    avisar_si_inalcanzable(target, K, pwm_max, "  ")
    print(f"  {'Método':<24}{'Parámetro':<16}{'Kp':>8}{'Ki':>9}{'Kp·target':>11}"
          f"{'PWM pico':>10}  {'¿Satura?':<9}{'t_est 2%':>10}{'Sobrepaso':>11}")
    for r in filas:
        t_est = "no llega" if r["t_est"] is None else f"{r['t_est']:.2f} s"
        print(f"  {r['metodo']:<24}{r['parametro']:<16}{r['kp']:>8.2f}{r['ki']:>9.2f}"
              f"{r['golpe']:>11.0f}{r['pwm_pico']:>10.0f}  {'SÍ' if r['satura'] else 'no':<9}"
              f"{t_est:>10}{r['sobrepaso']:>10.1f}%")
    print("  (Simulado con tu PIDController y tu MotorPlant usando K, τ y θ medidos,"
          " con el error 1 corregido.)")
    print("  Si satura, el arranque va a ser igual de rápido con cualquier ganancia más"
          " alta: el motor ya está dando todo.")

    ruta = guardar_modelo(dict(K=K, tau=tau, theta=theta, pwm_escalon=a["du"],
                               r2=a["r2"], ppr=ppr, csv_escalon=str(prueba.ruta)),
                          ruta_modelo)
    print(f"\nModelo guardado en {ruta} (lo usa el análisis del PID).")

    # --- Gráfica ---
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9, 6.6), sharex=True, facecolor=SURFACE,
                                   gridspec_kw=dict(height_ratios=[3, 1.4]))
    t = prueba.t
    tt = np.linspace(0, a["t_fin"] - a["t_escalon"], 400)
    _estilo(ax1)
    ax1.plot(t, prueba.datos["rps_medida"], color=C_REAL, linewidth=1.6,
             label="Medida (rps_medida)")
    ax1.plot(tt + a["t_escalon"], modelo_fopdt(tt, a["y0"], a["du"], K, tau, theta),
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
    _leyenda(ax1, "lower right")

    _estilo(ax2)
    ax2.step(t, prueba.datos["pwm"], where="post", color=INK, linewidth=1.6)
    ax2.set_ylabel("PWM", fontsize=9.5, color=INK_2)
    ax2.set_xlabel("Tiempo (s)", fontsize=9.5, color=INK_2)
    _titulo(fig, f"Escalón en lazo abierto: PWM 0 → {a['du']:.0f}",
            f"K = {K:.4f} RPS/PWM  ·  τ = {tau * 1000:.0f} ms  ·  θ = {theta * 1000:.0f} ms"
            f"  ·  R² = {a['r2']:.3f}")
    _terminar_figura(fig, prueba.ruta.with_suffix(".png"), mostrar)
    return a, filas


# ============================================================================
# 2) PID en lazo cerrado → métricas y comparación con el simulador
# ============================================================================

def tramos(prueba):
    """Pedazos con target constante y distinto de 0: [(t_inicio, t_fin, target)]."""
    r = prueba.datos["target_rps"]
    t = prueba.t
    cortes = [0] + [k for k in range(1, len(r)) if r[k] != r[k - 1]] + [len(r)]
    salida = []
    for a, b in zip(cortes[:-1], cortes[1:]):
        if abs(r[a]) > 0.01:
            t_fin = t[b] if b < len(t) else t[-1] + TS
            salida.append((float(t[a]), float(t_fin), float(r[a])))
    return salida


def metricas(log, t0, t1, target):
    """step_metrics de tu simulador + IAE y variación total del PWM."""
    m = sim.step_metrics(log, t0, t1, target)
    mascara = (log["t"] >= t0 - 1e-9) & (log["t"] < t1 - 1e-9)
    t = log["t"][mascara]
    error = np.abs(target - log["speed"][mascara])
    dt = np.diff(t, append=t[-1] + TS)
    m["iae"] = float(np.sum(error * dt))
    # Variación total: cuánto se movió el PWM en total (suma de los saltos).
    k = np.nonzero(mascara)[0]
    desde = max(k[0] - 1, 0)
    m["tv_pwm"] = float(np.sum(np.abs(np.diff(log["pwm"][desde:k[-1] + 1]))))
    return m


def _fmt(valor, unidad="s", decimales=3):
    return "no llega" if valor is None else f"{valor:.{decimales}f} {unidad}"


def analizar_pid(prueba, mostrar, ruta_modelo=None, zona_muerta=None):
    print("\n=== PID EN LAZO CERRADO ===")
    c = prueba.config
    print(f"Kp = {c.get('kp')}, Ki = {c.get('ki')}, Kd = {c.get('kd')}, "
          f"max_output = {c.get('max_output')}, pwm_max = {c.get('pwm_max')}")
    print(f"reset_within_threshold = {int(c.get('reset_within_threshold', 0))} "
          f"(umbral {c.get('error_threshold', 0)} RPS), fix_clamp = {int(c.get('fix_clamp', 0))}, "
          f"fix_reset = {int(c.get('fix_reset', 0))}")
    fin = prueba.mensaje("# FIN")
    if fin:
        print(f"La prueba terminó por: {fin.get('motivo')}   (resets del PID: "
              f"{fin.get('resets_pid', 0):.0f})")
        if fin.get("motivo") != "fin":
            print("  ¡OJO! No terminó normal; las métricas pueden no servir.")

    real = {"t": prueba.t, "speed": prueba.datos["rps_medida"], "pwm": prueba.datos["pwm"]}
    pedazos = tramos(prueba)
    if not pedazos:
        raise ValueError("No hay ningún tramo con target distinto de 0.")

    # --- Predicción del simulador con K, τ, θ medidos ---
    modelo, ruta = leer_modelo(ruta_modelo)
    if modelo:
        K, tau, theta = modelo["K"], modelo["tau"], modelo["theta"]
        origen = f"medidos ({ruta.name})"
    else:
        K, tau, theta = sim.PLANT_GAIN, sim.PLANT_TAU, 0.0
        origen = "los SUPUESTOS del simulador (todavía no hay escalón medido)"
    if zona_muerta is None:
        zona_muerta = float((modelo or {}).get("zona_muerta_pwm", 0.0))
    pwm_max = int(prueba.cfg("pwm_max", 180))
    horario = [(0.0, 0.0)]
    r = prueba.datos["target_rps"]
    for k in range(1, len(r)):
        if r[k] != r[k - 1]:
            horario.append((float(prueba.t[k]), float(r[k])))
    ganancias = (prueba.cfg("kp"), prueba.cfg("ki"), prueba.cfg("kd"))
    pred = predecir(K, tau, theta, ganancias, horario, float(prueba.t[-1]) + TS,
                    config_pid_de(prueba), pwm_max, zona_muerta)
    print(f"Simulador con K = {K:.4f}, τ = {tau:.3f} s, θ = {theta * 1000:.0f} ms, "
          f"zona muerta = {zona_muerta:.0f}: {origen}")

    # --- Métricas ---
    for t0, t1, target in pedazos:
        mr = metricas(real, t0, t1, target)
        ms = metricas(pred, t0, t1, target)
        print(f"\nEscalón {mr['y0']:.2f} → {target:.2f} RPS (desde t = {t0:.2f} s)")
        avisar_si_inalcanzable(target, K, pwm_max, "  ")
        print(f"  {'':<30}{'Real':>14}{'Simulador':>14}")
        filas = [
            ("Sobrepaso", f"{mr['overshoot_pct']:.1f} %", f"{ms['overshoot_pct']:.1f} %"),
            ("Tiempo de subida (10-90 %)", _fmt(mr["rise_time"]), _fmt(ms["rise_time"])),
            ("Tiempo de establec. (2 %)", _fmt(mr["settling_time"]), _fmt(ms["settling_time"])),
            ("Error en estado estable", f"{mr['ss_error']:+.3f} RPS", f"{ms['ss_error']:+.3f} RPS"),
            ("IAE", f"{mr['iae']:.3f} RPS·s", f"{ms['iae']:.3f} RPS·s"),
            ("Variación total del PWM", f"{mr['tv_pwm']:.0f}", f"{ms['tv_pwm']:.0f}"),
            ("PWM máximo", f"{mr['pwm_max']:.0f}", f"{ms['pwm_max']:.0f}"),
            ("Rizado pico a pico (final)", f"{mr['ripple_pp']:.3f} RPS", f"{ms['ripple_pp']:.3f} RPS"),
        ]
        for nombre, a, b in filas:
            print(f"  {nombre:<30}{a:>14}{b:>14}")
        if mr["ripple_pp"] > mr["band"]:
            print(f"  Nota: la banda de ±2 % mide ±{mr['band']:.3f} RPS y el rizado de la medición es "
                  f"de {mr['ripple_pp']:.3f} RPS pico a pico, o sea que ocupa buena parte de la banda. "
                  f"El tiempo de establecimiento depende del ruido del encoder, no solo del PID.")

    # --- Gráfica ---
    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(9, 8.4), sharex=True, facecolor=SURFACE,
                                        gridspec_kw=dict(height_ratios=[3, 1.6, 1.6]))
    t = prueba.t
    _estilo(ax1)
    ax1.step(t, r, where="post", color=INK, linewidth=1.2, linestyle=(0, (4, 3)), label="Target")
    ax1.plot(t, prueba.datos["rps_medida"], color=C_REAL, linewidth=1.6, label="Real (medida)")
    ax1.plot(pred["t"], pred["speed"], color=C_SIM, linewidth=1.6, label="Simulador")
    ax1.set_ylabel("Velocidad (RPS)", fontsize=9.5, color=INK_2)
    _leyenda(ax1, "lower right")

    _estilo(ax2)
    ax2.axhline(pwm_max, color=INK_2, linewidth=1.0, linestyle=(0, (2, 2)))
    ax2.text(0.995, pwm_max, f"pwm_max {pwm_max} ", ha="right", va="bottom",
             transform=ax2.get_yaxis_transform(), fontsize=8.5, color=INK_2)
    ax2.step(t, prueba.datos["pwm"], where="post", color=C_REAL, linewidth=1.6, label="PWM real")
    ax2.step(pred["t"], pred["pwm"], where="post", color=C_SIM, linewidth=1.6,
             label="PWM simulador")
    ax2.set_ylabel("PWM", fontsize=9.5, color=INK_2)
    _leyenda(ax2, "lower right")

    _estilo(ax3)
    ax3.step(t, prueba.datos["p"], where="post", color=C_P_TERM, linewidth=1.6, label="Término P")
    ax3.step(t, prueba.datos["i"], where="post", color=C_I_TERM, linewidth=1.6, label="Término I")
    ax3.set_ylabel("Términos (real)", fontsize=9.5, color=INK_2)
    ax3.set_xlabel("Tiempo (s)", fontsize=9.5, color=INK_2)
    _leyenda(ax3, "upper right")

    titulo = " → ".join(f"{p[2]:g}" for p in pedazos)
    _titulo(fig, f"PID de velocidad: escalones 0 → {titulo} RPS",
            f"Kp = {prueba.cfg('kp'):g}  ·  Ki = {prueba.cfg('ki'):g}  ·  Kd = {prueba.cfg('kd'):g}"
            f"  ·  simulador con K = {K:.4f}, τ = {tau * 1000:.0f} ms, θ = {theta * 1000:.0f} ms")
    _terminar_figura(fig, prueba.ruta.with_suffix(".png"), mostrar)
    return pred


# ============================================================================
# 3) Zona muerta y 4) vueltas
# ============================================================================

def analizar_zona(prueba, mostrar, ruta_modelo=None):
    print("\n=== ZONA MUERTA ===")
    arranque = prueba.mensaje("# ZONA arranque_pwm")
    paro = prueba.mensaje("# ZONA paro_pwm")
    fin = prueba.mensaje("# FIN") or {}
    if arranque:
        print(f"Empieza a girar con PWM = {arranque['arranque_pwm']:.0f}")
    else:
        print(f"No arrancó (la prueba terminó por: {fin.get('motivo', '?')}).")
    if paro:
        print(f"Ya girando, se sostiene hasta PWM = {paro['ultimo_girando']:.0f} y se para "
              f"con {paro['paro_pwm']:.0f}")
    if arranque:
        cambios = dict(zona_muerta_pwm=arranque["arranque_pwm"], csv_zona=str(prueba.ruta))
        if paro:
            cambios["zona_sostiene_pwm"] = paro["ultimo_girando"]
        ruta = guardar_modelo(cambios, ruta_modelo)
        print(f"Guardado en {ruta}.")
        print("Para el PID: por debajo de este PWM el motor no se mueve, así que con targets "
              "muy chicos el integral tiene que \"cargar\" hasta ahí antes de que pase algo.")

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9, 5.8), sharex=True, facecolor=SURFACE)
    t = prueba.t
    _estilo(ax1)
    ax1.plot(t, prueba.datos["rps_medida"], color=C_REAL, linewidth=1.6)
    ax1.set_ylabel("Velocidad (RPS)", fontsize=9.5, color=INK_2)
    _estilo(ax2)
    ax2.step(t, prueba.datos["pwm"], where="post", color=INK, linewidth=1.6)
    if arranque:
        ax2.axhline(arranque["arranque_pwm"], color=C_SIM, linewidth=1.0, linestyle=(0, (2, 2)))
        ax2.text(0.005, arranque["arranque_pwm"], f" arranca con {arranque['arranque_pwm']:.0f}",
                 va="bottom", transform=ax2.get_yaxis_transform(), fontsize=8.5, color=INK_2)
    ax2.set_ylabel("PWM", fontsize=9.5, color=INK_2)
    ax2.set_xlabel("Tiempo (s)", fontsize=9.5, color=INK_2)
    sub = (f"Arranca con PWM {arranque['arranque_pwm']:.0f}" if arranque else "No arrancó")
    if paro:
        sub += f"  ·  se sostiene hasta {paro['ultimo_girando']:.0f}"
    _titulo(fig, "Barrido de zona muerta", sub)
    _terminar_figura(fig, prueba.ruta.with_suffix(".png"), mostrar)


def analizar_vueltas(prueba, vueltas_reales=None):
    print("\n=== VUELTAS (revisar pulsos por vuelta) ===")
    v = prueba.mensaje("# VUELTAS")
    if not v:
        fin = prueba.mensaje("# FIN") or {}
        print(f"No llegó a la meta (terminó por: {fin.get('motivo', '?')}).")
        return
    pedidas, pulsos, ppr = v["vueltas_pedidas"], v["pulsos"], v["ppr"]
    print(f"Contó {pulsos:.0f} pulsos (meta {v['meta']:.0f}) con ppr = {ppr:g}.")
    print(f"Si la rueda dio exactamente {pedidas:g} vueltas, el ppr está bien.")
    print(f"  Si en realidad dio N vueltas, el ppr real es {pulsos:.0f} / N.")
    print(f"  Referencias: con 294 hubiera dado {pulsos / 294:.2f} vueltas; "
          f"con 826, {pulsos / 826:.2f}.")
    if vueltas_reales:
        print(f"Con {vueltas_reales:g} vueltas reales → ppr = {pulsos / vueltas_reales:.1f}")


# ============================================================================
# Entrada principal
# ============================================================================

def analizar_archivo(ruta, mostrar=True, tau_cl=None, ruta_modelo=None,
                     zona_muerta=None, vueltas_reales=None, target=6.0):
    prueba = Prueba(ruta)
    tau_cl = sim.DESIRED_TAU_CL if tau_cl is None else tau_cl
    print(f"Archivo: {prueba.ruta}")
    print(f"Simulador: {sim.RUTA}")
    if prueba.modo == "escalon":
        return analizar_escalon(prueba, mostrar, tau_cl, ruta_modelo, target)
    if prueba.modo == "pid":
        return analizar_pid(prueba, mostrar, ruta_modelo, zona_muerta)
    if prueba.modo == "zona":
        return analizar_zona(prueba, mostrar, ruta_modelo)
    if prueba.modo == "vueltas":
        return analizar_vueltas(prueba, vueltas_reales)
    raise ValueError(f"No sé analizar el modo '{prueba.modo}'")
