"""Genera CSV de ejemplo con TU simulador y los analiza, sin placa conectada.

Sirve para comprobar que el análisis funciona antes de tener el motor.
Los CSV salen en el mismo formato que el firmware de prueba, y se guardan en
tools/ejemplos/ (no en datos/, para no mezclarlos con mediciones reales).

El "motor de verdad" del ejemplo es tu MotorPlant con la zona muerta y la
fricción de REALISTIC_PLANT, alimentado a 7.4 V (la batería de la PCB) en vez
de 6 V, más un retardo de 15 ms. Encima imitamos cómo mide
el firmware: encoder ×1 leído cada 10 ms, filtro exponencial de 0.3 y control
cada 25 ms. Así el análisis tiene que lidiar con lo mismo que en el robot.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

CARPETA_TOOLS = Path(__file__).resolve().parent
sys.path.insert(0, str(CARPETA_TOOLS))

import control_vsss2.test_pid_motor.tools.analisis as analisis  # noqa: E402

sim = analisis.sim

CARPETA = CARPETA_TOOLS / "ejemplos"
MODELO = CARPETA / "modelo_ejemplo.json"

# El motor del ejemplo (lo que en la vida real no conocemos y queremos medir).
# Con 7.4 V en vez de 6 V, el motor da más RPS por cada unidad de PWM.
VOLTAJE = 7.4
PLANTA = dict(gain=sim.PLANT_GAIN * VOLTAJE / sim.MOTOR_RATED_V, tau=sim.PLANT_TAU,
              deadzone_pwm=sim.REALISTIC_PLANT["deadzone_pwm"],
              friction_pwm=sim.REALISTIC_PLANT["friction_pwm"])
RETARDO_S = 0.015

# Lo mismo que trae config.h del firmware.
PPR = 294.0
ALFA = 0.3
PWM_MAX = 180
ANTES_MS, DESPUES_MS = 300, 500
PASO_MS = 5   # la física avanza de 5 en 5 ms (10 y 25 son múltiplos)


class FirmwareSimulado:
    """Imita el loop() del firmware de prueba con tu MotorPlant como motor."""

    def __init__(self):
        self.planta = sim.MotorPlant(**PLANTA)
        self.cola = [0] * round(RETARDO_S * 1000 / PASO_MS)   # el retardo del motor
        self.pwm = 0
        self.direccion = 1
        self.rps = 0.0              # lo que ve el PID (filtrado)
        self.distancia = 0.0        # vueltas recorridas, sin signo (un canal ×1)
        self.cuenta_anterior = 0
        self.pulsos_ciclo = 0
        self.pulsos_totales = 0
        self.lineas = []

    def aplicar(self, pwm):
        """Motor::set_pwm(): límite, signo para el encoder y PWM al motor."""
        self.direccion = 1 if pwm >= 0 else -1
        self.pwm = max(-PWM_MAX, min(PWM_MAX, int(pwm)))

    def _encoder(self, dt):
        """Encoder::update(): pulsos enteros de la ventana + filtro."""
        cuenta = math.floor(self.distancia * PPR)
        pulsos = cuenta - self.cuenta_anterior
        self.cuenta_anterior = cuenta
        cruda = pulsos / (PPR * dt) * self.direccion
        self.rps = ALFA * cruda + (1 - ALFA) * self.rps
        self.pulsos_ciclo += pulsos
        self.pulsos_totales += pulsos

    def correr(self, modo, control, config, max_ms=60000):
        """control(t_ms) regresa (target, p, i, d) o None cuando la prueba termina."""
        self.lineas += [config, "# EJEMPLO generado con el simulador, NO es una medición real",
                        f"# INICIO modo={modo}",
                        "tiempo_ms,modo,target_rps,pulsos,rps_medida,pwm,p,i,d"]
        for paso in range(max_ms // PASO_MS):
            t = paso * PASO_MS
            if t > 0 and t % 10 == 0:
                self._encoder(0.010)
            if t % 25 == 0:
                fila = control(t)
                if fila is None:
                    break
                target, p, i, d = fila
                self.lineas.append(f"{t},{modo},{target:.3f},{self.pulsos_ciclo},{self.rps:.4f},"
                                   f"{self.pwm},{p:.2f},{i:.2f},{d:.2f}")
                self.pulsos_ciclo = 0
            self.cola.append(self.pwm)
            u = self.cola.pop(0)
            antes = self.planta.position
            self.planta.step(u, PASO_MS / 1000.0)
            self.distancia += abs(self.planta.position - antes)
        self.aplicar(0)

    def terminar(self, modo, resets=0):
        self.lineas.append(f"# FIN modo={modo} motivo=fin pulsos_totales={self.pulsos_totales} "
                           f"resets_pid={resets}")


def linea_config(kp=28.9, ki=115.5, kd=0.0, max_output=PWM_MAX, reset=0, umbral=0.0,
                 fix_clamp=0, fix_reset=0):
    return (f"# CONFIG rueda=A ppr={PPR:.1f} alpha={ALFA:.3f} pwm_max={PWM_MAX} kp={kp:.4f} "
            f"ki={ki:.4f} kd={kd:.4f} max_output={max_output:.1f} min_output=0.0 "
            f"error_threshold={umbral:.4f} reset_within_threshold={reset} one_direction_only=1 "
            f"fix_clamp={fix_clamp} fix_reset={fix_reset} periodo_ms=25 periodo_encoder_ms=10 "
            f"watchdog_ms=2000 pwm_trabado=100 voltaje=7.4")


def ejemplo_escalon(pwm=150, ms=3000):
    fw = FirmwareSimulado()

    def control(t):
        if t < ANTES_MS:
            fw.aplicar(0)
        elif t < ANTES_MS + ms:
            fw.aplicar(pwm)
        elif t < ANTES_MS + ms + DESPUES_MS:
            fw.aplicar(0)
        else:
            return None
        return 0.0, 0.0, 0.0, 0.0

    fw.correr("escalon", control, linea_config())
    fw.terminar("escalon")
    return fw.lineas


def ejemplo_zona(paso=2, ms_paso=200):
    """La misma máquina de estados que pasoZona() del firmware."""
    fw = FirmwareSimulado()
    z = dict(pwm=paso, fase=0, t_cambio=0, pulsos=0)

    def control(t):
        en_paso = t - z["t_cambio"]
        if z["fase"] != 2 or en_paso >= ms_paso // 2:   # en la bajada, solo la 2.ª mitad
            z["pulsos"] += fw.pulsos_ciclo
        if z["fase"] == 1:
            if en_paso >= 500:
                z.update(fase=2, t_cambio=t, pulsos=0)
            fw.aplicar(z["pwm"])
            return 0.0, 0.0, 0.0, 0.0
        if en_paso < ms_paso:
            fw.aplicar(z["pwm"])
            return 0.0, 0.0, 0.0, 0.0
        gira = z["pulsos"] >= 3
        if z["fase"] == 0:
            if gira:
                fw.lineas.append(f"# ZONA arranque_pwm={z['pwm']}")
                z["fase"] = 1
            else:
                z["pwm"] += paso
        else:
            if not gira:
                fw.lineas.append(f"# ZONA paro_pwm={z['pwm']} ultimo_girando={z['pwm'] + paso}")
                return None
            z["pwm"] -= paso
        z.update(t_cambio=t, pulsos=0)
        fw.aplicar(z["pwm"])
        return 0.0, 0.0, 0.0, 0.0

    fw.correr("zona", control, linea_config())
    fw.terminar("zona")
    return fw.lineas


def ejemplo_pid(kp=28.9, ki=115.5, kd=0.0, t1=6.0, t2=3.0, ms1=3000, ms2=3000):
    """Lazo cerrado con tu PIDController, tal cual (con el error 1 sin corregir)."""
    fw = FirmwareSimulado()
    pid = sim.PIDController(kp, ki, kd, max_output=PWM_MAX, one_direction_only=True)
    resets = [0]

    def control(t):
        fin1 = ANTES_MS + ms1
        fin2 = fin1 + ms2
        if t < ANTES_MS:
            target = 0.0
        elif t < fin1:
            target = t1
        elif t < fin2:
            target = t2
        elif t < fin2 + DESPUES_MS:
            target = 0.0
        else:
            return None
        # Motor::move()
        if abs(target) <= 0.01:
            fw.aplicar(0)
            pid.reset()
            return target, 0.0, 0.0, 0.0
        pid.accept_type = target > 0
        salida = pid.update(target, fw.rps, t)
        if pid.was_reset:
            resets[0] += 1
            fw.aplicar(0)
            return target, 0.0, 0.0, 0.0
        fw.aplicar(math.trunc(max(-32000, min(32000, salida))))
        return target, pid.p_term, pid.i_term, pid.d_term

    fw.correr("pid", control, linea_config(kp, ki, kd))
    fw.terminar("pid", resets[0])
    return fw.lineas


def main(mostrar=False):
    CARPETA.mkdir(parents=True, exist_ok=True)
    if MODELO.exists():
        MODELO.unlink()   # empezamos de cero

    archivos = {
        "escalon": ejemplo_escalon(),
        "zona": ejemplo_zona(),
        "pid": ejemplo_pid(),
    }
    rutas = {}
    for nombre, lineas in archivos.items():
        ruta = CARPETA / f"ejemplo_{nombre}.csv"
        ruta.write_text("\n".join(lineas) + "\n", encoding="utf-8")
        rutas[nombre] = ruta
        print(f"Generado: {ruta}")

    print("\n" + "=" * 78)
    print("Valores VERDADEROS del motor del ejemplo (para comparar con lo que mide el análisis):")
    k_secante = PLANTA["gain"] * (150 - PLANTA["friction_pwm"]) / 150
    print(f"  K = {PLANTA['gain']:.4f} RPS/PWM (a {VOLTAJE:g} V), pero con fricción de "
          f"{PLANTA['friction_pwm']:.0f} PWM, a PWM 150 el K promedio es {k_secante:.4f}")
    print(f"  τ = {PLANTA['tau']:.3f} s, retardo = {RETARDO_S * 1000:.0f} ms "
          f"(+ el filtro del encoder, que agrega retardo y suaviza)")
    print(f"  zona muerta = {PLANTA['deadzone_pwm']:.0f} PWM")
    print("=" * 78)

    for nombre in ("escalon", "zona", "pid"):
        print()
        analisis.analizar_archivo(rutas[nombre], mostrar=mostrar, ruta_modelo=MODELO)


if __name__ == "__main__":
    main(mostrar="--mostrar" in sys.argv)
