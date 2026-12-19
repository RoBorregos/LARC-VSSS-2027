// comandos.cpp

#include "comandos.h"

#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstring>

#include "autonomo.h"
#include "config.h"
#include "control/cinematica.h"
#ifdef BOARD_MEGA
#include "imu_avr.h"
#endif
#include "pruebas.h"
#include "telemetria.h"

using namespace control;

namespace commands {

namespace {

bool streq(const char* a, const char* b) { return a != nullptr && strcmp(a, b) == 0; }

bool readFloat(const char* s, float& out) {
  if (s == nullptr) return false;
  char* endp = nullptr;
  out = strtof(s, &endp);
  return endp != s && *endp == '\0' && std::isfinite(out);
}

bool readInt(const char* s, long& out) {
  if (s == nullptr) return false;
  char* endp = nullptr;
  out = strtol(s, &endp, 10);
  return endp != s && *endp == '\0';
}

bool readFlag(const char* s, bool& out) {
  long v;
  if (!readInt(s, v) || (v != 0 && v != 1)) return false;
  out = (v == 1);
  return true;
}

bool readWheel(const char* s, int& out) {
  long v;
  if (!readInt(s, v) || v < 0 || v >= NUM_WHEELS) return false;
  out = static_cast<int>(v);
  return true;
}

// The message must be a literal: on the Mega it stays in flash (see TELEMETRY_TEXT).
#define ERROR_MSG(msg) TELEMETRY_TEXT("# ERROR " msg "\n")

// The PID settings apply to the three wheels at once.
template <typename F>
void forEachPID(TestRunner& p, F f) {
  for (int i = 0; i < NUM_WHEELS; ++i) f(p.wheel(i).pid.params);
}

// From the simulation: below ~0.8 RPS the ripple goes over 10 % (it still turns
// from ~0.3 RPS). I only warn, I don't block.
void warnLowSpeed(const float rps[NUM_WHEELS]) {
  for (int i = 0; i < NUM_WHEELS; ++i) {
    const float a = std::fabs(rps[i]);
    if (a > 0.01f && a < 0.8f) {
      TELEMETRY_TEXT("# AVISO rueda %s a %.2f RPS: abajo de ~0.8 RPS la simulacion da "
                        "rizado > 10 %%\n",
                        WHEEL_PINS[i].name, static_cast<double>(rps[i]));
    }
  }
}

}  // namespace

void printHelp() {
  TELEMETRY_TEXT(
      "# --- Pruebas de UNA rueda (solo en PARO; usan 'ruedaprueba') ---\n"
      "#  escalon <pwm> [ms]          lazo abierto: PWM fijo (ej. escalon 150)\n"
      "#  zona [paso] [ms]            barrido para encontrar el PWM minimo de arranque\n"
      "#  pid <t1> [t2] [ms1] [ms2]   lazo cerrado: target t1 y luego t2, en RPS (ej. pid 6 3)\n"
      "#  vueltas <n> [pwm]           gira hasta contar n vueltas (para revisar el ppr)\n");
  TELEMETRY_TEXT(
      "# --- Pruebas de TRES ruedas ---\n"
      "#  rueda <i> <rps> [ms]        mueve solo la rueda i (0=A izq, 1=B atras, 2=C der)\n"
      "#  omni <vx> <vy> <w> [ms]     velocidad del robot: m/s, m/s, rad/s (x = frente)\n"
      "#  secuencia                   adelante, atras, lados, diagonal, giros y saturacion\n"
      "#  cine [vx vy w]              calcula la cinematica sin mover nada\n"
      "#  alto | stop | s             PWM = 0 inmediatamente\n");
  TELEMETRY_TEXT(
      "# --- PID (se aplica a las tres ruedas) ---\n"
      "#  kp <v> | ki <v> | kd <v> | ganancias <kp> <ki> <kd>   (kd = 0 por defecto)\n"
      "#  maxout <v>    max_output (0 = sin limite, como el robot)\n"
      "#  antiwindup 0|1  1 = max_output sigue a pwm_max; 0 = sin limite\n"
      "#  minout <v> | umbral <v> | reset 0|1 | unadir 0|1\n"
      "#  fixclamp 0|1 | fixreset 0|1 | fixunadir 0|1\n"
      "#  robot         la configuracion que hoy usa el robot (max_output = 0)\n"
      "#  defecto       regresa todo a config.h (menos el voltaje medido)\n");
  TELEMETRY_TEXT(
      "# --- Hardware y seguridad ---\n"
      "#  encoder x1|x2|x2d|x4   freno 0|1   despues <ms>\n"
      "#  periodo <ms>   periodo del PID, de 2 a 50 (por defecto 25); lo valida con 'tiempos'\n"
      "#  tiempos [reset]  cuanto tarda el ciclo (encoder + PID + driver): promedio, max, jitter, overruns\n"
      "#  velocidad conteo | ventana [ms] | tiempo   como se mide la velocidad (por defecto conteo)\n"
      "#  decimar <n>    manda 1 renglon de cada n por serie (por defecto 1)\n"
      "#  bateria <V>   compensar 0|1   vnom <V>   vpiso <V>\n"
      "#  trabado <ms>  trabadoaccion apagar|limitar  trabadopwm <v>\n"
      "#  pwmmax <v>  ppr <v>  alpha <v>  watchdog <ms>  omnimax <rps>\n"
      "#  ruedaprueba <i>  invertir <i> 0|1  encinvertir <i> 0|1\n"
      "#  signocero 0|1  pasocero 0|1  config  ping  ayuda\n");
#if AUTONOMO_DISPONIBLE
  TELEMETRY_TEXT(
      "# --- Modo autonomo (sin computadora) ---\n"
      "#  auto <prueba> [parametros]  guarda la prueba y los ajustes actuales (EEPROM en la Mega, LittleFS en las ESP32)\n"
      "#                              (ej. auto pid 6 3 1500 1500). Sin USB, 5 s despues de encender\n"
      "#                              corre UNA vez y se apaga\n"
      "#  auto off | auto estado      desactiva / muestra lo guardado\n"
      "#  volcar                      manda lo que registro la prueba autonoma, en CSV\n");
#endif
#ifdef BOARD_MEGA
  TELEMETRY_TEXT("#  imu                         escanea el I2C y muestra la MPU-6050 unos segundos\n");
#endif
}

// "tiempos": how long the control cycle takes on this board (see medicion_ciclo.h).
void printTiming(TestRunner& p, bool reset) {
  CycleTiming& tm = p.timing();
  if (reset) {
    tm.reset();
    TELEMETRY_TEXT("# OK tiempos reiniciados\n");
    return;
  }
  const Settings& st = p.settings();
  TELEMETRY_TEXT("# TIEMPOS periodo_ms=%lu periodo_encoder_ms=%lu muestras=%lu "
                    "(se mide solo mientras corre una prueba)\n",
                    static_cast<unsigned long>(st.period_ms),
                    static_cast<unsigned long>(p.encoderPeriodMs()),
                    static_cast<unsigned long>(tm.samples()));
  if (tm.samples() == 0) {
    TELEMETRY_TEXT("# TIEMPOS sin mediciones: corre una prueba (ej. 'pid 3') y escribe 'tiempos' otra vez\n");
    return;
  }
  TELEMETRY_TEXT("# TIEMPOS encoder_us promedio=%lu max=%lu | control_us promedio=%lu max=%lu | "
                    "ciclo_us promedio=%lu max=%lu\n",
                    static_cast<unsigned long>(tm.enc_us.mean()), static_cast<unsigned long>(tm.enc_us.peak()),
                    static_cast<unsigned long>(tm.ctl_us.mean()), static_cast<unsigned long>(tm.ctl_us.peak()),
                    static_cast<unsigned long>(tm.cycle_us.mean()), static_cast<unsigned long>(tm.cycle_us.peak()));
  // Share of the time the loop spends in the control work (encoder + control cycles).
  const double busy_us = static_cast<double>(tm.enc_us.mean()) * tm.enc_us.count() +
                           static_cast<double>(tm.ctl_us.mean()) * tm.ctl_us.count();
  const double span_us = static_cast<double>(tm.ctl_us.count()) * st.period_ms * 1000.0;
  TELEMETRY_TEXT("# TIEMPOS jitter_us medio=%lu max=%lu | overruns=%lu (trabajo>periodo=%lu "
                    "inicio_tarde=%lu) | cpu_control=%.1f%%\n",
                    static_cast<unsigned long>(tm.jitterMeanUs()), static_cast<unsigned long>(tm.jitterMaxUs()),
                    static_cast<unsigned long>(tm.overruns()), static_cast<unsigned long>(tm.overrunsWork()),
                    static_cast<unsigned long>(tm.overrunsLate()),
                    span_us > 0.0 ? 100.0 * busy_us / span_us : 0.0);
  TELEMETRY_TEXT("# TIEMPOS peor_caso_us=%lu telemetria_us max=%lu | renglones hechos=%lu enviados=%lu "
                    "perdidos=%lu | periodo_minimo_ms=%lu (margen x%.1f)\n",
                    static_cast<unsigned long>(tm.worstCycleUs()),
                    static_cast<unsigned long>(tm.pump_us.peak()), static_cast<unsigned long>(p.rowsMade()),
                    static_cast<unsigned long>(p.rowsSent()),
                    static_cast<unsigned long>(telemetry::droppedTotal()),
                    static_cast<unsigned long>(tm.minPeriodMs()), static_cast<double>(PERIOD_HEADROOM));
}

void process(char* text, TestRunner& p) {
  for (char* c = text; *c; ++c) *c = static_cast<char>(tolower(static_cast<unsigned char>(*c)));

  char* cmd = strtok(text, " \t");
  if (cmd == nullptr) return;
  char* a1 = strtok(nullptr, " \t");
  char* a2 = strtok(nullptr, " \t");
  char* a3 = strtok(nullptr, " \t");
  char* a4 = strtok(nullptr, " \t");

  Settings& config = p.settings();

  // --- Always accepted ---
  if (streq(cmd, "ping")) return;   // only keeps the watchdog alive
  if (streq(cmd, "alto") || streq(cmd, "stop") || streq(cmd, "s") || streq(cmd, "paro")) {
    p.stop("alto");
    TELEMETRY_TEXT("# OK alto\n");
    return;
  }
  if (streq(cmd, "config")) { p.printConfig(); return; }
  if (streq(cmd, "tiempos")) { printTiming(p, streq(a1, "reset")); return; }
  if (streq(cmd, "ayuda") || streq(cmd, "?") || streq(cmd, "help")) { printHelp(); return; }
  if (streq(cmd, "cine")) {
    char buf[TEXT_MAX];
    float vx, vy, w;
    if (a1 == nullptr) {
      formatKinInfo(buf, sizeof(buf), p.kinematics(), rpmToRadS(ROBOT_PY_MAX_RPM));
      TELEMETRY_TEXT("%s", buf);
      formatKinInfo(buf, sizeof(buf), p.kinematics(), p.omniMaxRadS());
      TELEMETRY_TEXT("%s", buf);
      return;
    }
    if (!readFloat(a1, vx) || !readFloat(a2, vy) || !readFloat(a3, w)) {
      ERROR_MSG("uso: cine <vx> <vy> <w>  (m/s, m/s, rad/s)");
      return;
    }
    // Saturated with robot.py's MAX_RPM, to compare against robot.py one to one.
    formatKin(buf, sizeof(buf), p.kinematics(), RobotVel{vx, vy, w},
                  rpmToRadS(ROBOT_PY_MAX_RPM));
    TELEMETRY_TEXT("%s", buf);
    return;
  }

  // --- The rest, only with the motors stopped ---
  if (p.running()) {
    ERROR_MSG("hay una prueba corriendo; manda 'alto' primero");
    return;
  }

  float f;
  long n;
  bool b;
  int i;

  // ======================== Tests ========================
  if (streq(cmd, "escalon")) {
    if (!readInt(a1, n) || n == 0 || labs(n) > config.pwm_max) {
      TELEMETRY_TEXT("# ERROR uso: escalon <pwm> [ms], con 0 < |pwm| <= %d\n", config.pwm_max);
      return;
    }
    long ms = OPEN_STEP_MS_DEFAULT;
    if (a2 && (!readInt(a2, ms) || ms < 100 || ms > 10000)) { ERROR_MSG("ms entre 100 y 10000"); return; }
    TELEMETRY_TEXT("# OK escalon pwm=%ld ms=%ld\n", n, ms);
    p.openStep(static_cast<int>(n), static_cast<uint32_t>(ms));

  } else if (streq(cmd, "zona")) {
    long step = DEAD_ZONE_STEP_DEFAULT, ms = DEAD_ZONE_MS_DEFAULT;
    if (a1 && (!readInt(a1, step) || step < 1 || step > 20)) { ERROR_MSG("paso entre 1 y 20"); return; }
    if (a2 && (!readInt(a2, ms) || ms < 50 || ms > 2000)) { ERROR_MSG("ms entre 50 y 2000"); return; }
    TELEMETRY_TEXT("# OK zona paso=%ld ms=%ld\n", step, ms);
    p.dead_zone(static_cast<int>(step), static_cast<uint32_t>(ms));

  } else if (streq(cmd, "pid")) {
    float t1, t2 = 0.0f;
    long ms1 = PID_MS_DEFAULT, ms2 = PID_MS_DEFAULT;
    if (!readFloat(a1, t1) || std::fabs(t1) < 0.05f || std::fabs(t1) > 20.0f) {
      ERROR_MSG("uso: pid <t1> [t2] [ms1] [ms2], targets en RPS (0.05 a 20)");
      return;
    }
    if (a2 && (!readFloat(a2, t2) || std::fabs(t2) > 20.0f)) { ERROR_MSG("t2 entre -20 y 20 RPS"); return; }
    if (a3 && (!readInt(a3, ms1) || ms1 < 200 || ms1 > 10000)) { ERROR_MSG("ms1 entre 200 y 10000"); return; }
    if (a4 && (!readInt(a4, ms2) || ms2 < 200 || ms2 > 10000)) { ERROR_MSG("ms2 entre 200 y 10000"); return; }
    if (a2 == nullptr) ms2 = 0;   // no second target
    TELEMETRY_TEXT("# OK pid t1=%.3f t2=%.3f ms1=%ld ms2=%ld\n", static_cast<double>(t1),
                      static_cast<double>(t2), ms1, ms2);
    if (t1 * t2 < 0.0f && !modeOwnDirection(config.encoder_mode) && config.through_zero) {
      TELEMETRY_TEXT("# AVISO t1 y t2 tienen signo contrario y el encoder es %s: la rueda "
                        "va a pasar por 0 antes de invertir\n",
                        modeName(config.encoder_mode));
    }
    p.pid(t1, t2, static_cast<uint32_t>(ms1), static_cast<uint32_t>(ms2));

  } else if (streq(cmd, "vueltas")) {
    long pwm = TURNS_PWM_DEFAULT;
    if (!readFloat(a1, f) || f < 0.5f || f > 50.0f) { ERROR_MSG("uso: vueltas <n> [pwm], n entre 0.5 y 50"); return; }
    if (a2 && (!readInt(a2, pwm) || pwm == 0 || labs(pwm) > config.pwm_max)) {
      TELEMETRY_TEXT("# ERROR pwm entre 1 y %d\n", config.pwm_max);
      return;
    }
    const long goal = lroundf(f * config.ppr);
    TELEMETRY_TEXT("# OK vueltas n=%.2f pwm=%ld meta=%ld\n", static_cast<double>(f), pwm, goal);
    p.turns(f, static_cast<int>(pwm));

  } else if (streq(cmd, "rueda")) {
    float rps;
    long ms = WHEEL_MS_DEFAULT;
    if (!readWheel(a1, i) || !readFloat(a2, rps) || std::fabs(rps) < 0.05f ||
        std::fabs(rps) > config.omni_max_rps) {
      TELEMETRY_TEXT("# ERROR uso: rueda <0|1|2> <rps> [ms], con 0.05 <= |rps| <= %.2f "
                        "(omnimax)\n",
                        static_cast<double>(config.omni_max_rps));
      return;
    }
    if (a3 && (!readInt(a3, ms) || ms < 200 || ms > 10000)) { ERROR_MSG("ms entre 200 y 10000"); return; }
    TELEMETRY_TEXT("# OK rueda i=%d nombre=%s lugar=%s rps=%.3f ms=%ld\n", i,
                      WHEEL_PINS[i].name, WHEEL_PINS[i].location, static_cast<double>(rps), ms);
    float t[NUM_WHEELS] = {0, 0, 0};
    t[i] = rps;
    warnLowSpeed(t);
    p.oneWheel(i, rps, static_cast<uint32_t>(ms));

  } else if (streq(cmd, "omni")) {
    float vx, vy, w;
    long ms = OMNI_MS_DEFAULT;
    if (!readFloat(a1, vx) || !readFloat(a2, vy) || !readFloat(a3, w)) {
      ERROR_MSG("uso: omni <vx> <vy> <w> [ms]  (m/s, m/s, rad/s; x = frente, w + = antihorario)");
      return;
    }
    if (std::fabs(vx) > OMNI_V_MAX || std::fabs(vy) > OMNI_V_MAX || std::fabs(w) > OMNI_W_MAX) {
      TELEMETRY_TEXT("# ERROR limites de prueba: |vx|, |vy| <= %.2f m/s y |w| <= %.1f rad/s\n",
                        static_cast<double>(OMNI_V_MAX), static_cast<double>(OMNI_W_MAX));
      return;
    }
    if (vx == 0.0f && vy == 0.0f && w == 0.0f) { ERROR_MSG("pide alguna velocidad distinta de 0"); return; }
    if (a4 && (!readInt(a4, ms) || ms < 200 || ms > 10000)) { ERROR_MSG("ms entre 200 y 10000"); return; }
    float factor = 1.0f;
    const WheelVels r = p.kinematics().inverseSaturated(RobotVel{vx, vy, w}, p.omniMaxRadS(), &factor);
    const float rps[NUM_WHEELS] = {radSToRps(r.w[0]), radSToRps(r.w[1]), radSToRps(r.w[2])};
    TELEMETRY_TEXT("# OK omni vx=%.3f vy=%.3f w=%.3f ms=%ld factor=%.4f rps=%.3f/%.3f/%.3f\n",
                      static_cast<double>(vx), static_cast<double>(vy), static_cast<double>(w), ms,
                      static_cast<double>(factor), static_cast<double>(rps[0]),
                      static_cast<double>(rps[1]), static_cast<double>(rps[2]));
    if (factor < 1.0f) {
      TELEMETRY_TEXT("# AVISO alguna rueda pasaba de %.2f RPS: escalo las tres por %.3f\n",
                        static_cast<double>(radSToRps(p.omniMaxRadS())), static_cast<double>(factor));
    }
    warnLowSpeed(rps);
    p.omni(vx, vy, w, static_cast<uint32_t>(ms));

  } else if (streq(cmd, "secuencia")) {
    const uint32_t total = BEFORE_MS + SEQUENCE_STEPS * (SEQUENCE_STEP_MS + SEQUENCE_PAUSE_MS) +
                           config.after_ms;
    TELEMETRY_TEXT("# OK secuencia pasos=%d duracion_ms=%lu\n", SEQUENCE_STEPS,
                      static_cast<unsigned long>(total));
    p.sequence();

  // ======================== PID ========================
  } else if (streq(cmd, "kp") || streq(cmd, "ki") || streq(cmd, "kd")) {
    if (!readFloat(a1, f) || f < 0.0f) { ERROR_MSG("la ganancia debe ser >= 0"); return; }
    const char c = cmd[1];
    forEachPID(p, [&](PIDParams& q) {
      if (c == 'p') q.kp = f;
      if (c == 'i') q.ki = f;
      if (c == 'd') q.kd = f;
    });
    TELEMETRY_TEXT("# OK %s=%.4f\n", cmd, static_cast<double>(f));
    if (c == 'd' && f > 0.0f) {
      TELEMETRY_TEXT("# AVISO kd > 0: la derivada amplifica el ruido del encoder\n");
    }

  } else if (streq(cmd, "ganancias")) {
    float kp, ki, kd;
    if (!readFloat(a1, kp) || !readFloat(a2, ki) || !readFloat(a3, kd) || kp < 0 || ki < 0 || kd < 0) {
      ERROR_MSG("uso: ganancias <kp> <ki> <kd>");
      return;
    }
    forEachPID(p, [&](PIDParams& q) { q.kp = kp; q.ki = ki; q.kd = kd; });
    TELEMETRY_TEXT("# OK ganancias kp=%.4f ki=%.4f kd=%.4f\n", static_cast<double>(kp),
                      static_cast<double>(ki), static_cast<double>(kd));
    if (kd > 0.0f) TELEMETRY_TEXT("# AVISO kd > 0: la derivada amplifica el ruido del encoder\n");

  } else if (streq(cmd, "maxout")) {
    if (!readFloat(a1, f) || f < 0.0f) { ERROR_MSG("maxout >= 0 (0 = sin limite)"); return; }
    forEachPID(p, [&](PIDParams& q) { q.max_output = f; });
    TELEMETRY_TEXT("# OK max_output=%.1f\n", static_cast<double>(f));
    if (f == 0.0f || f > config.pwm_max) {
      TELEMETRY_TEXT("# AVISO con max_output=%.0f el anti-windup no ve el tope real del PWM (%d)\n",
                        static_cast<double>(f), config.pwm_max);
    }

  } else if (streq(cmd, "antiwindup")) {
    if (!readFlag(a1, b)) { ERROR_MSG("uso: antiwindup 0|1"); return; }
    const float v = b ? static_cast<float>(config.pwm_max) : 0.0f;
    forEachPID(p, [&](PIDParams& q) { q.max_output = v; });
    TELEMETRY_TEXT("# OK antiwindup=%d max_output=%.1f\n", b, static_cast<double>(v));
    if (!b) TELEMETRY_TEXT("# AVISO sin anti-windup (como el robot): tras un choque la simulacion "
                              "da ~40 %% de sobrepaso, contra 6.5 %% con anti-windup\n");

  } else if (streq(cmd, "minout")) {
    if (!readFloat(a1, f) || f < 0.0f) { ERROR_MSG("minout >= 0"); return; }
    forEachPID(p, [&](PIDParams& q) { q.min_output = f; });
    TELEMETRY_TEXT("# OK min_output=%.1f\n", static_cast<double>(f));

  } else if (streq(cmd, "umbral")) {
    if (!readFloat(a1, f) || f < 0.0f) { ERROR_MSG("umbral >= 0 (en RPS)"); return; }
    forEachPID(p, [&](PIDParams& q) { q.error_threshold = f; });
    TELEMETRY_TEXT("# OK error_threshold=%.4f\n", static_cast<double>(f));

  } else if (streq(cmd, "reset") || streq(cmd, "fixclamp") || streq(cmd, "fixreset") || streq(cmd, "unadir") ||
             streq(cmd, "fixunadir")) {
    if (!readFlag(a1, b)) { TELEMETRY_TEXT("# ERROR uso: %s 0|1\n", cmd); return; }
    const char* name = cmd;
    forEachPID(p, [&](PIDParams& q) {
      if (streq(name, "reset")) q.reset_within_threshold = b;
      if (streq(name, "fixclamp")) q.fix_clamp = b;
      if (streq(name, "fixreset")) q.fix_reset = b;
      if (streq(name, "unadir")) q.one_direction_only = b;
      if (streq(name, "fixunadir")) q.fix_one_dir = b;
    });
    TELEMETRY_TEXT("# OK %s=%d\n", cmd, b);
    if (streq(cmd, "reset") && b && p.testWheel().pid.params.error_threshold <= 0.0f) {
      TELEMETRY_TEXT("# AVISO con umbral=0 el reset nunca se dispara; pon por ejemplo 'umbral 0.1'\n");
    }
    if (streq(cmd, "fixunadir") && b && !p.testWheel().pid.params.one_direction_only) {
      TELEMETRY_TEXT("# AVISO fixunadir solo hace algo con 'unadir 1'\n");
    }

  } else if (streq(cmd, "robot")) {
    p.loadRobot();
    TELEMETRY_TEXT("# OK robot kp=%.1f ki=%.1f kd=0 max_output=0\n",
                      static_cast<double>(p.testWheel().pid.params.kp),
                      static_cast<double>(p.testWheel().pid.params.ki));
    TELEMETRY_TEXT("# AVISO el robot usa ppr=826 y PWM hasta 255; aqui sigues con "
                      "el ppr y el pwm_max actuales (cambialos con 'ppr' y 'pwmmax')\n");

  } else if (streq(cmd, "defecto")) {
    p.loadDefaults();
    TELEMETRY_TEXT("# OK defecto\n");

  // ======================== Hardware and safety ========================
  } else if (streq(cmd, "pwmmax")) {
    if (!readInt(a1, n) || n < 1 || n > PWM_MAX_ABSOLUTE) { ERROR_MSG("pwmmax entre 1 y 255"); return; }
    config.pwm_max = static_cast<int>(n);
    // If the anti-windup is on, it follows the new cap.
    forEachPID(p, [&](PIDParams& q) {
      if (q.max_output > 0.0f) q.max_output = static_cast<float>(config.pwm_max);
    });
    p.applySettings();
    TELEMETRY_TEXT("# OK pwm_max=%d max_output=%.1f\n", config.pwm_max,
                      static_cast<double>(p.testWheel().pid.params.max_output));

  } else if (streq(cmd, "ppr")) {
    if (!readFloat(a1, f) || f <= 0.0f) { ERROR_MSG("ppr > 0 (pulsos por vuelta en x1)"); return; }
    config.ppr = f;
    p.applySettings();
    TELEMETRY_TEXT("# OK ppr=%.1f\n", static_cast<double>(f));

  } else if (streq(cmd, "alpha")) {
    if (!readFloat(a1, f) || f <= 0.0f || f > 1.0f) { ERROR_MSG("alpha entre 0 y 1 (1 = sin filtro)"); return; }
    config.alpha = f;
    p.applySettings();
    TELEMETRY_TEXT("# OK alpha=%.3f\n", static_cast<double>(f));

  } else if (streq(cmd, "watchdog")) {
    if (!readInt(a1, n) || n < static_cast<long>(WATCHDOG_MIN_MS) ||
        n > static_cast<long>(WATCHDOG_MAX_MS)) {
      TELEMETRY_TEXT("# ERROR watchdog entre %lu y %lu ms\n",
                        static_cast<unsigned long>(WATCHDOG_MIN_MS),
                        static_cast<unsigned long>(WATCHDOG_MAX_MS));
      return;
    }
    config.watchdog_ms = static_cast<uint32_t>(n);
    p.applySettings();
    TELEMETRY_TEXT("# OK watchdog_ms=%lu\n", static_cast<unsigned long>(config.watchdog_ms));

  } else if (streq(cmd, "encoder")) {
    EncoderMode m;
    if (streq(a1, "x1") || streq(a1, "1")) {
      m = EncoderMode::X1;
    } else if (streq(a1, "x2") || streq(a1, "2")) {
      m = EncoderMode::X2;
    } else if (streq(a1, "x2d") || streq(a1, "2d")) {
      m = EncoderMode::X2D;
    } else if (streq(a1, "x4") || streq(a1, "4")) {
      m = EncoderMode::X4;
    } else {
      ERROR_MSG("uso: encoder x1|x2|x2d|x4  (x2d solo en la Mega, x4 solo en ESP32)");
      return;
    }
    if (!p.setEncoderMode(m)) {
      if (m == EncoderMode::X4) {
        ERROR_MSG("x4 necesita el canal B de las tres ruedas (enc_b en config.h); la Mega no tiene x4, usa x2d");
      } else {
        ERROR_MSG("ese modo no existe en esta placa, o falta el canal B (enc_b en config.h)");
      }
      return;
    }
    TELEMETRY_TEXT("# OK encoder=%s dir=%s\n", modeName(m),
                      modeOwnDirection(m) ? "encoder" : "pwm");
    if (!modeOwnDirection(m)) {
      TELEMETRY_TEXT("# AVISO sin direccion propia: el signo sale del PWM y las reversas "
                        "directas pasan por 0%s\n",
                        config.through_zero ? "" : " (OJO: pasocero esta en 0)");
    }

  } else if (streq(cmd, "periodo")) {
    if (!readInt(a1, n) || n < static_cast<long>(PERIOD_MIN_MS) || n > static_cast<long>(PERIOD_MAX_MS)) {
      ERROR_MSG("uso: periodo <ms>, entre 2 y 50 (por defecto 25)");
      return;
    }
    // The period has to fit what the board really takes ("tiempos"). Before any test has run
    // there is nothing measured: the period is accepted, with a warning.
    const CycleTiming& tm = p.timing();
    if (!tm.fits(static_cast<uint32_t>(n))) {
      TELEMETRY_TEXT("# ERROR periodo %ld ms no cabe: el peor ciclo medido (encoder + control) tarda %lu us "
                        "(+ %lu us de telemetria) y con margen x%.1f pide al menos %lu ms. "
                        "Mira 'tiempos'; 'tiempos reset' borra la medicion\n",
                        n, static_cast<unsigned long>(tm.worstCycleUs()),
                        static_cast<unsigned long>(tm.pump_us.peak()),
                        static_cast<double>(PERIOD_HEADROOM),
                        static_cast<unsigned long>(tm.minPeriodMs()));
      return;
    }
    config.period_ms = static_cast<uint32_t>(n);
    p.applySettings();   // the encoder filter keeps its time constant at the new reading period
    TELEMETRY_TEXT("# OK periodo_ms=%ld periodo_encoder_ms=%lu\n", n,
                      static_cast<unsigned long>(p.encoderPeriodMs()));
    if (tm.samples() == 0) {
      TELEMETRY_TEXT("# AVISO periodo sin medir: corre una prueba y mira 'tiempos' para saber si "
                        "el ciclo cabe (a veces se pierden ciclos y lo dice ahi)\n");
    }
    if (n < 20 && config.encoder_mode == EncoderMode::X1 &&
        config.speed_method == SpeedMethod::Count) {
      TELEMETRY_TEXT("# AVISO periodo %ld con encoder x1 y velocidad conteo: llegan pocos pulsos por "
                        "ciclo y la medida es muy ruidosa. Usa 'encoder x2d' (Mega) o 'x4' (ESP32) y "
                        "'velocidad tiempo' (Mega) o 'velocidad ventana 20'\n", n);
    }

  } else if (streq(cmd, "velocidad")) {
    if (a1 == nullptr) {
      TELEMETRY_TEXT("# OK velocidad=%s ventana_ms=%lu (en uso: %s)\n",
                        speedMethodName(config.speed_method), static_cast<unsigned long>(config.window_ms),
                        speedMethodName(p.testWheel().encoder.activeMethod()));
      return;
    }
    SpeedMethod m;
    if (streq(a1, "conteo")) {
      m = SpeedMethod::Count;
    } else if (streq(a1, "ventana")) {
      m = SpeedMethod::Window;
    } else if (streq(a1, "tiempo")) {
      m = SpeedMethod::Time;
    } else {
      ERROR_MSG("uso: velocidad conteo | velocidad ventana [ms] | velocidad tiempo [ms]");
      return;
    }
    if (a2 != nullptr) {
      if (!readInt(a2, n) || n < 1 || n > 500) { ERROR_MSG("la ventana va de 1 a 500 ms"); return; }
      config.window_ms = static_cast<uint32_t>(n);
    }
    config.speed_method = m;
    p.applySettings();
    TELEMETRY_TEXT("# OK velocidad=%s ventana_ms=%lu\n", speedMethodName(m),
                      static_cast<unsigned long>(config.window_ms));
    if (m == SpeedMethod::Time && p.testWheel().encoder.activeMethod() != SpeedMethod::Time) {
      TELEMETRY_TEXT("# AVISO esta placa no marca el tiempo de cada pulso: uso ventana de %lu ms\n",
                        static_cast<unsigned long>(config.window_ms));
    }

  } else if (streq(cmd, "decimar")) {
    if (!readInt(a1, n) || n < 1 || n > static_cast<long>(DECIMATION_MAX)) {
      ERROR_MSG("uso: decimar <n>, de 1 a 1000 (manda 1 renglon de cada n por serie)");
      return;
    }
    config.decimation = static_cast<uint32_t>(n);
    TELEMETRY_TEXT("# OK decimar=%ld (1 renglon de cada %ld por serie)\n", n, n);

  } else if (streq(cmd, "freno")) {
    if (!readFlag(a1, b)) { ERROR_MSG("uso: freno 0|1"); return; }
    config.stop_mode = b ? StopMode::Brake : StopMode::Coast;
    p.applySettings();
    TELEMETRY_TEXT("# OK freno=%d (%s con PWM 0)\n", b,
                      b ? "IN1=IN2=H, freno en corto" : "IN1=IN2=L, rueda libre");

  } else if (streq(cmd, "despues")) {
    if (!readInt(a1, n) || n < 100 || n > 10000) { ERROR_MSG("despues entre 100 y 10000 ms"); return; }
    config.after_ms = static_cast<uint32_t>(n);
    TELEMETRY_TEXT("# OK despues_ms=%ld\n", n);

  } else if (streq(cmd, "bateria")) {
    if (a1 == nullptr) {
      TELEMETRY_TEXT("# OK vbat=%.2f fuente=%s\n", static_cast<double>(p.battery().voltage()),
                        sourceName(p.battery().source()));
      return;
    }
    if (!readFloat(a1, f) || f < 3.0f || f > 20.0f) { ERROR_MSG("uso: bateria <V>, entre 3 y 20 V"); return; }
    p.battery().setManual(f);
    TELEMETRY_TEXT("# OK vbat=%.2f fuente=manual\n", static_cast<double>(f));

  } else if (streq(cmd, "compensar")) {
    if (!readFlag(a1, b)) { ERROR_MSG("uso: compensar 0|1"); return; }
    p.battery().compensate = b;
    TELEMETRY_TEXT("# OK compensar=%d factor=%.4f\n", b, static_cast<double>(p.battery().factor()));
    if (b && p.battery().source() == VoltageSource::Assumed) {
      TELEMETRY_TEXT("# AVISO compensas con el voltaje SUPUESTO (%.2f V); mide y usa 'bateria <V>'\n",
                        static_cast<double>(p.battery().voltage()));
    }

  } else if (streq(cmd, "vnom") || streq(cmd, "vpiso")) {
    if (!readFloat(a1, f) || f < 3.0f || f > 20.0f) { TELEMETRY_TEXT("# ERROR uso: %s <V>\n", cmd); return; }
    if (streq(cmd, "vnom")) p.battery().v_nom = f; else p.battery().v_floor = f;
    TELEMETRY_TEXT("# OK %s=%.2f factor=%.4f\n", cmd, static_cast<double>(f),
                      static_cast<double>(p.battery().factor()));
    if (p.battery().v_floor < p.battery().v_nom) {
      TELEMETRY_TEXT("# AVISO con vpiso < vnom el factor puede pasar de 1 (sube el PWM)\n");
    }

  } else if (streq(cmd, "trabado")) {
    if (!readInt(a1, n) || n < 50 || n > 5000) { ERROR_MSG("trabado entre 50 y 5000 ms"); return; }
    for (int k = 0; k < NUM_WHEELS; ++k) p.wheel(k).stall.cfg.time_s = n / 1000.0f;
    TELEMETRY_TEXT("# OK trabado_ms=%ld\n", n);

  } else if (streq(cmd, "trabadoaccion")) {
    StallAction a;
    if (streq(a1, "apagar")) {
      a = StallAction::Shutdown;
    } else if (streq(a1, "limitar")) {
      a = StallAction::Limit;
    } else {
      ERROR_MSG("uso: trabadoaccion apagar|limitar");
      return;
    }
    for (int k = 0; k < NUM_WHEELS; ++k) p.wheel(k).stall.cfg.action = a;
    TELEMETRY_TEXT("# OK trabado_accion=%s\n", actionName(a));

  } else if (streq(cmd, "trabadopwm")) {
    if (!readInt(a1, n) || n < 1 || n > PWM_MAX_ABSOLUTE) { ERROR_MSG("trabadopwm entre 1 y 255"); return; }
    for (int k = 0; k < NUM_WHEELS; ++k) p.wheel(k).stall.cfg.pwm_limit = static_cast<int>(n);
    TELEMETRY_TEXT("# OK trabado_pwm=%ld\n", n);

  } else if (streq(cmd, "ruedaprueba")) {
    if (!readWheel(a1, i)) { ERROR_MSG("uso: ruedaprueba 0|1|2"); return; }
    config.test_wheel = i;
    TELEMETRY_TEXT("# OK rueda_prueba=%d nombre=%s lugar=%s\n", i, WHEEL_PINS[i].name,
                      WHEEL_PINS[i].location);

  } else if (streq(cmd, "invertir") || streq(cmd, "encinvertir")) {
    if (!readWheel(a1, i) || !readFlag(a2, b)) { TELEMETRY_TEXT("# ERROR uso: %s <0|1|2> 0|1\n", cmd); return; }
    control::Wheel& r = p.wheel(i);
    if (streq(cmd, "invertir")) {
      r.setInversion(b, r.encoderInverted());
    } else {
      r.setInversion(r.motorInverted(), b);
    }
    TELEMETRY_TEXT("# OK %s rueda=%s motor_invertido=%d encoder_invertido=%d\n", cmd,
                      WHEEL_PINS[i].name, r.motorInverted(), r.encoderInverted());
    TELEMETRY_TEXT("# AVISO esto dura hasta reiniciar la placa; el valor final va en config.h\n");

  } else if (streq(cmd, "omnimax")) {
    const float cap = ROBOT_PY_MAX_RPM / 60.0f;
    if (!readFloat(a1, f) || f < 0.2f || f > cap) {
      TELEMETRY_TEXT("# ERROR omnimax entre 0.2 y %.2f RPS\n", static_cast<double>(cap));
      return;
    }
    config.omni_max_rps = f;
    TELEMETRY_TEXT("# OK omni_max_rps=%.2f\n", static_cast<double>(f));

  } else if (streq(cmd, "signocero") || streq(cmd, "pasocero")) {
    if (!readFlag(a1, b)) { TELEMETRY_TEXT("# ERROR uso: %s 0|1\n", cmd); return; }
    if (streq(cmd, "signocero")) config.keep_sign = b; else config.through_zero = b;
    p.applySettings();
    TELEMETRY_TEXT("# OK %s=%d\n", cmd, b);

  // ======================== Mega: autonomous mode and IMU ========================
  } else if (streq(cmd, "auto")) {
#if AUTONOMO_DISPONIBLE
    // "auto pid 6 3 1500 1500" has up to 5 words after "auto": a1..a4 are read already.
    char* a5 = strtok(nullptr, " \t");
    char* a6 = strtok(nullptr, " \t");
    char* words[6] = {a1, a2, a3, a4, a5, a6};
    int count = 0;
    while (count < 6 && words[count] != nullptr) ++count;
    autonomo::commandAuto(p, words, count);
#endif

  } else if (streq(cmd, "volcar")) {
#if AUTONOMO_DISPONIBLE
    autonomo::commandDump(p);
#endif

  } else if (streq(cmd, "_auto_arrancar") || streq(cmd, "_auto_fin")) {
    // Internal: the ESP32's loop() asks the control task to start / close the autonomous test
    // (the Mega does it directly). Ignored unless the boot sequence is waiting for it.
#if AUTONOMO_DISPONIBLE
    if (streq(cmd, "_auto_arrancar")) {
      autonomo::boot().startTest(p);
    } else {
      autonomo::boot().finishTest(p);
    }
#endif

  } else if (streq(cmd, "imu")) {
#ifdef BOARD_MEGA
    imu::start();
#else
    ERROR_MSG("imu solo existe en la Mega por ahora");
#endif

  } else {
    TELEMETRY_TEXT("# ERROR no conozco '%s'. Escribe 'ayuda'.\n", cmd);
  }
}

}  // namespace commands
