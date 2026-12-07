// main.cpp
// Firmware de prueba del PID de velocidad con UNA rueda del robot VSS.
//
// Se porta como robot_camion.ino:
//   - el encoder se actualiza cada 10 ms (Motor::tick),
//   - el control corre cada 25 ms (Motor::move),
//   - mismo PID, misma forma de medir y misma forma de mandar el PWM.
// En vez de WiFi/UDP, recibe comandos de texto por el monitor serial y en cada
// ciclo manda un renglón CSV:
//   tiempo_ms,modo,target_rps,pulsos,rps_medida,pwm,p,i,d
//
// Los renglones que empiezan con "#" son mensajes (no datos). Escribe "ayuda".

#include <Arduino.h>
#include "config.h"
#include "encoder_rueda.h"
#include "motor_rueda.h"
#include "pid_vss.h"

// ============================================================================
// Estado general
// ============================================================================
enum class Modo { PARO, ESCALON, ZONA, PID, VUELTAS };

const char* nombreModo(Modo m) {
  switch (m) {
    case Modo::ESCALON: return "escalon";
    case Modo::ZONA:    return "zona";
    case Modo::PID:     return "pid";
    case Modo::VUELTAS: return "vueltas";
    default:            return "paro";
  }
}

const PinesRueda& PINES = PINES_RUEDAS[RUEDA_PRUEBA];

MotorRueda motor;
EncoderRueda encoder;
EstadoPID pid;
Modo modo = Modo::PARO;

// Ajustes que se pueden cambiar por serial
int pwm_max = PWM_MAX_DEFECTO;
uint32_t watchdog_ms = WATCHDOG_DEFECTO_MS;
float ppr = PULSOS_POR_VUELTA;
float alfa = ALFA_FILTRO;

// Lo que está pasando ahorita
int pwm_actual = 0;           // el PWM que de verdad le llega al motor (con signo)
float target_actual = 0.0f;
uint32_t inicio_ms = 0;       // cuándo empezó la prueba
uint32_t ultimo_comando_ms = 0;
uint32_t ultimo_encoder_ms = 0;
uint32_t ultimo_control_ms = 0;
long pulsos_ciclo = 0;        // pulsos desde el último renglón del CSV
long pulsos_totales = 0;      // pulsos desde que empezó la prueba
uint32_t ms_sin_pulsos = 0;   // para el corte por motor trabado
int resets_pid = 0;           // cuántas veces se llamó a reset() dentro del PID

// Parámetros de cada prueba
struct { int pwm; uint32_t ms; } escalon;
struct { float t1, t2; uint32_t ms1, ms2; } prueba_pid;
struct {
  int paso;
  uint32_t ms_paso;
  int pwm;
  int fase;           // 0 = subiendo, 1 = sosteniendo, 2 = bajando
  uint32_t t_cambio;  // cuándo empezó el paso actual
  long pulsos;        // pulsos en el paso actual
} zona;
struct { float n; int pwm; long meta; } vueltas;

// ============================================================================
// Motor y PID (lo mismo que Motor.hpp)
// ============================================================================

// Motor::set_pwm(): limita, guarda el signo para el encoder y lo manda al driver.
void aplicarPWM(int valor) {
  int pwm = constrain(valor, -pwm_max, pwm_max);
  encoder.ponerDireccion(valor);
  motor.escribir(pwm);
  pwm_actual = pwm;
}

// Motor::move(): el lazo de velocidad, una vez por ciclo.
void moverRueda(float target) {
  target_actual = target;

  // Con target ~0, el robot apaga el motor y resetea el PID.
  if (fabs(target) <= 0.01f) {
    aplicarPWM(0);
    pidReset(pid);
    return;
  }

  // El error está en RPS y el target se escribe en CADA ciclo, igual que en el robot.
  pid.error = target - encoder.rps();
  pid.target = target;
  pid.accept_type = (target > 0) ? SOLO_POSITIVOS : SOLO_NEGATIVOS;

  pidCalcular(pid);
  if (pid.first_run) resets_pid++;   // si quedó en first_run, adentro hubo un reset()

  // El robot pasa la salida a int (se trunca). Primero la acotamos para que el
  // cast no se desborde si el integral creció mucho (pasa con max_output = 0).
  double salida = constrain(pid.output, -32000.0, 32000.0);
  aplicarPWM(static_cast<int>(salida));
}

// ============================================================================
// Mensajes por serial
// ============================================================================

void imprimirConfig() {
  Serial.printf(
      "# CONFIG rueda=%s ppr=%.1f alpha=%.3f pwm_max=%d kp=%.4f ki=%.4f kd=%.4f "
      "max_output=%.1f min_output=%.1f error_threshold=%.4f reset_within_threshold=%d "
      "one_direction_only=%d fix_clamp=%d fix_reset=%d periodo_ms=%lu "
      "periodo_encoder_ms=%lu watchdog_ms=%lu pwm_trabado=%d voltaje=%.1f\n",
      PINES.nombre, ppr, alfa, pwm_max, pid.kp, pid.ki, pid.kd,
      pid.max_output, pid.min_output, pid.error_threshold,
      pid.reset_within_threshold, pid.one_direction_only,
      pid.corregir_clamp, pid.corregir_reset,
      (unsigned long)PERIODO_CONTROL_MS, (unsigned long)PERIODO_ENCODER_MS,
      (unsigned long)watchdog_ms, min(PWM_TRABADO, pwm_max), VOLTAJE_BATERIA);
}

void imprimirAyuda() {
  Serial.println(F(
      "# --- Pruebas (solo se pueden empezar en PARO) ---\n"
      "#  escalon <pwm> [ms]           lazo abierto: PWM fijo (ej. escalon 150)\n"
      "#  zona [paso] [ms]             barrido para encontrar el PWM minimo de arranque\n"
      "#  pid <t1> [t2] [ms1] [ms2]    lazo cerrado: target t1 y luego t2, en RPS (ej. pid 6 3)\n"
      "#  vueltas <n> [pwm]            gira hasta contar n*ppr pulsos (para revisar el ppr)\n"
      "#  alto | stop | s              PWM = 0 inmediatamente\n"
      "# --- PID ---\n"
      "#  kp <v> | ki <v> | kd <v> | ganancias <kp> <ki> <kd>\n"
      "#  maxout <v>   max_output del PID (0 = sin limite, como el robot)\n"
      "#  minout <v>   min_output     umbral <v>   error_threshold (RPS)\n"
      "#  reset 0|1    reset_within_threshold      unadir 0|1   one_direction_only\n"
      "#  fixclamp 0|1 correccion del error 1      fixreset 0|1 correccion del error 2\n"
      "#  robot        carga la configuracion que hoy usa el robot\n"
      "#  defecto      regresa todo a los valores de config.h\n"
      "# --- Otros ---\n"
      "#  pwmmax <v>   tope de seguridad del PWM (1-255)\n"
      "#  ppr <v>      pulsos por vuelta de rueda      alpha <v>  filtro del encoder\n"
      "#  watchdog <ms>  tiempo sin comandos antes de apagar\n"
      "#  config  ping  ayuda"));
}

void imprimirRenglon(uint32_t t) {
  Serial.printf("%lu,%s,%.3f,%ld,%.4f,%d,%.2f,%.2f,%.2f\n",
                (unsigned long)t, nombreModo(modo), target_actual, pulsos_ciclo,
                encoder.rps(), pwm_actual, pid.p, pid.i, pid.d);
}

// ============================================================================
// Empezar y terminar pruebas
// ============================================================================

void detener(const char* motivo) {
  aplicarPWM(0);
  driverHabilitado(false);
  pidReset(pid);
  target_actual = 0.0f;
  if (modo != Modo::PARO) {
    Serial.printf("# FIN modo=%s motivo=%s pulsos_totales=%ld resets_pid=%d\n",
                  nombreModo(modo), motivo, pulsos_totales, resets_pid);
  }
  modo = Modo::PARO;
}

void iniciarPrueba(Modo nuevo) {
  // Siempre empezamos desde cero: motor apagado, PID y encoder limpios.
  aplicarPWM(0);
  pidReset(pid);
  encoder.reiniciar();
  pulsos_ciclo = 0;
  pulsos_totales = 0;
  ms_sin_pulsos = 0;
  resets_pid = 0;
  target_actual = 0.0f;

  imprimirConfig();
  Serial.printf("# INICIO modo=%s\n", nombreModo(nuevo));
  Serial.println("tiempo_ms,modo,target_rps,pulsos,rps_medida,pwm,p,i,d");

  driverHabilitado(true);
  modo = nuevo;
  inicio_ms = millis();
  ultimo_encoder_ms = inicio_ms;
  ultimo_control_ms = inicio_ms - PERIODO_CONTROL_MS;   // el primer renglón sale ya
  ultimo_comando_ms = inicio_ms;
}

// ============================================================================
// Lo que hace cada prueba en cada ciclo de 25 ms
// ============================================================================

// 1) Escalón en lazo abierto: reposo → PWM fijo → reposo.
void pasoEscalon(uint32_t t) {
  if (t < ANTES_MS) {
    aplicarPWM(0);
  } else if (t < ANTES_MS + escalon.ms) {
    aplicarPWM(escalon.pwm);
  } else if (t < ANTES_MS + escalon.ms + DESPUES_MS) {
    aplicarPWM(0);
  } else {
    detener("fin");
  }
}

// 2) Zona muerta: subimos el PWM poco a poco hasta que gire, lo dejamos un rato
//    y luego bajamos hasta que se pare. Así salen dos números: con cuánto
//    ARRANCA y con cuánto se SOSTIENE (el segundo casi siempre es menor).
void pasoZona(uint32_t t) {
  uint32_t en_paso = t - zona.t_cambio;
  // Al bajar, la rueda sigue girando un rato por inercia. Para no confundir eso
  // con "todavía gira", en la bajada solo contamos la segunda mitad de cada paso.
  if (zona.fase != 2 || en_paso >= zona.ms_paso / 2) zona.pulsos += pulsos_ciclo;

  if (zona.fase == 1) {   // sosteniendo
    if (en_paso >= ZONA_SOSTENER_MS) {
      zona.fase = 2;
      zona.t_cambio = t;
      zona.pulsos = 0;
    }
    aplicarPWM(zona.pwm);
    return;
  }

  if (en_paso < zona.ms_paso) {   // seguimos en el mismo paso
    aplicarPWM(zona.pwm);
    return;
  }

  // Se acabó un paso: ¿se movió?
  bool gira = zona.pulsos >= ZONA_PULSOS_GIRA;

  if (zona.fase == 0) {   // subiendo
    if (gira) {
      Serial.printf("# ZONA arranque_pwm=%d\n", zona.pwm);
      zona.fase = 1;
    } else {
      zona.pwm += zona.paso;
      if (zona.pwm > pwm_max) {
        Serial.printf("# AVISO la rueda no arranco ni con pwm_max=%d\n", pwm_max);
        detener("no_arranco");
        return;
      }
    }
  } else {                // bajando
    if (!gira) {
      Serial.printf("# ZONA paro_pwm=%d ultimo_girando=%d\n", zona.pwm, zona.pwm + zona.paso);
      detener("fin");
      return;
    }
    zona.pwm -= zona.paso;
    if (zona.pwm <= 0) {
      detener("fin");
      return;
    }
  }

  zona.t_cambio = t;
  zona.pulsos = 0;
  aplicarPWM(zona.pwm);
}

// 3) PID en lazo cerrado: reposo → target 1 → target 2 → reposo.
void pasoPID(uint32_t t) {
  const uint32_t fin1 = ANTES_MS + prueba_pid.ms1;
  const uint32_t fin2 = fin1 + prueba_pid.ms2;   // ms2 = 0 si no hay segundo target
  float target;
  if (t < ANTES_MS)               target = 0.0f;
  else if (t < fin1)              target = prueba_pid.t1;
  else if (t < fin2)              target = prueba_pid.t2;
  else if (t < fin2 + DESPUES_MS) target = 0.0f;
  else {
    detener("fin");
    return;
  }
  moverRueda(target);
}

// 4) Vueltas: gira despacio hasta contar n vueltas según el ppr.
//    Si la rueda dio n vueltas de verdad, el ppr está bien.
void pasoVueltas(uint32_t t) {
  if (t < ANTES_MS) {
    aplicarPWM(0);
    return;
  }
  if (t > VUELTAS_TIMEOUT_MS) {
    Serial.println("# AVISO vueltas: se acabo el tiempo sin llegar a la meta");
    detener("timeout");
    return;
  }
  aplicarPWM(vueltas.pwm);
}

// Esto se revisa cada 10 ms, junto con el encoder, para cortar justo a tiempo.
void revisarMetaVueltas() {
  if (modo != Modo::VUELTAS || pulsos_totales < vueltas.meta) return;
  aplicarPWM(0);
  Serial.printf("# VUELTAS pulsos=%ld meta=%ld ppr=%.1f vueltas_pedidas=%.2f\n",
                pulsos_totales, vueltas.meta, ppr, vueltas.n);
  detener("fin");
}

// ============================================================================
// Seguridad
// ============================================================================

// Si el PWM es alto y no llegan pulsos por más de 300 ms, algo anda mal:
// la rueda está trabada o el cable del encoder está suelto. Apagamos.
void revisarTrabado(int pulsos, uint32_t dt_ms) {
  if (modo == Modo::PARO) {
    ms_sin_pulsos = 0;
    return;
  }
  const int umbral = min(PWM_TRABADO, pwm_max);
  if (abs(pwm_actual) >= umbral && pulsos == 0) {
    ms_sin_pulsos += dt_ms;
  } else {
    ms_sin_pulsos = 0;
  }
  if (ms_sin_pulsos >= TIEMPO_TRABADO_MS) {
    Serial.printf("# AVISO motor trabado: pwm=%d por %lu ms sin pulsos. "
                  "Revisa la rueda y el cable del encoder.\n",
                  pwm_actual, (unsigned long)ms_sin_pulsos);
    detener("trabado");
  }
}

// ============================================================================
// Comandos
// ============================================================================

bool es(const char* a, const char* b) { return strcmp(a, b) == 0; }

bool leerFloat(const char* s, float& out) {
  if (s == nullptr) return false;
  char* fin = nullptr;
  out = strtof(s, &fin);
  return fin != s && *fin == '\0';
}

bool leerEntero(const char* s, long& out) {
  if (s == nullptr) return false;
  char* fin = nullptr;
  out = strtol(s, &fin, 10);
  return fin != s && *fin == '\0';
}

bool leerBandera(const char* s, bool& out) {
  long v;
  if (!leerEntero(s, v) || (v != 0 && v != 1)) return false;
  out = (v == 1);
  return true;
}

void error(const char* msg) { Serial.printf("# ERROR %s\n", msg); }

void cargarDefectos() {
  pwm_max = PWM_MAX_DEFECTO;
  watchdog_ms = WATCHDOG_DEFECTO_MS;
  ppr = PULSOS_POR_VUELTA;
  alfa = ALFA_FILTRO;
  encoder.ponerPulsosPorVuelta(ppr);
  encoder.ponerAlfa(alfa);

  pid = EstadoPID{};
  pid.kp = KP_DEFECTO;
  pid.ki = KI_DEFECTO;
  pid.kd = KD_DEFECTO;
  pid.max_output = pwm_max;        // con esto el anti-windup ve el tope real
  pid.min_output = 0.0;
  pid.error_threshold = 0.0f;
  pid.one_direction_only = true;   // Motor.hpp línea 36
  pid.reset_within_threshold = false;
}

void cargarRobot() {
  // Exactamente lo que hace Motor.hpp + robot_camion.ino hoy.
  pid = EstadoPID{};
  pid.kp = KP_ROBOT;
  pid.ki = KI_ROBOT[RUEDA_PRUEBA];
  pid.kd = 0.0f;
  pid.max_output = 0.0;            // nunca se asigna en el robot
  pid.min_output = 0.0;
  pid.error_threshold = 0.0f;      // Motor.hpp línea 37
  pid.one_direction_only = true;
  pid.reset_within_threshold = false;
}

void procesarComando(char* texto) {
  for (char* c = texto; *c; ++c) *c = tolower(*c);

  char* cmd = strtok(texto, " \t");
  if (cmd == nullptr) return;
  char* a1 = strtok(nullptr, " \t");
  char* a2 = strtok(nullptr, " \t");
  char* a3 = strtok(nullptr, " \t");
  char* a4 = strtok(nullptr, " \t");

  // --- Estos se aceptan siempre ---
  if (es(cmd, "ping")) return;   // solo mantiene vivo el watchdog
  if (es(cmd, "alto") || es(cmd, "stop") || es(cmd, "s") || es(cmd, "paro")) {
    if (modo != Modo::PARO) detener("alto");
    else aplicarPWM(0);
    Serial.println("# OK alto");
    return;
  }
  if (es(cmd, "config")) { imprimirConfig(); return; }
  if (es(cmd, "ayuda") || es(cmd, "?") || es(cmd, "help")) { imprimirAyuda(); return; }

  // --- Lo demás, solo con el motor parado ---
  if (modo != Modo::PARO) {
    error("hay una prueba corriendo; manda 'alto' primero");
    return;
  }

  float f;
  long n;
  bool b;

  if (es(cmd, "escalon")) {
    if (!leerEntero(a1, n) || n == 0 || labs(n) > pwm_max) {
      Serial.printf("# ERROR uso: escalon <pwm> [ms], con 0 < |pwm| <= %d\n", pwm_max);
      return;
    }
    long ms = ESCALON_MS_DEFECTO;
    if (a2 && (!leerEntero(a2, ms) || ms < 100 || ms > 10000)) { error("ms entre 100 y 10000"); return; }
    escalon.pwm = n;
    escalon.ms = ms;
    Serial.printf("# OK escalon pwm=%d ms=%lu\n", escalon.pwm, (unsigned long)escalon.ms);
    iniciarPrueba(Modo::ESCALON);

  } else if (es(cmd, "zona")) {
    long paso = ZONA_PASO_DEFECTO, ms = ZONA_MS_DEFECTO;
    if (a1 && (!leerEntero(a1, paso) || paso < 1 || paso > 20)) { error("paso entre 1 y 20"); return; }
    if (a2 && (!leerEntero(a2, ms) || ms < 50 || ms > 2000)) { error("ms entre 50 y 2000"); return; }
    zona.paso = paso;
    zona.ms_paso = ms;
    zona.pwm = paso;
    zona.fase = 0;
    zona.t_cambio = 0;
    zona.pulsos = 0;
    Serial.printf("# OK zona paso=%d ms=%lu\n", zona.paso, (unsigned long)zona.ms_paso);
    iniciarPrueba(Modo::ZONA);

  } else if (es(cmd, "pid")) {
    float t1, t2 = 0.0f;
    long ms1 = PID_MS_DEFECTO, ms2 = PID_MS_DEFECTO;
    if (!leerFloat(a1, t1) || fabs(t1) < 0.05f || fabs(t1) > 20.0f) {
      error("uso: pid <t1> [t2] [ms1] [ms2], targets en RPS (0.05 a 20)");
      return;
    }
    if (a2 && (!leerFloat(a2, t2) || fabs(t2) > 20.0f)) { error("t2 entre -20 y 20 RPS"); return; }
    if (a3 && (!leerEntero(a3, ms1) || ms1 < 200 || ms1 > 10000)) { error("ms1 entre 200 y 10000"); return; }
    if (a4 && (!leerEntero(a4, ms2) || ms2 < 200 || ms2 > 10000)) { error("ms2 entre 200 y 10000"); return; }
    if (a2 == nullptr) ms2 = 0;   // sin segundo target
    prueba_pid.t1 = t1;
    prueba_pid.t2 = t2;
    prueba_pid.ms1 = ms1;
    prueba_pid.ms2 = ms2;
    Serial.printf("# OK pid t1=%.3f t2=%.3f ms1=%lu ms2=%lu\n", t1, t2,
                  (unsigned long)ms1, (unsigned long)ms2);
    iniciarPrueba(Modo::PID);

  } else if (es(cmd, "vueltas")) {
    long pwm = VUELTAS_PWM_DEFECTO;
    if (!leerFloat(a1, f) || f < 0.5f || f > 50.0f) { error("uso: vueltas <n> [pwm], n entre 0.5 y 50"); return; }
    if (a2 && (!leerEntero(a2, pwm) || pwm == 0 || labs(pwm) > pwm_max)) {
      Serial.printf("# ERROR pwm entre 1 y %d\n", pwm_max);
      return;
    }
    vueltas.n = f;
    vueltas.pwm = pwm;
    vueltas.meta = lroundf(f * ppr);
    Serial.printf("# OK vueltas n=%.2f pwm=%d meta=%ld\n", vueltas.n, vueltas.pwm, vueltas.meta);
    iniciarPrueba(Modo::VUELTAS);

  } else if (es(cmd, "kp") || es(cmd, "ki") || es(cmd, "kd")) {
    if (!leerFloat(a1, f) || f < 0.0f) { error("la ganancia debe ser >= 0"); return; }
    if (es(cmd, "kp")) pid.kp = f;
    if (es(cmd, "ki")) pid.ki = f;
    if (es(cmd, "kd")) pid.kd = f;
    Serial.printf("# OK %s=%.4f\n", cmd, f);

  } else if (es(cmd, "ganancias")) {
    float kp, ki, kd;
    if (!leerFloat(a1, kp) || !leerFloat(a2, ki) || !leerFloat(a3, kd) || kp < 0 || ki < 0 || kd < 0) {
      error("uso: ganancias <kp> <ki> <kd>");
      return;
    }
    pid.kp = kp;
    pid.ki = ki;
    pid.kd = kd;
    Serial.printf("# OK ganancias kp=%.4f ki=%.4f kd=%.4f\n", kp, ki, kd);

  } else if (es(cmd, "maxout")) {
    if (!leerFloat(a1, f) || f < 0.0f) { error("maxout >= 0 (0 = sin limite)"); return; }
    pid.max_output = f;
    Serial.printf("# OK max_output=%.1f\n", f);
    if (f == 0.0f || f > pwm_max) {
      Serial.printf("# AVISO con max_output=%.0f el anti-windup no ve el tope real del PWM (%d)\n",
                    f, pwm_max);
    }

  } else if (es(cmd, "minout")) {
    if (!leerFloat(a1, f) || f < 0.0f) { error("minout >= 0"); return; }
    pid.min_output = f;
    Serial.printf("# OK min_output=%.1f\n", f);

  } else if (es(cmd, "umbral")) {
    if (!leerFloat(a1, f) || f < 0.0f) { error("umbral >= 0 (en RPS)"); return; }
    pid.error_threshold = f;
    Serial.printf("# OK error_threshold=%.4f\n", f);

  } else if (es(cmd, "reset") || es(cmd, "fixclamp") || es(cmd, "fixreset") || es(cmd, "unadir")) {
    if (!leerBandera(a1, b)) { Serial.printf("# ERROR uso: %s 0|1\n", cmd); return; }
    if (es(cmd, "reset")) pid.reset_within_threshold = b;
    if (es(cmd, "fixclamp")) pid.corregir_clamp = b;
    if (es(cmd, "fixreset")) pid.corregir_reset = b;
    if (es(cmd, "unadir")) pid.one_direction_only = b;
    Serial.printf("# OK %s=%d\n", cmd, b);
    if (es(cmd, "reset") && b && pid.error_threshold <= 0.0f) {
      Serial.println("# AVISO con umbral=0 el reset nunca se dispara; pon por ejemplo 'umbral 0.1'");
    }

  } else if (es(cmd, "pwmmax")) {
    if (!leerEntero(a1, n) || n < 1 || n > PWM_MAX_ABSOLUTO) { error("pwmmax entre 1 y 255"); return; }
    pwm_max = n;
    if (pid.max_output > 0.0) pid.max_output = pwm_max;   // que el anti-windup siga al tope
    Serial.printf("# OK pwm_max=%d max_output=%.1f\n", pwm_max, pid.max_output);

  } else if (es(cmd, "ppr")) {
    if (!leerFloat(a1, f) || f <= 0.0f) { error("ppr > 0"); return; }
    ppr = f;
    encoder.ponerPulsosPorVuelta(ppr);
    Serial.printf("# OK ppr=%.1f\n", ppr);

  } else if (es(cmd, "alpha")) {
    if (!leerFloat(a1, f) || f <= 0.0f || f > 1.0f) { error("alpha entre 0 y 1 (1 = sin filtro)"); return; }
    alfa = f;
    encoder.ponerAlfa(alfa);
    Serial.printf("# OK alpha=%.3f\n", alfa);

  } else if (es(cmd, "watchdog")) {
    if (!leerEntero(a1, n) || n < (long)WATCHDOG_MIN_MS || n > (long)WATCHDOG_MAX_MS) {
      Serial.printf("# ERROR watchdog entre %lu y %lu ms\n",
                    (unsigned long)WATCHDOG_MIN_MS, (unsigned long)WATCHDOG_MAX_MS);
      return;
    }
    watchdog_ms = n;
    Serial.printf("# OK watchdog_ms=%lu\n", (unsigned long)watchdog_ms);

  } else if (es(cmd, "robot")) {
    cargarRobot();
    Serial.printf("# OK robot kp=%.1f ki=%.1f kd=0 max_output=0\n", pid.kp, pid.ki);
    Serial.println("# AVISO el robot usa ppr=826 y PWM hasta 255; aqui sigues con "
                   "el ppr y el pwm_max actuales (cambialos con 'ppr' y 'pwmmax')");

  } else if (es(cmd, "defecto")) {
    cargarDefectos();
    Serial.println("# OK defecto");

  } else {
    Serial.printf("# ERROR no conozco '%s'. Escribe 'ayuda'.\n", cmd);
  }
}

// Junta los caracteres que llegan hasta tener un renglón completo.
void leerSerial() {
  static char linea[96];
  static size_t largo = 0;
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());
    if (c == '\n' || c == '\r') {
      ultimo_comando_ms = millis();   // hasta un Enter vacío cuenta como "sigo aquí"
      if (largo > 0) {
        linea[largo] = '\0';
        procesarComando(linea);
        largo = 0;
      }
    } else if (largo < sizeof(linea) - 1) {
      linea[largo++] = c;
    }
  }
}

// ============================================================================
// setup() y loop()
// ============================================================================

void setup() {
  // Lo primero de todo: los pines de las tres ruedas en bajo, para que nada se mueva.
  apagarTodasLasRuedas();

  Serial.begin(BAUDIOS);

  motor.iniciar(PINES);
  encoder.iniciar(PINES.enc, ppr, alfa, GLITCH_NS);
  cargarDefectos();
  aplicarPWM(0);

  const uint32_t ahora = millis();
  ultimo_comando_ms = ahora;
  ultimo_encoder_ms = ahora;
  ultimo_control_ms = ahora;

  Serial.printf("\n# LISTO test_pid_motor, rueda %s. Escribe 'ayuda' para ver los comandos.\n",
                PINES.nombre);
  imprimirConfig();
}

void loop() {
  // 1) Encoder cada 10 ms (igual que Motor::tick).
  const uint32_t ahora = millis();
  if (ahora - ultimo_encoder_ms >= PERIODO_ENCODER_MS) {
    const uint32_t dt = ahora - ultimo_encoder_ms;
    const int pulsos = encoder.actualizar();
    ultimo_encoder_ms = millis();
    pulsos_ciclo += pulsos;
    pulsos_totales += pulsos;
    revisarTrabado(pulsos, dt);
    revisarMetaVueltas();
  }

  // 2) Comandos.
  leerSerial();

  // 3) Watchdog: si la compu deja de hablar, apagamos.
  if (modo != Modo::PARO && millis() - ultimo_comando_ms > watchdog_ms) {
    Serial.printf("# AVISO watchdog: %lu ms sin comandos, apago el motor\n",
                  (unsigned long)watchdog_ms);
    detener("watchdog");
  }

  // 4) Control cada 25 ms (igual que el loop del robot).
  if (millis() - ultimo_control_ms >= PERIODO_CONTROL_MS) {
    if (modo != Modo::PARO) {
      const uint32_t t = millis() - inicio_ms;
      switch (modo) {
        case Modo::ESCALON: pasoEscalon(t); break;
        case Modo::ZONA:    pasoZona(t);    break;
        case Modo::PID:     pasoPID(t);     break;
        case Modo::VUELTAS: pasoVueltas(t); break;
        default: break;
      }
      if (modo != Modo::PARO) imprimirRenglon(t);   // si la prueba terminó, ya no
    }
    pulsos_ciclo = 0;
    ultimo_control_ms = millis();
  }
}
