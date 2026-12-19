// pruebas.cpp

#include "pruebas.h"

#include <cmath>
#include <cstdlib>
#include <cstring>

#include "bateria_adc.h"
#include "hw_puente.h"
#include "telemetria.h"

// BOARD_NAME (config.h) is what "# AJUSTES placa=..." prints; the simulator
// (lib/sim) builds this same file with BOARD_NAME="simulada".

using namespace control;

const char* modeName(Mode m) {
  switch (m) {
    case Mode::OpenStep:   return "escalon";
    case Mode::DeadZone:      return "zona";
    case Mode::PID:       return "pid";
    case Mode::Turns:   return "vueltas";
    case Mode::Wheel:     return "rueda";
    case Mode::Omni:      return "omni";
    case Mode::Sequence: return "secuencia";
    default:              return "paro";
  }
}

// ============================================================================
// Setup and settings
// ============================================================================

void TestRunner::init(Wheel* wheels) {
  wheels_ = wheels;
  OmniGeometry g{};
  g.radius_m = WHEEL_RADIUS_M;
  g.center_dist_m = CENTER_DIST_M;
  for (int i = 0; i < NUM_WHEELS; ++i) g.angles_deg[i] = WHEEL_ANGLES_DEG[i];
  if (!kin_.configure(g)) {
    TELEMETRY_TEXT("# AVISO la cinematica no es invertible con estos angulos (det=%.6f)\n",
                      static_cast<double>(kin_.determinant()));
  }
  battery_.init(BATTERY_VOLTAGE);
  loadDefaults();
}

void TestRunner::applySettings() {
  for (int i = 0; i < NUM_WHEELS; ++i) {
    Wheel& r = wheels_[i];
    r.setPwmMax(settings_.pwm_max);
    r.encoder.setPPR(settings_.ppr);
    r.encoder.setAlpha(settings_.alpha);
    r.encoder.setSamplePeriod(static_cast<float>(encoderPeriodMs()) * 1e-3f);
    if (r.encoder.speedMethod() != settings_.speed_method ||
        r.encoder.windowMs() != settings_.window_ms) {
      r.encoder.setSpeedMethod(settings_.speed_method, settings_.window_ms);
    }
    r.encoder.setKeepSignAtZero(settings_.keep_sign);
    r.motor.setStopMode(settings_.stop_mode);
    r.reverse.enabled = settings_.through_zero;
  }
  watchdog_.configure(settings_.watchdog_ms);
}

bool TestRunner::setEncoderMode(EncoderMode mode) {
  const EncoderMode before = settings_.encoder_mode;
  for (int i = 0; i < NUM_WHEELS; ++i) {
    if (!wheels_[i].encoder.setMode(mode)) {
      // One wheel can't do it (no channel B): leave all three as they were.
      for (int k = 0; k < NUM_WHEELS; ++k) wheels_[k].encoder.setMode(before);
      return false;
    }
  }
  settings_.encoder_mode = mode;
  return true;
}

void TestRunner::loadDefaults() {
  settings_ = Settings{};
  for (int i = 0; i < NUM_WHEELS; ++i) {
    Wheel& r = wheels_[i];
    r.pid.params = PIDParams{};
    r.pid.params.kp = KP_DEFAULT;
    r.pid.params.ki = KI_DEFAULT;
    r.pid.params.kd = KD_DEFAULT;
    r.pid.params.max_output = static_cast<float>(settings_.pwm_max);   // so the anti-windup sees the real cap
    r.pid.params.min_output = 0.0f;
    r.pid.params.error_threshold = 0.0f;
    r.pid.params.one_direction_only = true;   // Motor.hpp line 36
    r.pid.params.reset_within_threshold = false;

    r.stall.cfg = StallConfig{};
    r.stall.cfg.pwm_threshold = PWM_STALL;
    r.stall.cfg.time_s = STALL_TIME_MS / 1000.0f;
    r.stall.cfg.action = StallAction::Shutdown;
    r.stall.cfg.pwm_limit = STALL_PWM_LIMIT;
    r.stall.cfg.max_limited_s = STALL_MAX_LIMITED_MS / 1000.0f;
    r.stall.cfg.release_s = STALL_RELEASE_MS / 1000.0f;

    r.sign.pwm_min = SIGN_PWM_MIN;
    r.sign.rps_min = SIGN_RPS_MIN;
    r.sign.time_s = SIGN_TIME_MS / 1000.0f;

    r.reverse.still_rps = REVERSE_STILL_RPS;
    r.reverse.still_s = REVERSE_STILL_MS / 1000.0f;
    r.reverse.timeout_s = REVERSE_TIMEOUT_MS / 1000.0f;

    r.setInversion(MOTOR_INVERTED[i], ENCODER_INVERTED[i]);
  }
  setEncoderMode(EncoderMode::X1);
  // The measured battery voltage is a fact, not a setting, so I keep it.
  battery_.compensate = false;
  battery_.v_nom = V_NOMINAL;
  battery_.v_floor = V_FLOOR;
  applySettings();
}

void TestRunner::loadRobot() {
  // Exactly what Motor.hpp + robot_camion.ino do today, each wheel with its own Ki.
  for (int i = 0; i < NUM_WHEELS; ++i) {
    PIDParams& p = wheels_[i].pid.params;
    p = PIDParams{};
    p.kp = KP_ROBOT;
    p.ki = KI_ROBOT[i];
    p.kd = 0.0f;
    p.max_output = 0.0f;        // never assigned in the robot → anti-windup off
    p.min_output = 0.0f;
    p.error_threshold = 0.0f;   // Motor.hpp line 37
    p.one_direction_only = true;
    p.reset_within_threshold = false;
  }
}

float TestRunner::omniMaxRadS() const {
  const float test_limit = rpsToRadS(settings_.omni_max_rps);
  const float robot = rpmToRadS(ROBOT_PY_MAX_RPM);
  return (test_limit < robot) ? test_limit : robot;
}

void TestRunner::printConfig() {
  Wheel& r = testWheel();
  const PIDParams& p = r.pid.params;
  // The same keys as before (analisis.py reads them), in one line.
  TELEMETRY_TEXT(
      "# CONFIG rueda=%s ppr=%.1f alpha=%.3f pwm_max=%d kp=%.4f ki=%.4f kd=%.4f "
      "max_output=%.1f min_output=%.1f error_threshold=%.4f reset_within_threshold=%d "
      "one_direction_only=%d fix_clamp=%d fix_reset=%d periodo_ms=%lu "
      "periodo_encoder_ms=%lu watchdog_ms=%lu pwm_trabado=%d voltaje=%.2f\n",
      WHEEL_PINS[settings_.test_wheel].name, static_cast<double>(settings_.ppr),
      static_cast<double>(settings_.alpha), settings_.pwm_max, static_cast<double>(p.kp),
      static_cast<double>(p.ki), static_cast<double>(p.kd), static_cast<double>(p.max_output),
      static_cast<double>(p.min_output), static_cast<double>(p.error_threshold),
      p.reset_within_threshold, p.one_direction_only, p.fix_clamp, p.fix_reset,
      static_cast<unsigned long>(settings_.period_ms), static_cast<unsigned long>(encoderPeriodMs()),
      static_cast<unsigned long>(settings_.watchdog_ms),
      (PWM_STALL < settings_.pwm_max) ? PWM_STALL : settings_.pwm_max,
      static_cast<double>(battery_.voltage()));
  // Everything new goes in a second line. dir= says where the sign of the speed comes from.
  TELEMETRY_TEXT(
      "# AJUSTES placa=" BOARD_NAME " encoder=%s dir=%s freno=%d signo_cero=%d paso_cero=%d "
      "fix_unadir=%d vbat=%.2f vbat_fuente=%s compensar=%d vnom=%.2f vpiso=%.2f "
      "trabado_ms=%lu trabado_accion=%s trabado_pwm=%d despues_ms=%lu "
      "ki_ruedas=%.1f/%.1f/%.1f invertidos=%d/%d/%d enc_invertidos=%d/%d/%d "
      "omni_max_rps=%.2f rueda_prueba=%d velocidad=%s ventana_ms=%lu decimar=%lu\n",
      modeName(settings_.encoder_mode), modeOwnDirection(settings_.encoder_mode) ? "encoder" : "pwm",
      settings_.stop_mode == StopMode::Brake, settings_.keep_sign, settings_.through_zero, p.fix_one_dir,
      static_cast<double>(battery_.voltage()), sourceName(battery_.source()), battery_.compensate,
      static_cast<double>(battery_.v_nom), static_cast<double>(battery_.v_floor),
      static_cast<unsigned long>(lroundf(r.stall.cfg.time_s * 1000.0f)),
      actionName(r.stall.cfg.action), r.stall.cfg.pwm_limit,
      static_cast<unsigned long>(settings_.after_ms),
      static_cast<double>(wheels_[0].pid.params.ki), static_cast<double>(wheels_[1].pid.params.ki),
      static_cast<double>(wheels_[2].pid.params.ki), wheels_[0].motorInverted(),
      wheels_[1].motorInverted(), wheels_[2].motorInverted(), wheels_[0].encoderInverted(),
      wheels_[1].encoderInverted(), wheels_[2].encoderInverted(),
      static_cast<double>(settings_.omni_max_rps), settings_.test_wheel,
      speedMethodName(r.encoder.activeMethod()), static_cast<unsigned long>(settings_.window_ms),
      static_cast<unsigned long>(settings_.decimation));
}

// ============================================================================
// Starting and stopping tests
// ============================================================================

void TestRunner::startTest(Mode next, bool three_wheels) {
  if (dry_run_) {   // only "is it valid?": nothing is printed, nothing moves
    mode_ = next;
    three_wheels_ = three_wheels;
    return;
  }
  // Always from scratch: motors off, PID and encoders clean.
  for (int i = 0; i < NUM_WHEELS; ++i) wheels_[i].restart();
  three_wheels_ = three_wheels;
  current_step_ = -1;
  ref_[0] = ref_[1] = ref_[2] = 0.0f;
  factor_ = 1.0f;
  csv_step_ = 0;
  rows_made_ = 0;
  rows_sent_ = 0;

  printConfig();
  checkBandwidth(true);
  TELEMETRY_TEXT("# INICIO modo=%s\n", modeName(next));
  TELEMETRY_TEXT("%s", three_wheels ? telemetry::omniHeader() : telemetry::singleHeader());

  bridgesEnable(true);
  mode_ = next;
  start_us_ = now_us_;
  started_ = true;
  watchdog_.feed(now_us_);
}

void TestRunner::stop(const char* reason) {
  if (dry_run_) {
    mode_ = Mode::Stopped;
    return;
  }
  // Coasting, never braking: with the worm gear I'd rather not stop it dead
  // when something went wrong. Then STBY low.
  for (int i = 0; i < NUM_WHEELS; ++i) wheels_[i].coast();
  bridgesEnable(false);
  if (mode_ != Mode::Stopped) {
    long pulses = 0;
    int resets = 0;
    if (three_wheels_) {
      for (int i = 0; i < NUM_WHEELS; ++i) {
        pulses += wheels_[i].totalPulses();
        resets += wheels_[i].pidResets();
      }
    } else {
      pulses = testWheel().totalPulses();
      resets = testWheel().pidResets();
    }
    summary_.mode = mode_;
    summary_.pulses = pulses;
    summary_.pid_resets = static_cast<uint8_t>(resets > 255 ? 255 : resets);
    strncpy(summary_.reason, reason, sizeof(summary_.reason) - 1);
    summary_.reason[sizeof(summary_.reason) - 1] = '\0';
    TELEMETRY_TEXT("# FIN modo=%s motivo=%s pulsos_totales=%ld resets_pid=%d\n",
                      modeName(mode_), reason, pulses, resets);
  }
  mode_ = Mode::Stopped;
}

void TestRunner::openStep(int pwm, uint32_t ms) {
  open_step_.pwm = pwm;
  open_step_.ms = ms;
  startTest(Mode::OpenStep, false);
}

void TestRunner::dead_zone(int step, uint32_t step_ms) {
  dead_zone_.step = step;
  dead_zone_.step_ms = step_ms;
  dead_zone_.pwm = step;
  dead_zone_.phase = 0;
  dead_zone_.t_change = 0;
  dead_zone_.pulses = 0;
  startTest(Mode::DeadZone, false);
}

void TestRunner::pid(float t1, float t2, uint32_t ms1, uint32_t ms2) {
  pid_.t1 = t1;
  pid_.t2 = t2;
  pid_.ms1 = ms1;
  pid_.ms2 = ms2;
  startTest(Mode::PID, false);
}

void TestRunner::turns(float n, int pwm) {
  turns_.n = n;
  turns_.pwm = pwm;
  turns_.goal_counts = lroundf(n * settings_.ppr * modeFactor(settings_.encoder_mode));
  startTest(Mode::Turns, false);
}

void TestRunner::oneWheel(int i, float rps, uint32_t ms) {
  wheel_.i = i;
  wheel_.rps = rps;
  wheel_.ms = ms;
  startTest(Mode::Wheel, true);
}

void TestRunner::omni(float vx, float vy, float w, uint32_t ms) {
  omni_.vx = vx;
  omni_.vy = vy;
  omni_.w = w;
  omni_.ms = ms;
  startTest(Mode::Omni, true);
}

void TestRunner::sequence() { startTest(Mode::Sequence, true); }

// ============================================================================
// Called by the control task
// ============================================================================

void TestRunner::encoderTick(float dt_s) {
  const bool watch = (mode_ != Mode::Stopped);
  for (int i = 0; i < NUM_WHEELS; ++i) wheels_[i].updateEncoder(dt_s, watch);
  if (!watch) return;
  checkEvents();
  checkTurnsGoal();
}

void TestRunner::tickControl(float dt_s) {
  if (batteryADCAvailable()) {
    const float v = batteryReadADC();
    if (v > 0.0f) battery_.adcReading(v, dt_s);
  }

  if (mode_ != Mode::Stopped) {
    const uint32_t t = static_cast<uint32_t>((now_us_ - start_us_) / 1000);
    switch (mode_) {
      case Mode::OpenStep:   tickOpenStep(t); break;
      case Mode::DeadZone:      tickDeadZone(t); break;
      case Mode::PID:       tickPID(t, dt_s); break;
      case Mode::Turns:   tickTurns(t); break;
      case Mode::Wheel:     tickWheel(t, dt_s); break;
      case Mode::Omni:      tickOmni(t, dt_s); break;
      case Mode::Sequence: tickSequence(t, dt_s); break;
      default: break;
    }
    if (mode_ != Mode::Stopped) {   // if the test just ended, no row
      if (three_wheels_) {
        omniRow(t);
      } else {
        singleRow(t);
      }
      checkEvents();
    }
  }
  for (int i = 0; i < NUM_WHEELS; ++i) wheels_[i].resetCyclePulses();
}

void TestRunner::checkWatchdog() {
  if (autonomous_) {
    // Nobody to say "ping": instead of the watchdog, a ceiling on the total time.
    if (mode_ != Mode::Stopped && (now_us_ - start_us_) / 1000 > static_cast<int64_t>(auto_max_ms_)) {
      TELEMETRY_TEXT("# AVISO tiempo maximo de la prueba autonoma: %lu ms\n",
                        static_cast<unsigned long>(auto_max_ms_));
      stop("tiempo_maximo");
    }
    return;
  }
  if (mode_ != Mode::Stopped && watchdog_.expired(now_us_)) {
    TELEMETRY_TEXT("# AVISO watchdog: %lu ms sin comandos, apago el motor\n",
                      static_cast<unsigned long>(settings_.watchdog_ms));
    stop("watchdog");
  }
}

void TestRunner::checkEvents() {
  for (int i = 0; i < NUM_WHEELS; ++i) {
    Wheel& r = wheels_[i];
    const uint8_t e = r.takeEvents();
    if (e == 0) continue;
    const char* n = WHEEL_PINS[i].name;

    if (e & event::REVERSE_BLOCKED) {
      TELEMETRY_TEXT("# AVISO rueda %s: reversa directa bloqueada (encoder %s, el signo sale del "
                        "PWM); paso por 0 primero\n",
                        n, modeName(settings_.encoder_mode));
    }
    if (e & event::REVERSE_RELEASED) {
      TELEMETRY_TEXT("# INFO rueda %s: ya esta quieta, sigue la reversa\n", n);
    }
    if (e & event::REVERSE_TIMEOUT) {
      TELEMETRY_TEXT("# AVISO rueda %s: no se quedo quieta en %.1f s; sigo con la reversa\n", n,
                        static_cast<double>(r.reverse.timeout_s));
    }
    if (e & event::STALL_LIMITED) {
      TELEMETRY_TEXT("# AVISO rueda %s trabada: limito el PWM a %d y congelo el integral\n", n,
                        r.stall.cfg.pwm_limit);
    }
    if (e & event::STALL_RELEASED) {
      TELEMETRY_TEXT("# INFO rueda %s se libero: regreso al PWM normal\n", n);
    }
    if (e & event::STALL_TRIP) {
      const bool limit = r.stall.cfg.action == StallAction::Limit;
      const float s = limit ? r.stall.cfg.max_limited_s : r.stall.timeWithoutPulses();
      TELEMETRY_TEXT("# AVISO motor trabado: rueda=%s pwm=%d por %lu ms sin pulsos%s. "
                        "Revisa la rueda y el cable del encoder.\n",
                        n, r.telemetry().pwm, static_cast<unsigned long>(lroundf(s * 1000.0f)),
                        limit ? " (ya limitada)" : "");
      stop("trabado");
      return;
    }
    if (e & event::SIGN_TRIP) {
      TELEMETRY_TEXT("# AVISO rueda %s: con encoder x4 la velocidad sale al reves del PWM. "
                        "Prueba 'encinvertir %d 1'.\n",
                        n, i);
      stop("encoder_al_reves");
      return;
    }
  }
}

void TestRunner::checkTurnsGoal() {
  if (mode_ != Mode::Turns) return;
  Wheel& r = testWheel();
  if (r.totalPulses() < turns_.goal_counts) return;
  r.applyPWM(0);
  const long factor = modeFactor(settings_.encoder_mode);
  // "pulsos" and "meta" stay in x1 units so analisis.py keeps working in any mode.
  TELEMETRY_TEXT("# VUELTAS pulsos=%ld meta=%ld ppr=%.1f vueltas_pedidas=%.2f cuentas=%ld "
                    "encoder=%s\n",
                    static_cast<long>(r.totalPulses()) / factor, turns_.goal_counts / factor,
                    static_cast<double>(settings_.ppr), static_cast<double>(turns_.n),
                    static_cast<long>(r.totalPulses()), modeName(settings_.encoder_mode));
  stop("fin");
}

// ============================================================================
// Rows
// ============================================================================

// Decimation of the serial rows: the first row always goes, then 1 of every n.
bool TestRunner::takeThisRow() {
  const uint32_t n = settings_.decimation < 1 ? 1 : settings_.decimation;
  const bool take = (rows_made_ % n) == 0;
  ++rows_made_;
  if (take) ++rows_sent_;
  return take;
}

// Can the serial link carry this test's rows? A sample row with the widest numbers it can
// have is formatted to know its length. rows/s x bytes must stay under SERIAL_USABLE_FRACTION
// of baud/10 (8N1 = 10 bits per byte). Returns the smallest "decimar" that fits.
uint32_t TestRunner::checkBandwidth(bool print) {
  char buf[288];
  size_t bytes;
  if (three_wheels_) {
    OmniRow f{};
    f.t_ms = 59999;
    f.mode = "secuencia";
    f.step = 9;
    f.factor = 0.9999f;
    for (int k = 0; k < 3; ++k) {
      f.ref[k] = -0.999f;
      f.measured_vel[k] = -0.9999f;
      f.r[k].target = -9.999f;
      f.r[k].measured = -9.9999f;
      f.r[k].pwm = -255;
      f.r[k].p = f.r[k].i = -999.99f;
      f.r[k].flags = 127;
    }
    f.vbat = 8.40f;
    bytes = telemetry::formatOmni(f, buf, sizeof(buf));
  } else {
    SingleRow f{};
    f.t_ms = 59999;
    f.mode = "escalon";
    f.r.target = -9.999f;
    f.r.measured = -9.9999f;
    f.r.pwm = -255;
    f.r.pulses = -9999;
    f.r.p = f.r.i = f.r.d = -999.99f;
    f.r.flags = 127;
    f.vbat = 8.40f;
    bytes = telemetry::formatSingle(f, buf, sizeof(buf));
  }
  const float capacity = static_cast<float>(BAUD_RATE) / 10.0f * SERIAL_USABLE_FRACTION;  // bytes/s
  const float per_second = 1000.0f / static_cast<float>(settings_.period_ms);   // rows/s, no decimation
  const float need = per_second * static_cast<float>(bytes);
  uint32_t min_decimation = static_cast<uint32_t>(need / capacity);
  if (static_cast<float>(min_decimation) * capacity < need) ++min_decimation;
  if (min_decimation < 1) min_decimation = 1;
  if (print && min_decimation > settings_.decimation) {
    TELEMETRY_TEXT("# AVISO con periodo %lu ms cada renglon pesa %u bytes: %.0f B/s contra %.0f B/s "
                      "utiles a %lu baudios. Se van a perder renglones: usa 'decimar %lu' o mas\n",
                      static_cast<unsigned long>(settings_.period_ms), static_cast<unsigned>(bytes),
                      static_cast<double>(need / static_cast<float>(settings_.decimation)),
                      static_cast<double>(capacity), static_cast<unsigned long>(BAUD_RATE),
                      static_cast<unsigned long>(min_decimation));
  }
  return min_decimation;
}

void TestRunner::singleRow(uint32_t t) {
  if (!sink_ && !takeThisRow()) return;
  SingleRow f{};
  f.t_ms = t;
  f.mode = modeName(mode_);
  f.r = testWheel().telemetry();
  f.vbat = battery_.voltage();
  if (sink_) {
    sink_->onRow(f);
  } else {
    telemetry::row(f);
  }
}

void TestRunner::omniRow(uint32_t t) {
  if (!sink_ && !takeThisRow()) return;
  OmniRow f{};
  f.t_ms = t;
  f.mode = modeName(mode_);
  f.step = csv_step_;
  f.factor = factor_;
  WheelVels measured_w{};
  for (int k = 0; k < 3; ++k) {
    f.ref[k] = ref_[k];
    f.r[k] = wheels_[k].telemetry();
    measured_w.w[k] = rpsToRadS(f.r[k].measured);
  }
  // Forward kinematics: what the robot is actually doing, according to the encoders.
  const RobotVel v = kin_.forward(measured_w);
  f.measured_vel[0] = v.vx;
  f.measured_vel[1] = v.vy;
  f.measured_vel[2] = v.w;
  f.vbat = battery_.voltage();
  if (sink_) {
    sink_->onRow(f);
  } else {
    telemetry::row(f);
  }
}

// ============================================================================
// What each test does on every cycle
// ============================================================================

// 1) Open-loop step: rest → fixed PWM → rest.
void TestRunner::tickOpenStep(uint32_t t) {
  Wheel& r = testWheel();
  if (t < BEFORE_MS) {
    r.applyPWM(0);
  } else if (t < BEFORE_MS + open_step_.ms) {
    r.applyPWMLimited(open_step_.pwm);
  } else if (t < BEFORE_MS + open_step_.ms + settings_.after_ms) {
    r.applyPWM(0);
  } else {
    stop("fin");
  }
}

// 2) Dead zone: raise the PWM little by little until it turns, hold it, then
//    lower it until it stops. Two numbers come out: the PWM it STARTS with and
//    the one it KEEPS going with (the second is almost always smaller).
void TestRunner::tickDeadZone(uint32_t t) {
  Wheel& r = testWheel();
  const long cycle_pulses = std::labs(static_cast<long>(r.telemetry().pulses));
  const uint32_t in_step = t - dead_zone_.t_change;
  // Going down, the wheel keeps spinning for a bit by inertia. So I don't mistake
  // that for "still turning", I only count the second half of each step.
  if (dead_zone_.phase != 2 || in_step >= dead_zone_.step_ms / 2) dead_zone_.pulses += cycle_pulses;

  if (dead_zone_.phase == 1) {   // holding
    if (in_step >= DEAD_ZONE_HOLD_MS) {
      dead_zone_.phase = 2;
      dead_zone_.t_change = t;
      dead_zone_.pulses = 0;
    }
    r.applyPWMLimited(dead_zone_.pwm);
    return;
  }

  if (in_step < dead_zone_.step_ms) {   // same step
    r.applyPWMLimited(dead_zone_.pwm);
    return;
  }

  // A step ended: did it move?
  const bool turning = dead_zone_.pulses >= DEAD_ZONE_TURNING_PULSES;

  if (dead_zone_.phase == 0) {   // going up
    if (turning) {
      TELEMETRY_TEXT("# ZONA arranque_pwm=%d\n", dead_zone_.pwm);
      dead_zone_.phase = 1;
    } else {
      dead_zone_.pwm += dead_zone_.step;
      if (dead_zone_.pwm > settings_.pwm_max) {
        TELEMETRY_TEXT("# AVISO la rueda no arranco ni con pwm_max=%d\n", settings_.pwm_max);
        stop("no_arranco");
        return;
      }
    }
  } else {                 // going down
    if (!turning) {
      TELEMETRY_TEXT("# ZONA paro_pwm=%d ultimo_girando=%d\n", dead_zone_.pwm,
                        dead_zone_.pwm + dead_zone_.step);
      stop("fin");
      return;
    }
    dead_zone_.pwm -= dead_zone_.step;
    if (dead_zone_.pwm <= 0) {
      stop("fin");
      return;
    }
  }

  dead_zone_.t_change = t;
  dead_zone_.pulses = 0;
  r.applyPWMLimited(dead_zone_.pwm);
}

// 3) Closed-loop PID: rest → target 1 → target 2 → rest.
void TestRunner::tickPID(uint32_t t, float dt_s) {
  const uint32_t end1 = BEFORE_MS + pid_.ms1;
  const uint32_t end2 = end1 + pid_.ms2;   // ms2 = 0 if there's no second target
  float target;
  if (t < BEFORE_MS) {
    target = 0.0f;
  } else if (t < end1) {
    target = pid_.t1;
  } else if (t < end2) {
    target = pid_.t2;
  } else if (t < end2 + settings_.after_ms) {
    target = 0.0f;
  } else {
    stop("fin");
    return;
  }
  Wheel& r = testWheel();
  r.setTarget(target);
  r.update(dt_s, battery_.factor());
}

// 4) Turns: spin slowly until n turns are counted (according to the ppr).
void TestRunner::tickTurns(uint32_t t) {
  Wheel& r = testWheel();
  if (t < BEFORE_MS) {
    r.applyPWM(0);
    return;
  }
  if (t > TURNS_TIMEOUT_MS) {
    TELEMETRY_TEXT("# AVISO vueltas: se acabo el tiempo sin llegar a la meta\n");
    stop("timeout");
    return;
  }
  r.applyPWMLimited(turns_.pwm);
}

// 5) One wheel of the three in closed loop: wiring and direction check.
void TestRunner::tickWheel(uint32_t t, float dt_s) {
  float rps;
  if (t < BEFORE_MS) {
    rps = 0.0f;
  } else if (t < BEFORE_MS + wheel_.ms) {
    rps = wheel_.rps;
  } else if (t < BEFORE_MS + wheel_.ms + settings_.after_ms) {
    rps = 0.0f;
  } else {
    stop("fin");
    return;
  }
  for (int k = 0; k < NUM_WHEELS; ++k) wheels_[k].setTarget(k == wheel_.i ? rps : 0.0f);
  ref_[0] = ref_[1] = ref_[2] = 0.0f;
  factor_ = 1.0f;
  csv_step_ = (rps != 0.0f) ? 1 : 0;
  driveThree(dt_s);
}

// 6) The whole robot: one velocity (vx, vy, w) for a while.
void TestRunner::tickOmni(uint32_t t, float dt_s) {
  const bool enabled = (t >= BEFORE_MS) && (t < BEFORE_MS + omni_.ms);
  if (t >= BEFORE_MS + omni_.ms + settings_.after_ms) {
    stop("fin");
    return;
  }
  if (enabled) {
    setRobotVelocity(omni_.vx, omni_.vy, omni_.w);
  } else {
    setRobotVelocity(0.0f, 0.0f, 0.0f);
  }
  csv_step_ = enabled ? 1 : 0;
  driveThree(dt_s);
}

// 7) The full tour: every step of SEQUENCE, with a pause at 0 after each one.
void TestRunner::tickSequence(uint32_t t, float dt_s) {
  const uint32_t block = SEQUENCE_STEP_MS + SEQUENCE_PAUSE_MS;
  if (t < BEFORE_MS) {
    setRobotVelocity(0.0f, 0.0f, 0.0f);
    csv_step_ = 0;
    driveThree(dt_s);
    return;
  }
  const uint32_t rel = t - BEFORE_MS;
  const int k = static_cast<int>(rel / block);
  if (k >= SEQUENCE_STEPS) {
    if (rel >= SEQUENCE_STEPS * block + settings_.after_ms) {
      stop("fin");
      return;
    }
    setRobotVelocity(0.0f, 0.0f, 0.0f);
    csv_step_ = 0;
    driveThree(dt_s);
    return;
  }

  const bool in_step = (rel % block) < SEQUENCE_STEP_MS;
  if (in_step) {
    const SequenceStep& p = SEQUENCE[k];
    setRobotVelocity(p.vx, p.vy, p.w);
    csv_step_ = static_cast<uint8_t>(k + 1);
    if (k != current_step_) {
      current_step_ = k;
      TELEMETRY_TEXT("# PASO n=%d nombre=%s vx=%.3f vy=%.3f w=%.3f factor=%.4f\n", k + 1,
                        p.name, static_cast<double>(p.vx), static_cast<double>(p.vy),
                        static_cast<double>(p.w), static_cast<double>(factor_));
    }
  } else {
    setRobotVelocity(0.0f, 0.0f, 0.0f);
    csv_step_ = 0;
  }
  driveThree(dt_s);
}

void TestRunner::setRobotVelocity(float vx, float vy, float w) {
  // robot.py omni_wheels(): inverse kinematics and the same scaling for all wheels.
  float factor = 1.0f;
  const WheelVels r = kin_.inverseSaturated(RobotVel{vx, vy, w}, omniMaxRadS(), &factor);
  // rad/s → RPS for the PID. The mounting (inversion) is handled by each wheel's
  // driver and encoder, so here it's just ÷ 2π.
  for (int k = 0; k < NUM_WHEELS; ++k) wheels_[k].setTarget(radSToRps(r.w[k]));
  ref_[0] = vx;
  ref_[1] = vy;
  ref_[2] = w;
  factor_ = factor;
}

void TestRunner::driveThree(float dt_s) {
  const float factor = battery_.factor();
  for (int k = 0; k < NUM_WHEELS; ++k) wheels_[k].update(dt_s, factor);
}
