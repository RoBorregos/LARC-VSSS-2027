// pruebas.h
// The test sequencer: what each test does on every cycle (escalon, zona, pid,
// vueltas for one wheel; rueda, omni, secuencia for the three). It used to be
// mixed into main.cpp; now main only builds the wheels and hands them over.
//
// Only the control task (core 1) calls this class, so it owns all the state and
// needs no locks. Commands reach it through a queue (see nucleos.cpp).

#pragma once
#include <cstdint>

#include "config.h"
#include "control/bateria.h"
#include "control/cinematica.h"
#include "control/rueda.h"
#include "control/seguridad.h"
#include "medicion_ciclo.h"
#include "telemetria.h"

enum class Mode : uint8_t { Stopped, OpenStep, DeadZone, PID, Turns, Wheel, Omni, Sequence };
const char* modeName(Mode m);

// What can be changed over serial without recompiling.
struct Settings {
  int pwm_max = PWM_MAX_DEFAULT;
  uint32_t watchdog_ms = WATCHDOG_DEFAULT_MS;
  float ppr = PULSES_PER_REV;
  float alpha = FILTER_ALPHA;
  int test_wheel = TEST_WHEEL;
  uint32_t period_ms = CONTROL_PERIOD_MS;
  uint32_t after_ms = AFTER_MS;
  control::EncoderMode encoder_mode = control::EncoderMode::X1;
  control::StopMode stop_mode = control::StopMode::Coast;
  bool keep_sign = false;     // false = like the robot (PWM 0 reads as "+")
  bool through_zero = true;       // through-zero reversals without channel B
  float omni_max_rps = OMNI_MAX_RPS_DEFAULT;
  // Speed measurement ("velocidad conteo|ventana|tiempo"). Default = counts, as always.
  control::SpeedMethod speed_method = control::SpeedMethod::Count;
  uint32_t window_ms = control::Encoder::DEFAULT_WINDOW_MS;
  // Serial telemetry: 1 row of every `decimation` ("decimar <n>"). The EEPROM log of the
  // autonomous mode has its own rate (registro.h) and ignores this.
  uint32_t decimation = 1;
};

// Where the CSV rows go instead of the serial port (the Mega's autonomous mode stores them
// in the EEPROM). With no sink they go to telemetry::row(), as always.
class RowSink {
 public:
  virtual void onRow(const SingleRow& f) = 0;
  virtual void onRow(const OmniRow& f) = 0;
};

// How the last test ended (what "# FIN" printed), for the EEPROM log.
struct TestSummary {
  Mode mode = Mode::Stopped;
  char reason[14] = {0};
  int32_t pulses = 0;
  uint8_t pid_resets = 0;
};

class TestRunner {
 public:
  void init(control::Wheel* wheels);

  // --- Called by the control task ---
  void setTime(int64_t now_us) { now_us_ = now_us; }
  void encoderTick(float dt_s);
  void tickControl(float dt_s);
  void feedWatchdog() { watchdog_.feed(now_us_); }
  void checkWatchdog();
  // true once right after a test starts: the first row goes out immediately,
  // like the old firmware did.
  bool takeStarted() { const bool a = started_; started_ = false; return a; }

  // --- Starting and stopping tests (the command parser calls these, only while Stopped) ---
  void openStep(int pwm, uint32_t ms);
  void dead_zone(int step, uint32_t step_ms);
  void pid(float t1, float t2, uint32_t ms1, uint32_t ms2);
  void turns(float n, int pwm);
  void oneWheel(int i, float rps, uint32_t ms);
  void omni(float vx, float vy, float w, uint32_t ms);
  void sequence();
  void stop(const char* reason);
  bool running() const { return mode_ != Mode::Stopped; }
  Mode mode() const { return mode_; }
  const TestSummary& lastSummary() const { return summary_; }

  // --- Mega autonomous mode (no computer) ---
  // The ping watchdog does not apply; the stalled-wheel protection stays on, and the test
  // is cut after max_ms in total ("tiempo_maximo").
  void setAutonomous(bool on, uint32_t max_ms) { autonomous_ = on; auto_max_ms_ = max_ms; }
  bool autonomous() const { return autonomous_; }
  void setRowSink(RowSink* sink) { sink_ = sink; }
  // Dry run: the test commands only check their arguments and "start" without printing or
  // touching the motors. "auto" uses it to validate a test line.
  void setDryRun(bool on) { dry_run_ = on; }

  // --- Timing of the control cycle (the "tiempos" command) ---
  CycleTiming& timing() { return timing_; }
  const CycleTiming& timing() const { return timing_; }
  // The row counters of the serial telemetry (rows made / sent / skipped by "decimar").
  uint32_t rowsMade() const { return rows_made_; }
  uint32_t rowsSent() const { return rows_sent_; }
  // Checks the serial link can carry the rows of this test; prints "# AVISO" if it can't.
  // Returns the minimum "decimar" that would fit (1 = it fits as it is).
  uint32_t checkBandwidth(bool print);
  uint32_t encoderPeriodMs() const { return encoderPeriodFor(settings_.period_ms); }

  // --- Settings ---
  Settings& settings() { return settings_; }
  control::Wheel& wheel(int i) { return wheels_[i]; }
  control::Wheel& testWheel() { return wheels_[settings_.test_wheel]; }
  control::Battery& battery() { return battery_; }
  const control::Kinematics& kinematics() const { return kin_; }
  control::Watchdog& watchdog() { return watchdog_; }
  void applySettings();     // pushes ppr, alpha, pwm_max, stop mode... to the three wheels
  bool setEncoderMode(control::EncoderMode mode);
  void loadDefaults();
  void loadRobot();
  void printConfig();
  float omniMaxRadS() const;

 private:
  void startTest(Mode next, bool three_wheels);
  void checkEvents();
  void checkTurnsGoal();
  void singleRow(uint32_t t);
  void omniRow(uint32_t t);
  bool takeThisRow();   // decimation: is this control cycle's row one of the sent ones?
  void driveThree(float dt_s);   // closed loop on the three wheels with their targets
  void setRobotVelocity(float vx, float vy, float w);

  void tickOpenStep(uint32_t t);
  void tickDeadZone(uint32_t t);
  void tickPID(uint32_t t, float dt_s);
  void tickTurns(uint32_t t);
  void tickWheel(uint32_t t, float dt_s);
  void tickOmni(uint32_t t, float dt_s);
  void tickSequence(uint32_t t, float dt_s);

  control::Wheel* wheels_ = nullptr;
  control::Kinematics kin_;
  control::Battery battery_;
  control::Watchdog watchdog_;
  Settings settings_;

  Mode mode_ = Mode::Stopped;
  int64_t now_us_ = 0;
  int64_t start_us_ = 0;
  bool started_ = false;
  bool three_wheels_ = false;
  bool autonomous_ = false;
  uint32_t auto_max_ms_ = 0;
  bool dry_run_ = false;
  RowSink* sink_ = nullptr;
  TestSummary summary_;

  // Parameters of each test
  struct { int pwm; uint32_t ms; } open_step_{};
  struct { float t1, t2; uint32_t ms1, ms2; } pid_{};
  struct {
    int step;
    uint32_t step_ms;
    int pwm;
    int phase;           // 0 = going up, 1 = holding, 2 = going down
    uint32_t t_change;
    long pulses;
  } dead_zone_{};
  struct { float n; int pwm; long goal_counts; } turns_{};
  struct { int i; float rps; uint32_t ms; } wheel_{};
  struct { float vx, vy, w; uint32_t ms; } omni_{};
  int current_step_ = -1;   // secuencia: current step (-1 = none yet)

  // What the three-wheel row reports
  float ref_[3] = {0, 0, 0};
  float factor_ = 1.0f;
  uint8_t csv_step_ = 0;

  CycleTiming timing_;
  uint32_t rows_made_ = 0;   // rows built since the test started
  uint32_t rows_sent_ = 0;   // rows handed to the telemetry (1 of every `decimation`)
};
