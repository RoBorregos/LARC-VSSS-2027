// planificador.h
// What the control task does on every 1 ms tick, without any FreeRTOS in it.
// nucleos.cpp calls it from the real task (woken by esp_timer), nucleos_avr.cpp from
// loop(), and the computer-side simulator (lib/sim) from a plain loop with a fake clock.
// That way the order of things (encoders, commands, watchdog, control) is the
// same code everywhere, not a copy.
//
// One tick:
//   beginTick(now)    time stamp; the encoders if they are due, with the measured dt
//   command(line)     zero or more command lines that came in since the last tick
//   endTick()         watchdog; then the control cycle if it's due (2..50 ms)
//
// When is the encoder read? (config.h, encoderPeriodFor)
//   control period < 20 ms: right before every control cycle, same period
//   otherwise:              every 10 ms, like the robot (the 25 ms default has always done so)
//
// Measuring the cycle: if a clock is given (micros() on the boards), beginTick/endTick time
// the encoder reading and the control cycle and feed TestRunner::timing(). With no clock
// (the simulator) nothing is measured.

#pragma once
#include <cstdint>

class TestRunner;

class Scheduler {
 public:
  // The clock returns microseconds as a 32-bit number that wraps; only differences are used.
  typedef uint32_t (*Clock)();

  void init(TestRunner* tests, int64_t now_us, Clock clock = nullptr);

  void beginTick(int64_t now_us);
  // Any line (even an empty Enter) feeds the watchdog: "I'm still here".
  void command(char* line);
  void endTick();

  uint32_t ticks() const { return tick_; }
  // How many ticks until the next one that has work to do (an encoder reading or a control
  // cycle), counting the next tick as 1. The Mega uses it to know how long the loop can be
  // busy with telemetry. Plain countdowns are used instead of "tick % period" because a
  // 32-bit modulo costs ~40 us on an AVR, and this runs every millisecond.
  uint32_t ticksToNextWork() const;

 private:
  TestRunner* tests_ = nullptr;
  Clock clock_ = nullptr;
  uint32_t tick_ = 0;
  uint32_t ctl_left_ = 0;        // ticks until the next control cycle
  uint32_t enc_left_ = 0;        // ticks until the next encoder reading (unsynced mode)
  uint32_t period_cache_ = 0;    // the control period the countdowns were loaded for
  bool synced_ = false;          // encoder read right before each control cycle
  int64_t now_us_ = 0;
  int64_t last_encoder_us_ = 0;
  int64_t last_control_us_ = 0;
  uint32_t enc_work_us_ = 0;     // what the encoder reading of THIS tick took (0 if none)
};
