// planificador.h
// What the control task does on every 5 ms tick, without any FreeRTOS in it.
// nucleos.cpp calls it from the real task (woken by esp_timer), and the
// computer-side simulator (lib/sim) calls it from a plain loop with a fake clock.
// That way the order of things (encoders, commands, watchdog, control) is the
// same code in both places, not a copy.
//
// One tick:
//   beginTick(now)    time stamp; the encoders every 10 ms, with the measured dt
//   command(line)     zero or more command lines that came in since the last tick
//   endTick()         watchdog; then the control cycle if it's due (10 or 25 ms)

#pragma once
#include <cstdint>

class TestRunner;

class Scheduler {
 public:
  void init(TestRunner* tests, int64_t now_us);

  void beginTick(int64_t now_us);
  // Any line (even an empty Enter) feeds the watchdog: "I'm still here".
  void command(char* line);
  void endTick();

  uint32_t ticks() const { return tick_; }

 private:
  TestRunner* tests_ = nullptr;
  uint32_t tick_ = 0;
  uint32_t control_phase_ = 0;   // the tick the control schedule counts from
  int64_t now_us_ = 0;
  int64_t last_encoder_us_ = 0;
  int64_t last_control_us_ = 0;
};
